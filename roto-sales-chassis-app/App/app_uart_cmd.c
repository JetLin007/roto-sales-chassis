#include "app_uart_cmd.h"
#include "usart.h"        /* huart1 */
#include "app_chassis.h"
#include <stdio.h>
#include <string.h>

#if DAYAN_DRIVER_ENABLED
/* 大研驱动运行时调试接口 (仅大研固件存在这些符号, Kinco 构建整体编译掉) */
extern void App_Dayan_ToggleSign(int which);   /* 0=反馈取反, 1=命令取反 */
extern void App_Dayan_ToggleBypassPID(void);   /* 切换外环 PID 旁路 */
extern void App_Dayan_PrintDiag(void);
#endif

/* ======================== 配置 ======================== */
#define UART_CMD_LINE_MAX       64      /* 单行最大长度 */
#define UART_CMD_MAX_LINEAR     1.0f    /* 线速度限幅 (m/s)  */
#define UART_CMD_MAX_ANGULAR    2.0f    /* 角速度限幅 (rad/s) */

extern UART_HandleTypeDef huart1;

/* ======================== 接收缓冲 (中断/任务共享) ======================== */
/* HAL 单字节接收的目标变量 */
static uint8_t g_hal_rx_byte;

/* 中断正在填充的工作行 */
static char g_work[UART_CMD_LINE_MAX];
static volatile uint16_t g_work_pos = 0;

/* 已收齐、待任务解析的就绪行 (双缓冲, 避免任务处理时被中断覆盖) */
static char g_ready[UART_CMD_LINE_MAX];
static volatile uint16_t g_ready_len = 0;
static volatile uint8_t  g_ready_flag = 0;

/* ======================== 初始化 ======================== */
void App_UartCmd_Init(void)
{
    g_work_pos = 0;
    g_ready_len = 0;
    g_ready_flag = 0;

    /* 启动 USART1 单字节 RX 中断 */
    if (HAL_UART_Receive_IT(&huart1, &g_hal_rx_byte, 1) != HAL_OK) {
        printf("[UART] WARN: USART1 Receive_IT start failed!\r\n");
        return;
    }
    printf("[UART] USART1 cmd RX enabled @115200. Send 'h' for help.\r\n");
}

/* ======================== 中断回调入口 ======================== */
/* 仅做内存搬运, 严禁 printf / 阻塞 / FreeRTOS API */
void App_UartCmd_OnRxCplt(void)
{
    uint8_t b = g_hal_rx_byte;

    /* 立即重新装载, 压缩丢字节窗口 (必须在处理业务之前) */
    (void)HAL_UART_Receive_IT(&huart1, &g_hal_rx_byte, 1);

    /* 行结束符: 提交一行 */
    if (b == '\r' || b == '\n') {
        if (g_work_pos > 0 && !g_ready_flag) {
            uint16_t n = g_work_pos;
            if (n >= UART_CMD_LINE_MAX) n = UART_CMD_LINE_MAX - 1;
            memcpy(g_ready, g_work, n);
            g_ready[n] = '\0';
            g_ready_len = n;
            g_ready_flag = 1;
        }
        g_work_pos = 0;
        return;
    }

    /* 退格 (Backspace 0x08 / Delete 0x7F) */
    if (b == 0x08 || b == 0x7F) {
        if (g_work_pos > 0) g_work_pos--;
        return;
    }

    /* 忽略其他不可见字符 */
    if (b < 0x20) return;

    /* 普通字符入工作行 */
    if (g_work_pos < UART_CMD_LINE_MAX - 1) {
        g_work[g_work_pos++] = (char)b;
    } else {
        /* 行溢出: 丢弃整行, 等下一个换行重置 */
        g_work_pos = 0;
    }
}

void App_UartCmd_OnError(void)
{
    /* 出错后尝试重新装载接收, 避免永久失收 */
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    (void)HAL_UART_Receive_IT(&huart1, &g_hal_rx_byte, 1);
}

/* ======================== 浮点解析 (不依赖 newlib-nano %f) ======================== */
static int parse_float(const char *s, float *out)
{
    while (*s == ' ' || *s == '\t') s++;
    int sign = 1;
    if (*s == '-') { sign = -1; s++; }
    else if (*s == '+') { s++; }
    if (*s < '0' || *s > '9') return 0;

    float val = 0.0f;
    while (*s >= '0' && *s <= '9') {
        val = val * 10.0f + (float)(*s - '0');
        s++;
    }
    if (*s == '.') {
        s++;
        float frac = 0.1f;
        while (*s >= '0' && *s <= '9') {
            val += (float)(*s - '0') * frac;
            frac *= 0.1f;
            s++;
        }
    }
    *out = (float)sign * val;
    return 1;
}

/* 跳过一个数字 token, 返回其后的位置 */
static const char *skip_number(const char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    if (*s == '-' || *s == '+') s++;
    while ((*s >= '0' && *s <= '9') || *s == '.') s++;
    return s;
}

/* ======================== 命令处理 (任务上下文) ======================== */
static void print_help(void)
{
    printf("\r\n---- UART CMD Help ----\r\n");
    printf("  v <linear> <angular>   set target\r\n");
    printf("                          linear : m/s  (%.1f ~ %.1f)\r\n",
           (double)(-UART_CMD_MAX_LINEAR), (double)UART_CMD_MAX_LINEAR);
    printf("                          angular: rad/s (%.1f ~ %.1f)\r\n",
           (double)(-UART_CMD_MAX_ANGULAR), (double)UART_CMD_MAX_ANGULAR);
    printf("                          e.g. v 0.5 0 / v 0 1.0 / v -0.3 0\r\n");
    printf("  s                      emergency stop\r\n");
    printf("  d                      print chassis status\r\n");
#if DAYAN_DRIVER_ENABLED
    printf("  p                      toggle outer-PID BYPASS (大研: cmd直给target, 默认ON)\r\n");
    printf("  f                      toggle FEEDBACK sign (大研: 排查反馈符号)\r\n");
    printf("  c                      toggle COMMAND sign  (大研: 排查命令符号)\r\n");
    printf("  g                      print CAN diag (cmd/act/heartbeat bytes)\r\n");
#endif
    printf("  h / ?                  show this help\r\n");
    printf("-----------------------\r\n");
}

void App_UartCmd_Process(void)
{
    if (!g_ready_flag) return;

    /* 取出就绪行, 立即释放标志让中断继续收下一行 */
    char line[UART_CMD_LINE_MAX];
    uint16_t len = g_ready_len;
    if (len >= UART_CMD_LINE_MAX) len = UART_CMD_LINE_MAX - 1;
    memcpy(line, g_ready, len);
    line[len] = '\0';
    g_ready_flag = 0;
    g_ready_len = 0;

    /* 跳过前导空白 */
    char *p = line;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '\0') return;

    char cmd = *p;
    if (cmd >= 'a' && cmd <= 'z') cmd = (char)(cmd - 'a' + 'A'); /* 转大写 */

    switch (cmd) {
    case 'V': {
        float linear = 0.0f, angular = 0.0f;
        const char *q = p + 1;
        if (!parse_float(q, &linear)) {
            printf("[CMD] ERR: bad 'v' cmd. Usage: v 0.5 0\r\n");
            break;
        }
        q = skip_number(q);
        if (!parse_float(q, &angular)) {
            printf("[CMD] ERR: bad 'v' cmd. Usage: v 0.5 0\r\n");
            break;
        }
        /* 限幅 */
        if (linear > UART_CMD_MAX_LINEAR) linear = UART_CMD_MAX_LINEAR;
        if (linear < -UART_CMD_MAX_LINEAR) linear = -UART_CMD_MAX_LINEAR;
        if (angular > UART_CMD_MAX_ANGULAR) angular = UART_CMD_MAX_ANGULAR;
        if (angular < -UART_CMD_MAX_ANGULAR) angular = -UART_CMD_MAX_ANGULAR;

        App_Chassis_SetTarget(linear, angular);
        printf("[CMD] OK target: v=%.3f m/s, w=%.3f rad/s\r\n",
               (double)linear, (double)angular);
        break;
    }
    case 'S':
        App_Chassis_EmergencyStop();
        printf("[CMD] OK emergency stop\r\n");
        break;
    case 'D': {
        float tl, ta, al, aa;
        App_Chassis_GetStatus(&tl, &ta, &al, &aa);
        printf("[CMD] target: v=%.3f w=%.3f | actual: v=%.3f w=%.3f\r\n",
               (double)tl, (double)ta, (double)al, (double)aa);
        break;
    }
    case 'H':
    case '?':
        print_help();
        break;
#if DAYAN_DRIVER_ENABLED
    case 'P':
        App_Dayan_ToggleBypassPID();   /* 旁路外环 PID */
        break;
    case 'F':
        App_Dayan_ToggleSign(0);   /* 反馈取反 */
        break;
    case 'C':
        App_Dayan_ToggleSign(1);   /* 命令取反 */
        break;
    case 'G':
        App_Dayan_PrintDiag();
        break;
#endif
    default:
        printf("[CMD] unknown cmd '%c'. Send 'h' for help.\r\n", line[0]);
        break;
    }
}
