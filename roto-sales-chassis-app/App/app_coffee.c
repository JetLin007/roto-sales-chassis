#include "app_coffee.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "coffee_protocol.h"
#include "cJSON.h"
#include "usart.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"

/* ======================= 参数 ======================= */
#define COFFEE_DMA_BUF_SIZE     1024U
#define COFFEE_RX_RING_SIZE     2048U
#define COFFEE_MAKE_SIM_MS      3000U      /* 模拟制作耗时 */

/* ======================= 内部状态 ======================= */
static CoffeeRxParser s_parser;
static uint8_t  s_dma_buf[COFFEE_DMA_BUF_SIZE];

static volatile uint16_t s_ring_head;
static volatile uint16_t s_ring_tail;
static uint8_t  s_ring[COFFEE_RX_RING_SIZE];

static uint8_t  s_started;

/* 咖啡机(应答方)模拟状态 */
static int      s_machine_status = COFFEE_ST_STANDBY;
static uint8_t  s_make_pending;
static uint16_t s_make_timer;
static char     s_pending_order[48];

/* 点单系统(发起方)状态 */
static uint32_t s_last_hb_tick;
static uint32_t s_last_rx_tick;
static uint8_t  s_link_lost;

/* 统计 */
static uint32_t s_rx_frames;
static uint32_t s_tx_frames;

/* ======================= 小工具 ======================= */
static void cjson_hooks_init(void)
{
    static uint8_t done = 0;
    cJSON_Hooks hooks;

    if (done) {
        return;
    }
    done = 1;
    hooks.malloc_fn = pvPortMalloc;
    hooks.free_fn   = vPortFree;
    cJSON_InitHooks(&hooks);
}

static void coffee_send(uint8_t msg_type, const char *payload)
{
    static uint8_t frame[COFFEE_MAX_FRAME];   /* 大数组放静态区, 避免占栈 */
    int n = Coffee_PackFrame(msg_type, payload, frame, sizeof(frame));

    if (n > 0) {
        if (HAL_UART_Transmit(&huart2, frame, (uint16_t)n, 1000) == HAL_OK) {
            s_tx_frames++;
            printf("[COFFEE] TX type=%u len=%d : %s\r\n", msg_type, n, payload);
        } else {
            printf("[COFFEE] TX failed\r\n");
        }
    } else {
        printf("[COFFEE] pack frame failed\r\n");
    }
}

/* 生成时间戳字符串 "YYYY-MM-DD HH:MM:SS" (无 RTC, 用开机时间模拟) */
static void coffee_make_timestamp(char *out, size_t size)
{
    uint32_t secs = HAL_GetTick() / 1000U;

    snprintf(out, size, "2025-07-17 %02lu:%02lu:%02lu",
             (unsigned long)((10 + secs / 3600U) % 24U),
             (unsigned long)((21 + secs / 60U) % 60U),
             (unsigned long)((37 + secs) % 60U));
}

/* ======================= 发送 API (点单系统) ======================= */
void App_Coffee_SendHeartBeat(void)
{
    char jb[128];
    if (Coffee_BuildHeartBeat(jb, sizeof(jb)) > 0) {
        coffee_send(COFFEE_MSG_TYPE_HEARTBEAT, jb);
    }
}

void App_Coffee_SendMachineStatusQuery(void)
{
    char jb[128];
    if (Coffee_BuildMachineStatusQuery(jb, sizeof(jb)) > 0) {
        coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
    }
}

void App_Coffee_SendCanisterListQuery(void)
{
    char jb[128];
    if (Coffee_BuildCanisterListQuery(jb, sizeof(jb)) > 0) {
        coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
    }
}

void App_Coffee_SendProductListQuery(void)
{
    char jb[128];
    if (Coffee_BuildProductListQuery(jb, sizeof(jb)) > 0) {
        coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
    }
}

void App_Coffee_SendQueryOrder(const char *order_id)
{
    char jb[256];
    if (Coffee_BuildQueryOrder(jb, sizeof(jb), order_id) > 0) {
        coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
    }
}

void App_Coffee_SendMake(const char *product_id, const char *order_id)
{
    char order[48];
    char ts[32];
    char jb[512];

    if (order_id == NULL || order_id[0] == '\0') {
        Coffee_GenOrderId(COFFEE_MACHINE_NUM, order, sizeof(order));
    } else {
        strncpy(order, order_id, sizeof(order) - 1);
        order[sizeof(order) - 1] = '\0';
    }
    coffee_make_timestamp(ts, sizeof(ts));

    if (Coffee_BuildMake(jb, sizeof(jb), order, ts, product_id, product_id) > 0) {
        coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
        printf("[COFFEE] 下单: orderId=%s productId=%s\r\n", order, product_id);
    }
}

/* ======================= 咖啡机(应答方) 处理 ======================= */
#if COFFEE_ROLE_MACHINE
static void machine_handle(uint8_t msg_type, const char *payload)
{
    char cmd[32];
    char jb[COFFEE_MAX_PAYLOAD + 64];

    (void)msg_type;

    if (!Coffee_GetCmd(payload, cmd, sizeof(cmd))) {
        printf("[COFFEE] 无效 payload: %s\r\n", payload);
        return;
    }

    if (strcmp(cmd, "heartBeat") == 0) {
        if (Coffee_BuildHeartBeat(jb, sizeof(jb)) > 0) {
            coffee_send(COFFEE_MSG_TYPE_HEARTBEAT, jb);
        }
    } else if (strcmp(cmd, "machineStatus") == 0) {
        if (Coffee_BuildMachineStatusReply(jb, sizeof(jb),
                                           COFFEE_MACHINE_NUM,
                                           s_machine_status, NULL) > 0) {
            coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
        }
    } else if (strcmp(cmd, "make") == 0) {
        char order[48] = {0};
        Coffee_GetOrderId(payload, order, sizeof(order));
        if (Coffee_BuildAcceptOrder(jb, sizeof(jb), order, 1,
                                    s_machine_status, NULL) > 0) {
            coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
        }
        strncpy(s_pending_order, order, sizeof(s_pending_order) - 1);
        s_pending_order[sizeof(s_pending_order) - 1] = '\0';
        s_make_pending = 1;
        s_make_timer   = COFFEE_MAKE_SIM_MS / 10U;
        s_machine_status = COFFEE_ST_BREWING;
        printf("[COFFEE] 收到制作指令, 模拟制作中...\r\n");
    } else if (strcmp(cmd, "canisterList") == 0) {
        if (Coffee_BuildCanisterListReply(jb, sizeof(jb)) > 0) {
            coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
        }
    } else if (strcmp(cmd, "productList") == 0) {
        if (Coffee_BuildProductListReply(jb, sizeof(jb)) > 0) {
            coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
        }
    } else if (strcmp(cmd, "queryOrder") == 0) {
        char order[48] = {0};
        Coffee_GetOrderId(payload, order, sizeof(order));
        if (Coffee_BuildOrderResult(jb, sizeof(jb), order, 0) > 0) {
            coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
        }
    } else {
        printf("[COFFEE] 未知指令: %s\r\n", cmd);
    }
}

static void machine_process(void)
{
    if (s_make_pending) {
        if (s_make_timer > 0) {
            s_make_timer--;
        }
        if (s_make_timer == 0) {
            char jb[256];
            s_make_pending = 0;
            s_machine_status = COFFEE_ST_STANDBY;
            if (Coffee_BuildMakeResult(jb, sizeof(jb), s_pending_order,
                                       COFFEE_RESULT_OK, s_machine_status, NULL) > 0) {
                coffee_send(COFFEE_MSG_TYPE_NORMAL, jb);
            }
            printf("[COFFEE] 制作完成, 已上报 makeResult\r\n");
        }
    }
}
#else  /* ======================= 点单系统(发起方) 处理 ======================= */
static void order_handle(uint8_t msg_type, const char *payload)
{
    char cmd[32];

    (void)msg_type;

    if (!Coffee_GetCmd(payload, cmd, sizeof(cmd))) {
        printf("[COFFEE] 无效 payload: %s\r\n", payload);
        return;
    }

    if (strcmp(cmd, "heartBeat") == 0) {
        printf("[COFFEE] < 心跳回复\r\n");
    } else if (strcmp(cmd, "machineStatusReply") == 0) {
        int status = -1;
        Coffee_GetStatus(payload, &status);
        printf("[COFFEE] < 机器状态 status=%d\r\n", status);
    } else if (strcmp(cmd, "acceptOrder") == 0) {
        printf("[COFFEE] < 接单回复: %s\r\n", payload);
    } else if (strcmp(cmd, "makeResult") == 0) {
        int result = -1;
        char order[48] = {0};
        Coffee_GetResult(payload, &result);
        Coffee_GetOrderId(payload, order, sizeof(order));
        printf("[COFFEE] < 制作结果 orderId=%s result=%d\r\n", order, result);
    } else if (strcmp(cmd, "canisterListReply") == 0 ||
               strcmp(cmd, "productListReply") == 0) {
        printf("[COFFEE] < %s: %s\r\n", cmd, payload);
    } else if (strcmp(cmd, "orderResult") == 0) {
        printf("[COFFEE] < 订单查询结果: %s\r\n", payload);
    } else {
        printf("[COFFEE] < 未知回复: %s\r\n", cmd);
    }
}

static void order_process(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - s_last_hb_tick) >= COFFEE_HEARTBEAT_MS) {
        s_last_hb_tick = now;
        App_Coffee_SendHeartBeat();
    }

    if (!s_link_lost && (now - s_last_rx_tick) > COFFEE_HEARTBEAT_LOST_MS) {
        s_link_lost = 1;
        printf("[COFFEE] 警告: 超过 %u ms 未收到咖啡机数据, 判定断连\r\n",
               (unsigned)COFFEE_HEARTBEAT_LOST_MS);
    }
}
#endif

/* ======================= 接收处理 ======================= */
static void coffee_handle_frame(uint8_t msg_type, const char *payload)
{
    s_rx_frames++;
    s_last_rx_tick = HAL_GetTick();
    s_link_lost    = 0;
    printf("[COFFEE] RX type=%u : %s\r\n", msg_type, payload);

#if COFFEE_ROLE_MACHINE
    machine_handle(msg_type, payload);
#else
    order_handle(msg_type, payload);
#endif
}

void App_Coffee_RxEvent(uint16_t size)
{
    uint16_t i;

    if (size > COFFEE_DMA_BUF_SIZE) {
        size = COFFEE_DMA_BUF_SIZE;
    }
    for (i = 0; i < size; i++) {
        uint16_t next = (uint16_t)((s_ring_head + 1U) % COFFEE_RX_RING_SIZE);
        if (next != s_ring_tail) {
            s_ring[s_ring_head] = s_dma_buf[i];
            s_ring_head = next;
        }
    }
    /* 重新武装空闲接收 */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_dma_buf, COFFEE_DMA_BUF_SIZE);
}

void App_Coffee_OnError(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_dma_buf, COFFEE_DMA_BUF_SIZE);
}

/* ======================= 调试命令行 (USART1) ======================= */
static char    s_line[80];
static uint8_t s_line_len;
static volatile uint8_t s_shell_ready;

static void shell_print_help(void)
{
    printf("---- 咖啡机测试命令 ----\r\n");
    printf("  help                   显示帮助\r\n");
    printf("  role                   显示当前角色\r\n");
    printf("  stat                   显示统计\r\n");
#if COFFEE_ROLE_MACHINE
    printf("  sim <status>           设置模拟机器状态(0-14)\r\n");
#else
    printf("  hb                     发送心跳\r\n");
    printf("  status                 查询机器状态\r\n");
    printf("  canister               查询料盒列表\r\n");
    printf("  product                查询饮品列表\r\n");
    printf("  make <productId> [oid] 发送制作指令\r\n");
    printf("  query <orderId>        查询订单\r\n");
#endif
    printf("------------------------\r\n");
}

static void shell_exec(char *line)
{
    char *cmd;
    char *arg1;
    char *arg2;

    cmd  = strtok(line, " \t");
    if (cmd == NULL) {
        return;
    }
    arg1 = strtok(NULL, " \t");
    arg2 = strtok(NULL, " \t");

    if (strcmp(cmd, "help") == 0) {
        shell_print_help();
    } else if (strcmp(cmd, "role") == 0) {
#if COFFEE_ROLE_MACHINE
        printf("[COFFEE] 当前角色: 咖啡机(应答方/模拟器)\r\n");
#else
        printf("[COFFEE] 当前角色: 点单系统(发起方)\r\n");
#endif
    } else if (strcmp(cmd, "stat") == 0) {
        printf("[COFFEE] RX=%lu TX=%lu\r\n",
               (unsigned long)s_rx_frames, (unsigned long)s_tx_frames);
    }
#if COFFEE_ROLE_MACHINE
    else if (strcmp(cmd, "sim") == 0 && arg1 != NULL) {
        s_machine_status = atoi(arg1);
        printf("[COFFEE] 模拟机器状态设为 %d\r\n", s_machine_status);
    }
#else
    else if (strcmp(cmd, "hb") == 0) {
        App_Coffee_SendHeartBeat();
    } else if (strcmp(cmd, "status") == 0) {
        App_Coffee_SendMachineStatusQuery();
    } else if (strcmp(cmd, "canister") == 0) {
        App_Coffee_SendCanisterListQuery();
    } else if (strcmp(cmd, "product") == 0) {
        App_Coffee_SendProductListQuery();
    } else if (strcmp(cmd, "make") == 0 && arg1 != NULL) {
        App_Coffee_SendMake(arg1, arg2);
    } else if (strcmp(cmd, "query") == 0 && arg1 != NULL) {
        App_Coffee_SendQueryOrder(arg1);
    }
#endif
    else {
        printf("[COFFEE] 未知命令: %s (输入 help)\r\n", cmd);
    }
}

void App_Coffee_ShellPutChar(char c)
{
    /* 中断上下文: 只做缓冲, 具体解析放到 App_Coffee_Process (避免在 ISR 里 printf) */
    if (s_shell_ready) {
        return;   /* 上一行还没被任务处理, 先丢弃新字符 */
    }
    if (c == '\r' || c == '\n') {
        if (s_line_len > 0) {
            s_line[s_line_len] = '\0';
            s_shell_ready = 1;
        }
    } else if (c == '\b' || c == 127) {
        if (s_line_len > 0) {
            s_line_len--;
        }
    } else if (s_line_len < (sizeof(s_line) - 1U)) {
        s_line[s_line_len++] = c;
    }
}

static void shell_poll(void)
{
    char buf[sizeof(s_line)];

    if (!s_shell_ready) {
        return;
    }
    memcpy(buf, s_line, s_line_len + 1U);
    s_line_len    = 0;
    s_shell_ready = 0;
    printf("\r\n");
    shell_exec(buf);
}

/* ======================= 初始化 / 周期处理 ======================= */
void App_Coffee_Start(void)
{
    if (s_started) {
        return;
    }
    s_started = 1;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_dma_buf, COFFEE_DMA_BUF_SIZE);
}

void App_Coffee_Stop(void)
{
    HAL_UART_AbortReceive(&huart2);
    s_started = 0;
}

void App_Coffee_Init(void)
{
    cjson_hooks_init();
    Coffee_RxReset(&s_parser);
    s_ring_head = 0;
    s_ring_tail = 0;
    s_last_rx_tick = HAL_GetTick();
    s_last_hb_tick = HAL_GetTick();

    App_Coffee_Start();

#if COFFEE_ROLE_MACHINE
    printf("[COFFEE] 初始化完成, 角色=咖啡机(应答方), 串口=USART2(PD5/PD6) 115200 8N1\r\n");
#else
    printf("[COFFEE] 初始化完成, 角色=点单系统(发起方), 串口=USART2(PD5/PD6) 115200 8N1\r\n");
#endif
    shell_print_help();
}

void App_Coffee_Process(void)
{
    /* 0. 处理调试命令行 (USART1, 任务上下文) */
    shell_poll();

    /* 1. 把环形缓冲中的字节喂给解析器 */
    while (s_ring_tail != s_ring_head) {
        uint8_t b = s_ring[s_ring_tail];
        s_ring_tail = (uint16_t)((s_ring_tail + 1U) % COFFEE_RX_RING_SIZE);
        if (Coffee_RxFeed(&s_parser, b)) {
            coffee_handle_frame(s_parser.msg_type, s_parser.payload);
        }
    }

    /* 2. 角色相关周期逻辑 */
#if COFFEE_ROLE_MACHINE
    machine_process();
#else
    order_process();
#endif
}
