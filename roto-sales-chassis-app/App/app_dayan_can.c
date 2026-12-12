/**
  ******************************************************************************
  * @file    app_dayan_can.c
  * @brief   大研 (Dayan) IDS850PRO CAN 通讯驱动
  *
  * 协议 (非 CANopen / 非 Modbus): 自定义 8 字节帧, 无 CRC
  *   仲裁 ID: 请求=从机ID; 应答/心跳=从机ID (同ID, 实测); 广播=0x00
  *   数据域: [组号][功能码][reg1][d1hi][d1lo][reg2][d2hi][d2lo]
  *   写 0x1A -> 0x1B / 0x1C ; 读 0x2A -> 0x2B(回填) / 0x2C ; 心跳 0x88 / 报警 0xFF
  *
  * 依据: 《CAN总线通讯应用说明 V1.0》(以此份为准)
  ******************************************************************************
  */
#include "app_dayan_can.h"
#if DAYAN_DRIVER_ENABLED
#include "main.h"
#include "fdcan.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;

/* ======================== CAN 总线互斥锁 ========================
 * rx_done / rx_func / rx_data 是单槽应答缓存, 被多个任务并发访问:
 *   chassisTask (高优先级) 控制环每 10ms 读写速度/状态;
 *   defaultTask (Modbus)   运行时手动下发抱闸测试.
 * 若无互斥, 高优先级任务会抢占并清零 rx_done / 消费对方应答, 导致请求-应答错配
 * (现象: 启动时控制环未跑故正常, 运行中手动抱闸 "no ACK" 但日志仍打印成功).
 * FreeRTOS 互斥锁自带优先级继承, 避免优先级反转. */
static osMutexId can_bus_mutex = NULL;
osMutexDef(can_bus_mutex);
static void can_bus_lock(void)
{
    if (can_bus_mutex == NULL) {
        can_bus_mutex = osMutexCreate(osMutex(can_bus_mutex));
    }
    if (can_bus_mutex != NULL) {
        osMutexWait(can_bus_mutex, osWaitForever);
    }
}
static void can_bus_unlock(void)
{
    if (can_bus_mutex != NULL) {
        osMutexRelease(can_bus_mutex);
    }
}

/* ======================== 内部状态 ======================== */
static volatile uint8_t  can_ready = 0;

/* 同步应答缓存 (单槽, 每次请求前清零) */
static volatile uint8_t  rx_done = 0;
static volatile uint32_t rx_node = 0;   /* 应答来源 CAN ID (= 从机 ID, 同 ID 应答) */
static volatile uint8_t  rx_func = 0;   /* 应答功能码 (数据域 Byte1) */
static volatile uint8_t  rx_len  = 0;
static volatile uint8_t  rx_data[8];

/* 节点运行时缓存 (心跳刷新, 或主动读后回填).
 * 注意: velocity 和 status 必须各用独立的新鲜度时间戳 —— 心跳只刷新速度,
 * 若两者共用 last_upd_ms, 则 GetStatusword 永远命中"新鲜"分支永不主动读,
 * status 字段恒为初始值 0 (实测日志 sw=0x0000 不变即此 bug). */
typedef struct {
    int32_t  actual_rpm;
    uint16_t status;
    uint32_t last_upd_ms;     /* velocity 缓存新鲜度 (心跳 20ms 刷新) */
    uint32_t status_upd_ms;   /* status 缓存新鲜度 (仅 GetStatusword 主动读后刷新) */
} dy_state_t;
static dy_state_t node_states[101];   /* 索引 = 从机 ID (0~100) */

/* ======================== 运行时符号校正 (排查符号约定, 不影响 Kinco) ========================
 * 现象: 厂家 RS232 工具只驱动电机内部速度环 (开环给指令), 正常;
 *       单片机在 app_chassis.c 外套了一层 PID 外环 (cmd = target + corr),
 *       若大研驱动读到的速度反馈符号/数值与下发命令的符号约定相反,
 *       外环即由负反馈变为正反馈 -> 发散 -> 突然反转 / 停不下来 / 越转越快.
 * 提供两个运行时开关, 通过 USART1 命令 f / c 切换, 烧一版即可在线试 4 种组合,
 * 使 act 稳定跟随 tgt、停止立即停的组合即为该电机的正确符号约定.
 *   dayan_inv_fb : App_Servo_GetActualVelocity 返回值取反
 *   dayan_inv_cmd: App_Servo_SetVelocity 下发值取反
 * 二选一保持命令与反馈同号即可 (通常只需取反其中一个). */
static volatile int8_t  dayan_inv_fb  = 0;
static volatile int8_t  dayan_inv_cmd = 0;
static volatile int32_t dayan_last_cmd[101];   /* 最近一次下发给各节点的命令 rpm (诊断用) */

/* 旁路底盘外环 PID (默认 ON):
 * 大研 IDS850PRO 速度-PC 模式自带高质量内部速度环, 厂家上位机即开环直给目标速度.
 * app_chassis.c 的外环 PID (kp=1/ki=0.5/限幅±1000) 是为 Kinco 调校的, 套在大研上会与
 * 内部速度环冲突 -> 正反馈发散/振荡 (实测: tgt=286 时 cmd 饱和到 -714, act 在 1500~3300 乱摆).
 * 旁路后 cmd = target_rpm 直接下发, 与厂家工具行为一致, 运行即稳定.
 * Kinco 构建无此变量, chassis 中调用处用 #if DAYAN_DRIVER_ENABLED 隔离, 不影响其原 PID 行为. */
static volatile int8_t  dayan_bypass_pid = 1;

#if DAYAN_DEBUG
/* 诊断: TX 计数 + RX 原始帧缓冲 (ISR 写, 任务上下文打印) */
static volatile uint32_t tx_dbg_cnt = 0;
#define DAYAN_DBG_RX_MAX 8
typedef struct { uint32_t id; uint8_t len; uint8_t data[8]; } dayan_dbg_frame_t;
static volatile dayan_dbg_frame_t rx_dbg[DAYAN_DBG_RX_MAX];
static volatile uint8_t rx_dbg_w = 0;        /* ISR 写索引 */
static volatile uint8_t rx_dbg_printed = 0;  /* 已打印到的索引 */
static void dayan_print_tec(const char *tag);
static void dayan_print_rx_buf(void);
#endif

/* ======================== FDCAN 硬件配置 (500K, 与 Kinco 同款参数) ======================== */
static void FDCAN_Configure(void)
{
    FDCAN_FilterTypeDef sFilterConfig;

    HAL_FDCAN_DeInit(&hfdcan1);
    hfdcan1.Instance = FDCAN1;
    hfdcan1.Init.ClockDivider    = FDCAN_CLOCK_DIV1;
    hfdcan1.Init.FrameFormat     = FDCAN_FRAME_CLASSIC;
    hfdcan1.Init.Mode            = FDCAN_MODE_NORMAL;
    hfdcan1.Init.AutoRetransmission = ENABLE;
    hfdcan1.Init.TransmitPause   = DISABLE;
    hfdcan1.Init.ProtocolException = DISABLE;

#if (DAYAN_BAUDRATE == DAYAN_BAUDRATE_1M)
    hfdcan1.Init.NominalPrescaler = 10;
#elif (DAYAN_BAUDRATE == DAYAN_BAUDRATE_500K)
    hfdcan1.Init.NominalPrescaler = 20;
#else
    hfdcan1.Init.NominalPrescaler = 40;
#endif
    hfdcan1.Init.NominalSyncJumpWidth = 1;
    hfdcan1.Init.NominalTimeSeg1 = 13;
    hfdcan1.Init.NominalTimeSeg2 = 3;
    hfdcan1.Init.DataPrescaler     = 1;
    hfdcan1.Init.DataSyncJumpWidth = 1;
    hfdcan1.Init.DataTimeSeg1      = 1;
    hfdcan1.Init.DataTimeSeg2      = 1;
    hfdcan1.Init.StdFiltersNbr     = 8;
    hfdcan1.Init.ExtFiltersNbr     = 0;
    hfdcan1.Init.TxFifoQueueMode   = FDCAN_TX_FIFO_OPERATION;

    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
        printf("[CAN] FDCAN_Init FAILED\r\n");
        return;
    }

    /* 滤波器放行 0x000~0x7FF 全部标准帧 (覆盖同 ID 应答/心跳) */
    sFilterConfig.IdType       = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex  = 0;
    sFilterConfig.FilterType   = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1    = 0x000;
    sFilterConfig.FilterID2    = 0x7FF;
    HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig);

    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    /* 接收中断 + 总线错误状态中断 (bus-off / error-passive).
     * 出错时回调只置位标志, 实际恢复放到任务上下文做 (避免在 ISR 里重配 FDCAN). */
    HAL_FDCAN_ActivateNotification(&hfdcan1,
        FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE, 0);

    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        printf("[CAN] FDCAN_Start FAILED\r\n");
        return;
    }
    can_ready = 1;
    printf("[CAN] Dayan FDCAN started @ %s\r\n",
#if (DAYAN_BAUDRATE == DAYAN_BAUDRATE_1M)
           "1Mbps"
#elif (DAYAN_BAUDRATE == DAYAN_BAUDRATE_500K)
           "500kbps"
#else
           "250kbps"
#endif
           );
    /* 诊断: 打印错误计数器 + FDCAN 状态/TX FIFO 空闲度/HAL 错误码.
     *   state=0(READY), txfree>0 才允许 AddMessageToTxFifoQ 成功 */
    {
        FDCAN_ErrorCountersTypeDef ec;
        HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec);
        printf("[CAN] init TEC=%lu REC=%lu  state=%u  txfree=%u  err=0x%08lX  CCCR=0x%08lX  PSR=0x%08lX\r\n",
               (unsigned long)ec.TxErrorCnt, (unsigned long)ec.RxErrorCnt,
               (unsigned)HAL_FDCAN_GetState(&hfdcan1),
               (unsigned)HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1),
               (unsigned long)HAL_FDCAN_GetError(&hfdcan1),
               (unsigned long)hfdcan1.Instance->CCCR,
               (unsigned long)hfdcan1.Instance->PSR);
    }
}

/* ======================== FDCAN bus-off 自动恢复 ========================
 * 原代码只激活 RX FIFO0 中断, 未处理总线错误: 一旦 CAN 持续出错进入 bus-off
 * (线缆脱落/短路), 所有下发失败且无法自愈, 只能重启 (与 USART3 出错失聪同类).
 * 这里激活 bus-off/error-passive 中断, 回调置位标志, 由任务上下文 (每秒诊断处)
 * 调用 fdcan_recover() 重新 Stop->Start 并重装滤波/中断. */
static volatile uint8_t  can_need_recover = 0;
static volatile uint32_t can_last_err_status = 0;
static volatile uint32_t can_recover_cnt = 0;

static void fdcan_recover(void)
{
    printf("[CAN] recovering from bus-off (err_status=0x%08lX, cnt=%lu)...\r\n",
           (unsigned long)can_last_err_status, (unsigned long)(can_recover_cnt + 1));
    (void)HAL_FDCAN_Stop(&hfdcan1);
    /* 重装滤波 + 中断 + 启动 (波特率/时序由已加载的 Init 保持, 无需重 Init) */
    FDCAN_FilterTypeDef flt;
    flt.IdType       = FDCAN_STANDARD_ID;
    flt.FilterIndex  = 0;
    flt.FilterType   = FDCAN_FILTER_RANGE;
    flt.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    flt.FilterID1    = 0x000;
    flt.FilterID2    = 0x7FF;
    (void)HAL_FDCAN_ConfigFilter(&hfdcan1, &flt);
    (void)HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    (void)HAL_FDCAN_ActivateNotification(&hfdcan1,
        FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE, 0);
    if (HAL_FDCAN_Start(&hfdcan1) == HAL_OK) {
        can_ready = 1;
        can_recover_cnt++;
        printf("[CAN] recovered OK\r\n");
    } else {
        printf("[CAN] recover FAILED\r\n");
    }
}

/* HAL 弱回调: bus-off / error-passive / error-warning 状态变化时触发 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if (hfdcan->Instance != FDCAN1) return;
    can_last_err_status = ErrorStatusITs;
    if (ErrorStatusITs & FDCAN_IR_BO) {
        can_need_recover = 1;   /* 交给任务上下文恢复 */
    }
}

void App_CANopen_Init(void)
{
    FDCAN_Configure();
}

/* ======================== 帧构造 (固定 8 字节, 无 CRC) ======================== */
/* 写单寄存器: [group][0x1A][reg][val_hi][val_lo][0xFF][00][00] */
static void build_write(uint8_t group, uint8_t reg, uint16_t val, uint8_t *out)
{
    out[0] = group;
    out[1] = FC_WRITE;
    out[2] = reg;
    out[3] = (uint8_t)(val >> 8);
    out[4] = (uint8_t)(val & 0xFF);
    out[5] = FC_EMPTY_REG;
    out[6] = 0x00;
    out[7] = 0x00;
}
/* 读单寄存器: [group][0x2A][reg][00][00][0xFF][00][00]
 * 从机应答功能码变 0x2B, 数据字段回填读到的值. */
static void build_read(uint8_t group, uint8_t reg, uint8_t *out)
{
    out[0] = group;
    out[1] = FC_READ;
    out[2] = reg;
    out[3] = 0x00;
    out[4] = 0x00;
    out[5] = FC_EMPTY_REG;
    out[6] = 0x00;
    out[7] = 0x00;
}

/* ======================== CAN 收发 ======================== */
static int can_send(uint32_t can_id, const uint8_t *data)
{
    if (!can_ready) return -1;

#if DAYAN_DEBUG
    if (tx_dbg_cnt < 12) {
        tx_dbg_cnt++;
        printf("[CAN TX] id=0x%03lX data=", (unsigned long)can_id);
        for (int k = 0; k < 8; k++) printf("%02X ", data[k]);
        printf("\r\n");
    }
#endif

    FDCAN_TxHeaderTypeDef tx;
    memset(&tx, 0, sizeof(tx));
    tx.Identifier   = can_id;
    tx.IdType       = FDCAN_STANDARD_ID;
    tx.TxFrameType  = FDCAN_DATA_FRAME;
    tx.DataLength   = 8;                      /* DLC 值, HAL 内部左移 16 位 */
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0;

    HAL_StatusTypeDef st = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, (uint8_t *)data);
#if DAYAN_DEBUG
    if (st != HAL_OK) {
        static uint8_t fail_cnt = 0;
        if (fail_cnt < 3) {
            fail_cnt++;
            printf("[TXDBG] AddMsg FAIL st=%d state=%u txfree=%u err=0x%08lX CCCR=0x%08lX PSR=0x%08lX\r\n",
                   (int)st, (unsigned)HAL_FDCAN_GetState(&hfdcan1),
                   (unsigned)HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1),
                   (unsigned long)HAL_FDCAN_GetError(&hfdcan1),
                   (unsigned long)hfdcan1.Instance->CCCR,
                   (unsigned long)hfdcan1.Instance->PSR);
        }
    }
#endif
    return (st == HAL_OK) ? 0 : -1;
}

/* 同步等待应答: 期望 node 的 expect_func 应答 (应答 ID = node, 同 ID) */
static int can_wait_resp(uint8_t node, uint8_t expect_func, uint32_t timeout_ms)
{
    uint32_t expect_id = DAYAN_CAN_ID_RESP(node);
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms) {
        if (rx_done) {
            rx_done = 0;
            if (rx_node == expect_id && rx_func == expect_func) return 0;
            /* 非期望应答 (其他节点/心跳) 丢弃, 继续等 */
        }
    }
    return -1;   /* 超时 */
}

/* 同步等待应答: 接受 f1 或 f2 任一功能码 (写 0x1A 的应答实测可能是 0x1B 或 0x1C,
 * 两者都是成功应答; 只等 0x1B 会把 0x1C 应答丢弃, 导致写寄存器 "no ACK" 误报). */
static int can_wait_resp_any(uint8_t node, uint8_t f1, uint8_t f2, uint32_t timeout_ms)
{
    uint32_t expect_id = DAYAN_CAN_ID_RESP(node);
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms) {
        if (rx_done) {
            rx_done = 0;
            if (rx_node == expect_id && (rx_func == f1 || rx_func == f2)) return 0;
        }
    }
    return -1;   /* 超时 */
}

/* 写单寄存器 (0x1A) 并等应答 (接受 0x1B 或 0x1C, 见 can_wait_resp_any 注释).
 * 持 can_bus_mutex 串行化, 防止与控制环任务的请求-应答错配. */
static int reg_write16(uint8_t node, uint8_t reg, uint16_t val)
{
    uint8_t f[8];
    build_write(DAYAN_CAN_GROUP, reg, val, f);
    can_bus_lock();
    rx_done = 0;
    int rc = (can_send(DAYAN_CAN_ID_REQ(node), f) != 0) ? -1
             : can_wait_resp_any(node, FC_WRITE_ACK, FC_WRITE_ACK2, 50);
    can_bus_unlock();
    return rc;
}

/* 读单寄存器 (0x2A), 等 0x2B 应答, 返回 reg1 的值 (Byte3|Byte4). 持总线锁. */
static int reg_read16(uint8_t node, uint8_t reg, uint16_t *out_val)
{
    uint8_t f[8];
    build_read(DAYAN_CAN_GROUP, reg, f);
    can_bus_lock();
    rx_done = 0;
    int rc = -1;
    if (can_send(DAYAN_CAN_ID_REQ(node), f) == 0) {
        if (can_wait_resp(node, FC_READ_ACK, 50) == 0 && rx_len >= 5) {
            *out_val = (uint16_t)((rx_data[3] << 8) | rx_data[4]);
            rc = 0;
        }
    }
    can_bus_unlock();
    return rc;
}

/* ======================== 抱闸/使能状态机 (厂家确认: 抱闸由使能自动管理) ========================
 * 大研 IDS850PRO 无独立抱闸寄存器: 使能(0x00=1)内部自动松闸, 失能(0x00=0)内部自动抱闸.
 * 状态 (左右共用, 底盘两电机同步):
 *   LOCKED    = 失能 (电机停止, 内部抱闸锁死; 上电默认, 安全)
 *   RELEASING = 已使能(松闸), 计时 DAYAN_BRAKE_RELEASE_DELAY_MS 等机械释放
 *   RELEASED  = 已就绪, 可运动
 * 触发:
 *   Enable  : 使能(松闸) -> 阻塞等 200ms -> 置 RELEASED
 *   Disable : 降速 -> 失能(抱闸) -> 置 LOCKED
 *   BrakeLock(急停): 失能(抱闸) -> 置 LOCKED; 后续非零 cmd 自动使能恢复
 *   BrakeNotReady(控制环): 非零指令 + LOCKED -> 自动使能(松闸) + 计时; 未就绪强制零速
 *   manual=1: 手动测试模式, 控制环不自动管理使能 (测试指令不被覆盖) */
enum { BRAKE_RELEASED = 0, BRAKE_RELEASING = 1, BRAKE_LOCKED = 2 };
static volatile uint8_t  dayan_brake_state = BRAKE_LOCKED;  /* 上电默认失能(抱闸) */
static volatile uint32_t dayan_brake_release_t0 = 0;
static volatile uint8_t  dayan_brake_manual = 0;  /* 1=手动测试模式: 控制环不自动管理使能 */

/* 抱闸动作 = 电机使能/失能 (厂家确认):
 *   release=1 -> 写 0x00=1 使能 (驱动器内部自动松闸)
 *   release=0 -> 写 0x00=0 失能 (驱动器内部自动抱闸)
 * reg_write16 已持总线锁并等应答; 打印逐节点结果作为证据 (启动/急停/手动测试均可见). */
static int dayan_brake_set(uint8_t node_id, uint8_t release)
{
    int rc = reg_write16(node_id, REG_START_STOP, release ? DY_BRAKE_RELEASE : DY_BRAKE_LOCK);
    printf("[CAN] node %u %s (brake %s) %s\r\n", (unsigned)node_id,
           release ? "ENABLE" : "DISABLE", release ? "release" : "lock",
           (rc == 0) ? "ACK" : "FAIL(no ACK)");
    return rc;
}

/* 对所有在线节点下发抱闸 (单节点测试只发存在的节点, 避免对空节点 50ms 超时). */
static void dayan_brake_set_all(uint8_t release)
{
#if (DAYAN_SINGLE_NODE_TEST != 2)
    dayan_brake_set(DAYAN_NODE_LEFT, release);
#endif
#if (DAYAN_SINGLE_NODE_TEST != 1)
    dayan_brake_set(DAYAN_NODE_RIGHT, release);
#endif
}

/* ======================== 心跳 (自动报告 0x88) 解析 ========================
 * 报告内容选 REPORT_ITEM_CURR_SPD(2) 时, 帧:
 *   [g][0x88][0xE2][cur_hi][cur_lo][0xE4][spd_hi][spd_lo]
 * 报告内容选 0 时, 另一条 [g][0x88][0xE8][..][..][0xE9][..][..] (位置).
 * 实测: 从机在与请求相同的 ID 上报告 (can_id == node), 非 node+0x100. */
static void parse_auto_report(uint32_t can_id, const uint8_t *buf, uint8_t len)
{
    uint8_t node = (uint8_t)can_id;   /* 同 ID 应答: can_id 即为 node */
    if (node == 0 || node > 100) return;

    uint32_t now = HAL_GetTick();
    /* 速度可能在 reg1 (Byte2/3-4) 或 reg2 (Byte5/6-7) */
    if (len >= 5 && buf[2] == REG_OUTPUT_SPEED) {
        node_states[node].actual_rpm = dayan_reg_to_rpm((int16_t)((buf[3] << 8) | buf[4]));
        node_states[node].last_upd_ms = now;
    }
    if (len >= 8 && buf[5] == REG_OUTPUT_SPEED) {
        node_states[node].actual_rpm = dayan_reg_to_rpm((int16_t)((buf[6] << 8) | buf[7]));
        node_states[node].last_upd_ms = now;
    }
}

/* ======================== FDCAN 接收回调 ======================== */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    /* NEW_MESSAGE 或 FIFO_FULL 都触发排空; 若只认 NEW_MESSAGE, FIFO 满后满中断
     * 会被此处 return 掉, 已入队帧读不走、新帧继续丢 → 等效"接收失聪". */
    if ((RxFifo0ITs & (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL)) == 0) return;

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0) {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t buf[8];
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, buf) != HAL_OK) break;

        /* HAL GetRxMessage 已把 DLC 右移 16 位还原成原始值 (0~8), 无需再位移.
         * 之前多 >>16 导致 len 恒为 0, 所有接收帧被 len<2 丢弃 — 这是收不到应答的根因. */
        uint8_t len = rx.DataLength;
        if (len > 8) len = 8;
        if (len < 2) continue;   /* 至少 [组号][功能码] */

        uint32_t id   = rx.Identifier;
        uint8_t  func = buf[1];  /* 数据域 Byte1 = 功能码 */

#if DAYAN_DEBUG
        /* 缓冲每一帧 (最多 8 帧), 供任务上下文打印原始字节 */
        if (rx_dbg_w < DAYAN_DBG_RX_MAX) {
            uint8_t wi = rx_dbg_w;
            rx_dbg[wi].id  = id;
            rx_dbg[wi].len = len;
            memcpy((void *)rx_dbg[wi].data, buf, len);
            rx_dbg_w = wi + 1;
        }
#endif

        /* 自动报告 (心跳): 先解析, 不占同步应答槽 */
        if (func == FC_AUTO_REPORT) {
            parse_auto_report(id, buf, len);
            continue;
        }

        /* 缓存同步应答 (0x1B / 0x2B 等) */
        rx_node = id;
        rx_func = func;
        rx_len  = len;
        memcpy((void *)rx_data, buf, len);
        rx_done = 1;
    }
}

/* ======================== 对外 API ======================== */
int App_Servo_SetMode(uint8_t node_id, int8_t mode)
{
    (void)mode;   /* 底盘只跑速度模式, 固定 0x02 = 0x00C4 (速度-PC) */
    return reg_write16(node_id, REG_CONTROL_MODE, DAYAN_MODE_VELOCITY_PC);
}

int App_Servo_Enable(uint8_t node_id)
{
    /* 先切 PC 控制 (寄存器 0x36 = 0x0002), 否则内部启停指令无效
     * (应用说明: "切换为 PC 控制, 表示由内部指令控制电机启停") */
    if (reg_write16(node_id, REG_CTRL_SOURCE, DY_CTRL_PC) != 0) return -1;
    if (App_Servo_SetMode(node_id, 0) != 0) return -1;
    /* 速度加减速时间 (0x0A): 高8=加速, 低8=减速, 单位 100ms */
    uint16_t profile = (uint16_t)(((uint16_t)DAYAN_ACCEL_100MS << 8) |
                                  (uint16_t)(DAYAN_DECEL_100MS & 0x00FF));
    if (reg_write16(node_id, REG_VEL_PROFILE, profile) != 0) return -1;

    /* 使能 = 松闸 + 起动 (厂家确认: 抱闸由使能内部自动管理, 不再下发抱闸专用帧).
     * dayan_brake_set 内部打印逐节点 ACK; 两节点共用一次释放延时 (状态机),
     * 等机械释放后再允许运动, 避免带抱闸起动过流/堵转/磨损. */
    dayan_brake_set(node_id, 1);
    if (dayan_brake_state != BRAKE_RELEASED) {
        printf("[CAN] brake releasing, wait %ums...\r\n", DAYAN_BRAKE_RELEASE_DELAY_MS);
        HAL_Delay(DAYAN_BRAKE_RELEASE_DELAY_MS);
        dayan_brake_state = BRAKE_RELEASED;
    }
    return 0;
}

int App_Servo_Disable(uint8_t node_id)
{
    /* 先把速度降到 0 (走驱动器加减速曲线), 再失能 -> 内部自动抱闸, 减少带速抱闸磨损. */
    App_Servo_SetVelocity(node_id, 0);
    HAL_Delay(DAYAN_BRAKE_ENGAGE_DELAY_MS);
    dayan_brake_set(node_id, 0);          /* 失能 = 抱闸 */
    dayan_brake_state = BRAKE_LOCKED;
    return 0;
}

int App_Servo_SetVelocity(uint8_t node_id, int32_t rpm)
{
    if (node_id > 100) return -1;
    if (dayan_inv_cmd) rpm = -rpm;
    dayan_last_cmd[node_id] = rpm;
    int16_t reg = dayan_rpm_to_reg(rpm);
    return reg_write16(node_id, DAYAN_VEL_REG_ADDR, (uint16_t)reg);
}

int App_Servo_GetActualVelocity(uint8_t node_id, int32_t *rpm)
{
    if (!rpm || node_id > 100) return -1;

    /* bus-off 自动恢复: 中断回调只置位, 这里 (控制环任务上下文) 执行重配.
     * 放在 #if DAYAN_DEBUG 之外, 确保生产构建也能自愈. */
    if (can_need_recover) {
        can_need_recover = 0;
        fdcan_recover();
    }

#if DAYAN_DEBUG
    /* 每秒打印一次总线状态 + 新收到的帧 + 命令/反馈对比 (控制环 10ms 调用此函数) */
    {
        static uint32_t last_diag = 0;
        uint32_t now = HAL_GetTick();
        if (now - last_diag > 1000) {
            last_diag = now;
            dayan_print_tec("diag");
            dayan_print_rx_buf();
            printf("[CAN DBG] bp=%d inv_fb=%d inv_cmd=%d | L cmd=%ld act=%ld | R cmd=%ld act=%ld\r\n",
                   (int)dayan_bypass_pid, (int)dayan_inv_fb, (int)dayan_inv_cmd,
                   (long)dayan_last_cmd[CANOPEN_NODE_LEFT],  (long)node_states[CANOPEN_NODE_LEFT].actual_rpm,
                   (long)dayan_last_cmd[CANOPEN_NODE_RIGHT], (long)node_states[CANOPEN_NODE_RIGHT].actual_rpm);
        }
    }
#endif

    int32_t r;
    int ret;
    /* 心跳每 20ms 刷新缓存, 新鲜则直接返回 (零阻塞) */
    if ((HAL_GetTick() - node_states[node_id].last_upd_ms) < 200) {
        r   = node_states[node_id].actual_rpm;
        ret = 0;
    } else {
        /* 心跳未开/超时, 主动读 0xE4 (输出转速).
         * 节流: 最多每 100ms 读一次 —— reg_read16 内 can_wait_resp 最多阻塞 50ms,
         * 若每个 10ms 控制环都阻塞读, 会拖垮控制任务. comm_loss 时电机已被
         * comm_loss_stop 停转, 反馈值不重要, 节流期间直接返回缓存即可. */
        static uint32_t last_active_ms = 0;
        uint32_t now2 = HAL_GetTick();
        if (now2 - last_active_ms >= 100) {
            last_active_ms = now2;
            uint16_t v;
            if (reg_read16(node_id, REG_OUTPUT_SPEED, &v) == 0) {
                node_states[node_id].actual_rpm = dayan_reg_to_rpm((int16_t)v);
                node_states[node_id].last_upd_ms = now2;
                r   = node_states[node_id].actual_rpm;
                ret = 0;
            } else {
                r   = node_states[node_id].actual_rpm;
                ret = -1;
            }
        } else {
            r   = node_states[node_id].actual_rpm;
            ret = -1;
        }
    }
    /* 运行时符号校正: 反馈取反 (保持与下发命令同号, 消除底盘 PID 外环正反馈) */
    *rpm = dayan_inv_fb ? -r : r;
    return ret;
}

int App_Servo_GetStatusword(uint8_t node_id, uint16_t *status)
{
    if (!status || node_id > 100) return -1;

    /* 用独立的 status_upd_ms 判断新鲜度 (不能用 last_upd_ms, 否则被心跳永久刷新鲜) */
    if ((HAL_GetTick() - node_states[node_id].status_upd_ms) < 200) {
        *status = node_states[node_id].status;
        return 0;
    }
    uint16_t v;
    if (reg_read16(node_id, REG_FAULT_STATUS, &v) == 0) {
        node_states[node_id].status = (uint16_t)(v & 0x00FF);   /* 低 8 位 Status_word */
        node_states[node_id].status_upd_ms = HAL_GetTick();
    }
    *status = node_states[node_id].status;
    return 0;
}

/* ======================== 启动 / 停止 ======================== */
/* 配置单节点: 自动报告 (电流+速度, 20ms) + 通讯中断自动停机 */
static int node_config_init(uint8_t node)
{
    if (reg_write16(node, REG_CAN_REPORT_ITEM, REPORT_ITEM_CURR_SPD) != 0) return -1;
    if (reg_write16(node, REG_CAN_REPORT_TIME, 20) != 0) return -1;   /* 20ms 间隔 (>10 生效) */
    /* 开启 CAN 断连自动停机 (0x1C = 0x0007): 通讯丢失时电机自动停止 (安全保护) */
    if (reg_write16(node, REG_COMM_LOSS_STOP, DY_COMM_LOSS_STOP_ON) != 0) return -1;
    return 0;
}

#if DAYAN_DEBUG
static void dayan_print_tec(const char *tag)
{
    FDCAN_ErrorCountersTypeDef ec;
    HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec);
    printf("[CAN] %s TEC=%lu REC=%lu\r\n", tag,
           (unsigned long)ec.TxErrorCnt, (unsigned long)ec.RxErrorCnt);
}
static void dayan_print_rx_buf(void)
{
    while (rx_dbg_printed < rx_dbg_w) {
        uint8_t i = rx_dbg_printed++;
        uint8_t fc = (rx_dbg[i].len >= 2) ? rx_dbg[i].data[1] : 0;
        printf("[CAN RX] id=0x%03lX len=%u fc=0x%02X%s data=",
               (unsigned long)rx_dbg[i].id, rx_dbg[i].len, fc,
               (fc == FC_AUTO_REPORT) ? " [HB]" : "");
        for (uint8_t k = 0; k < rx_dbg[i].len; k++)
            printf("%02X ", rx_dbg[i].data[k]);
        printf("\r\n");
    }
    /* 打印完即复位写指针 -> 缓冲始终保留最近 N 帧, 运行期心跳持续可见
     * (之前填满 8 帧后不再采集, 导致运行时心跳原始字节完全看不到) */
    rx_dbg_w = 0;
    rx_dbg_printed = 0;
}

/* 组号扫描: 逐个试组号 0..15, 找出电机实际响应的组号.
 * 每组发一帧读 reg 0xE4, 打印: 发帧入队结果 / TEC / 是否收到匹配应答.
 * 判读 (can_send 返回 0=入队成功, -1=失败):
 *   tx=OK  & TEC=0 & 无 RESP -> 帧发出且被 ACK, 但电机不回 (组号/寄存器不对 / 被占用)
 *   tx=OK  & TEC 爬升        -> 帧发出但无人 ACK (电机不在总线 / 波特率 / 接线)
 *   tx=FAIL                  -> 帧没入队 (FDCAN TX 异常, 看 [TXDBG]) */
static void dayan_group_scan(uint8_t node)
{
    printf("\r\n[SCAN] ===== group scan node=%u (req=0x%03X resp=0x%03X) read 0xE4 =====\r\n",
           (unsigned)node, (unsigned)DAYAN_CAN_ID_REQ(node), (unsigned)DAYAN_CAN_ID_RESP(node));
    for (uint8_t g = 0; g <= 15; g++) {
        uint8_t f[8];
        build_read(g, REG_OUTPUT_SPEED, f);   /* Byte0 = 组号 g */
        rx_done = 0;
        int txok = can_send(DAYAN_CAN_ID_REQ(node), f);
        uint32_t t0 = HAL_GetTick();
        while ((HAL_GetTick() - t0) < 50) {
            if (rx_done && rx_node == DAYAN_CAN_ID_RESP(node)) break;
        }
        FDCAN_ErrorCountersTypeDef ec;
        HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec);
        const char *r = (rx_done && rx_node == DAYAN_CAN_ID_RESP(node)) ? "<== RESP" : "";
        printf("[SCAN] grp=%u  tx=%s  TEC=%lu  REC=%lu  %s\r\n",
               g, (txok == 0) ? "OK" : "FAIL",
               (unsigned long)ec.TxErrorCnt, (unsigned long)ec.RxErrorCnt, r);
    }
    dayan_print_rx_buf();   /* 打印扫描期间收到的任何原始帧 */
    printf("[SCAN] ===== done =====\r\n\r\n");
}
#endif

int App_CANopen_Start(void)
{
    /* 与 Kinco 对齐: Start 自包含 FDCAN 初始化.
     * app_freertos.c 正常路径只调 Start 不调 Init (Init 仅嗅探模式调),
     * 故此处必须兜底, 否则 can_ready=0, 所有发帧直接失败. */
    if (!can_ready) App_CANopen_Init();
    printf("[CAN] Dayan driver start (req=id, resp=id 同ID, 实测抓包)\r\n");
    printf("[CAN] vel_reg=0x%02X, write_ratio=%d read_ratio=%d, accel=%d*100ms decel=%d*100ms, comm_loss_stop=ON\r\n",
           DAYAN_VEL_REG_ADDR, DAYAN_VEL_WRITE_RATIO, DAYAN_VEL_READ_RATIO,
           DAYAN_ACCEL_100MS, DAYAN_DECEL_100MS);

#if DAYAN_DEBUG
    /* 电机 ACK 但不应答 -> 扫描组号 0~15 找出电机实际响应的组号 */
    dayan_group_scan(DAYAN_NODE_LEFT);
#endif

#if (DAYAN_SINGLE_NODE_TEST != 2)
    node_config_init(DAYAN_NODE_LEFT);
    if (App_Servo_Enable(DAYAN_NODE_LEFT) != 0) {
        printf("[CAN] LEFT enable FAIL\r\n");
    } else {
        printf("[CAN] LEFT enabled (velocity-PC, heartbeat 20ms)\r\n");
    }
#endif
#if (DAYAN_SINGLE_NODE_TEST != 1)
    node_config_init(DAYAN_NODE_RIGHT);
    if (App_Servo_Enable(DAYAN_NODE_RIGHT) != 0) {
        printf("[CAN] RIGHT enable FAIL\r\n");
    } else {
        printf("[CAN] RIGHT enabled (velocity-PC, heartbeat 20ms)\r\n");
    }
#endif

#if DAYAN_DEBUG
    /* 使能序列结束后: 打印错误计数器 + 已收到的原始帧 */
    dayan_print_tec("after enable");
    dayan_print_rx_buf();
#endif
    return 0;
}

void App_CANopen_Stop(void)
{
#if (DAYAN_SINGLE_NODE_TEST != 2)
    App_Servo_Disable(DAYAN_NODE_LEFT);
#endif
#if (DAYAN_SINGLE_NODE_TEST != 1)
    App_Servo_Disable(DAYAN_NODE_RIGHT);
#endif
}

/* ======================== 运行时调试接口 (USART1 命令调用, 仅大研构建存在) ========================
 * 符号约定排查: 烧一版固件, 通过 USART1 发 f / c 在线切换, 找到 act 稳定跟随 tgt 的组合.
 *   which=0 -> 反馈取反 (inv_fb) ; which=1 -> 命令取反 (inv_cmd).
 * 这两个符号只存在于 DAYAN_DRIVER_ENABLED 构建; Kinco 构建中 app_uart_cmd.c 的对应
 * 命令被 #if DAYAN_DRIVER_ENABLED 编译掉, 不会产生未定义符号. */
void App_Dayan_ToggleSign(int which)
{
    if (which == 0) {
        dayan_inv_fb = dayan_inv_fb ? 0 : 1;
        printf("[CAN] toggle: inv_fb=%d (feedback sign)\r\n", (int)dayan_inv_fb);
    } else if (which == 1) {
        dayan_inv_cmd = dayan_inv_cmd ? 0 : 1;
        printf("[CAN] toggle: inv_cmd=%d (command sign)\r\n", (int)dayan_inv_cmd);
    } else {
        printf("[CAN] usage: f=toggle feedback, c=toggle command (now inv_fb=%d inv_cmd=%d)\r\n",
               (int)dayan_inv_fb, (int)dayan_inv_cmd);
    }
}

/* 返回 1 = 旁路外环 PID (cmd 直给 target), 0 = 走 chassis PID. chassis 控制环调用. */
int App_Dayan_BypassPID(void)
{
    return dayan_bypass_pid ? 1 : 0;
}

/* 切换外环 PID 旁路 (命令 p). 默认 ON, 与厂家上位机开环行为一致. */
void App_Dayan_ToggleBypassPID(void)
{
    dayan_bypass_pid = dayan_bypass_pid ? 0 : 1;
    printf("[CAN] toggle: bypass_pid=%d (%s)\r\n", (int)dayan_bypass_pid,
           dayan_bypass_pid ? "ON: cmd=target (use motor inner loop)" : "OFF: chassis PID outer loop");
}

/* ======================== 抱闸运行时接口 (app_chassis 调用) ========================
 * 急停: 失能电机 -> 内部自动抱闸 (厂家确认: 无独立抱闸寄存器, 抱闸随使能管理).
 * 后续收到非零运动指令时, 控制环自动使能松闸恢复. */
void App_Dayan_BrakeLock(void)
{
    if (dayan_brake_state == BRAKE_LOCKED) return;  /* 已失能/抱闸, 不重复发帧 */
    dayan_brake_set_all(0);                          /* 失能 = 抱闸 */
    dayan_brake_state = BRAKE_LOCKED;
    printf("[CAN] BRAKE LOCKED (e-stop: disabled)\r\n");
}

/* 控制环每 10ms 调用: 返回 1=抱闸未就绪 (释放中/锁死且有运动指令), 调用方须把左右
 * cmd 强制 0; 返回 0=已释放就绪, 可正常下发运动. 非阻塞 (用 HAL_GetTick 计时). */
int App_Dayan_BrakeNotReady(int32_t left_cmd, int32_t right_cmd)
{
    if (dayan_brake_manual) return 0;   /* 手动测试模式: 控制环不自动管理使能, 直接放行 */
    if (dayan_brake_state == BRAKE_RELEASED) return 0;          /* 已就绪 */

    if (left_cmd == 0 && right_cmd == 0) {
        /* 无运动指令: 释放中继续计时仍不允许运动; 锁死则 cmd 本就为 0 无需强制 */
        return (dayan_brake_state == BRAKE_RELEASING) ? 1 : 0;
    }

    /* 有非零运动指令 -> 需使能松闸 */
    if (dayan_brake_state == BRAKE_LOCKED) {
        dayan_brake_set_all(1);
        dayan_brake_release_t0 = HAL_GetTick();
        dayan_brake_state = BRAKE_RELEASING;
        printf("[CAN] BRAKE releasing (motion cmd), hold %ums...\r\n", DAYAN_BRAKE_RELEASE_DELAY_MS);
        return 1;
    }
    /* BRAKE_RELEASING: 计时到则就绪 */
    if ((HAL_GetTick() - dayan_brake_release_t0) >= DAYAN_BRAKE_RELEASE_DELAY_MS) {
        dayan_brake_state = BRAKE_RELEASED;
        printf("[CAN] BRAKE released, motion allowed\r\n");
        return 0;
    }
    return 1;
}

/* ======================== 抱闸手动测试通道 (Modbus 0x0007) ========================
 * 通过使能/失能直接控制抱闸 (厂家确认: 抱闸由使能内部自动管理), 绕过控制环,
 * 用于硬件验证抱闸是否真的动作. release=使能(松闸), lock=失能(抱闸).
 * 进入手动模式后, 控制环不再自动使能/失能 (BrakeNotReady 恒返回 0);
 * 调 BrakeAuto() 重新使能并恢复自动管理. */
void App_Dayan_BrakeTest(uint8_t release)
{
    dayan_brake_manual = 1;
    dayan_brake_set_all(release ? 1 : 0);
    dayan_brake_state = release ? BRAKE_RELEASED : BRAKE_LOCKED;
    printf("[CAN] BRAKE TEST manual: %s\r\n", release ? "RELEASE" : "LOCK");
}

void App_Dayan_BrakeAuto(void)
{
    dayan_brake_manual = 0;
    if (dayan_brake_state != BRAKE_RELEASED) {
        dayan_brake_set_all(1);                    /* 重新使能 (松闸) */
        dayan_brake_release_t0 = HAL_GetTick();
        dayan_brake_state = BRAKE_RELEASING;       /* 走正常释放计时, 200ms 后就绪 */
    }
    printf("[CAN] BRAKE back to AUTO management\r\n");
}

int App_Dayan_BrakeIsManual(void)
{
    return dayan_brake_manual ? 1 : 0;
}

void App_Dayan_PrintDiag(void)
{
#if DAYAN_DEBUG
    dayan_print_tec("manual");
    dayan_print_rx_buf();
#endif
    printf("[CAN DBG] inv_fb=%d inv_cmd=%d | L cmd=%ld act=%ld | R cmd=%ld act=%ld\r\n",
           (int)dayan_inv_fb, (int)dayan_inv_cmd,
           (long)dayan_last_cmd[CANOPEN_NODE_LEFT],  (long)node_states[CANOPEN_NODE_LEFT].actual_rpm,
           (long)dayan_last_cmd[CANOPEN_NODE_RIGHT], (long)node_states[CANOPEN_NODE_RIGHT].actual_rpm);
}

#endif /* DAYAN_DRIVER_ENABLED */
