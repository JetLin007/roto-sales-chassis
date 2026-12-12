/**
  ******************************************************************************
  * @file    app_canopen.c
  * @brief   CANopen 通信层 (FDCAN + SDO + NMT) 及 Kinco 伺服速度模式控制
  *
  * 协议参考: CiA 402 (DSP402) / Kinco 低压伺服驱动器手册
  *  - 控制字 0x6040, 状态字 0x6041
  *  - 工作模式 0x6060 (3=速度模式, -3=立即速度模式)
  *  - 目标速度 0x60FF (单位 rpm), 实际速度 0x606C
  ******************************************************************************
  */
#include "app_canopen.h"
#include "main.h"
#include "fdcan.h"
#include <stdio.h>
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;

/* ======================== 内部状态 ======================== */
static volatile uint8_t  can_ready = 0;          /* FDCAN 已启动 */
static volatile uint8_t  sdo_done = 0;           /* SDO 传输完成标志 */
static volatile uint8_t  sdo_result = 0;         /* SDO 结果: 1=成功 2=超时 */
static volatile uint32_t sdo_rx_data = 0;        /* SDO 读返回数据 */
static volatile uint8_t  sdo_rx_len = 0;         /* SDO 读返回字节数 */

/* 最近一次收到的 TPDO/状态数据 (按节点) */
typedef struct {
    uint16_t statusword;
    int32_t  actual_velocity;  /* rpm */
    uint32_t last_update_ms;
    uint8_t  tpdo_reconfigured; /* 该节点 TPDO1 是否已重配置 */
} servo_state_t;

static servo_state_t servo_states[16]; /* node_id 1..15 */

#if CAN_SNIFFER_MODE
/* 嗅探模式: 中断→任务的帧缓冲 (环形) */
#define SNIFFER_BUF_SIZE 64
typedef struct {
    uint32_t id;
    uint8_t  ide;   /* 0=标准帧, 1=扩展帧 */
    uint8_t  len;
    uint8_t  data[8];
} sniff_frame_t;
static volatile sniff_frame_t sniff_buf[SNIFFER_BUF_SIZE];
static volatile uint32_t sniff_head = 0; /* ISR 写 */
static volatile uint32_t sniff_tail = 0; /* 任务读 */
#endif

/* ======================== FDCAN 重配置 ======================== */
/* FDCAN 内核时钟 = PCLK1 = 170MHz (HSE=8M, PLL=170M, APB1=1) */
static void FDCAN_Reconfigure(void)
{
    FDCAN_FilterTypeDef sFilterConfig;

    HAL_FDCAN_DeInit(&hfdcan1);

    hfdcan1.Instance = FDCAN1;
    hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
    hfdcan1.Init.AutoRetransmission = ENABLE;   /* 允许自动重传, 提高可靠性 */
    hfdcan1.Init.TransmitPause = DISABLE;
    hfdcan1.Init.ProtocolException = DISABLE;

#if (CANOPEN_BAUDRATE == CANOPEN_BAUDRATE_1M)
    hfdcan1.Init.NominalPrescaler = 10;
#elif (CANOPEN_BAUDRATE == CANOPEN_BAUDRATE_500K)
    hfdcan1.Init.NominalPrescaler = 20;
#else /* 250K */
    hfdcan1.Init.NominalPrescaler = 40;
#endif
    hfdcan1.Init.NominalSyncJumpWidth = 1;
    hfdcan1.Init.NominalTimeSeg1 = 13;  /* 采样点 ~82% */
    hfdcan1.Init.NominalTimeSeg2 = 3;

    hfdcan1.Init.DataPrescaler = 1;
    hfdcan1.Init.DataSyncJumpWidth = 1;
    hfdcan1.Init.DataTimeSeg1 = 1;
    hfdcan1.Init.DataTimeSeg2 = 1;

    hfdcan1.Init.StdFiltersNbr = 8;
    hfdcan1.Init.ExtFiltersNbr = 0;
    hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;

    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
        printf("[CAN] FDCAN_Init FAILED\r\n");
        return;
    }

    /* 配置标准 ID 滤波器: 接收 SDO 响应/TPDO/心跳 (0x180~0x7FF) */
    sFilterConfig.IdType       = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex  = 0;
    sFilterConfig.FilterType   = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
#if CAN_SNIFFER_MODE
    sFilterConfig.FilterID1    = 0x000;  /* 嗅探: 放行全部标准帧 */
    sFilterConfig.FilterID2    = 0x7FF;
#else
    sFilterConfig.FilterID1    = 0x180;
    sFilterConfig.FilterID2    = 0x7FF;
#endif
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
        printf("[CAN] Filter config FAILED\r\n");
    }

    /* 全局滤波器: 拒绝未匹配的标准/扩展帧 */
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    /* 使能 RX FIFO 0 新消息中断 */
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

    /* 启动 FDCAN */
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        printf("[CAN] FDCAN_Start FAILED\r\n");
        return;
    }
    can_ready = 1;
    printf("[CAN] FDCAN started @ %s\r\n",
#if (CANOPEN_BAUDRATE == CANOPEN_BAUDRATE_1M)
           "1Mbps"
#elif (CANOPEN_BAUDRATE == CANOPEN_BAUDRATE_500K)
           "500kbps"
#else
           "250kbps"
#endif
           );
}

/* 自动波特率检测: 依次尝试 500K/1M/250K, 返回能收到 ACK 的波特率 */
static uint8_t CAN_AutoBaudDetect(void)
{
    uint8_t bauds[] = {CANOPEN_BAUDRATE_500K, CANOPEN_BAUDRATE_1M, CANOPEN_BAUDRATE_250K};
    const char *names[] = {"500K", "1M", "250K"};
    uint8_t nmt_frame[2] = {0x01, 0x00};

    printf("[CAN] Auto baud detect...\r\n");

    for (int i = 0; i < 3; i++) {
        /* 按当前波特率重新配置 FDCAN (关闭自动重传) */
        HAL_FDCAN_DeInit(&hfdcan1);
        hfdcan1.Instance = FDCAN1;
        hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
        hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
        hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
        hfdcan1.Init.AutoRetransmission = DISABLE;
        hfdcan1.Init.TransmitPause = DISABLE;
        hfdcan1.Init.ProtocolException = DISABLE;
        switch (bauds[i]) {
        case CANOPEN_BAUDRATE_1M:   hfdcan1.Init.NominalPrescaler = 10; break;
        case CANOPEN_BAUDRATE_500K: hfdcan1.Init.NominalPrescaler = 20; break;
        default:                    hfdcan1.Init.NominalPrescaler = 40; break;
        }
        hfdcan1.Init.NominalSyncJumpWidth = 1;
        hfdcan1.Init.NominalTimeSeg1 = 13;
        hfdcan1.Init.NominalTimeSeg2 = 3;
        hfdcan1.Init.DataPrescaler = 1;
        hfdcan1.Init.DataSyncJumpWidth = 1;
        hfdcan1.Init.DataTimeSeg1 = 1;
        hfdcan1.Init.DataTimeSeg2 = 1;
        hfdcan1.Init.StdFiltersNbr = 8;
        hfdcan1.Init.ExtFiltersNbr = 0;
        hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
        HAL_FDCAN_Init(&hfdcan1);
        HAL_FDCAN_Start(&hfdcan1);

        /* 清空错误计数器 */
        hfdcan1.Instance->ECR = 0;

        /* 发送 NMT 帧 */
        FDCAN_TxHeaderTypeDef tx = {0};
        tx.Identifier = 0x000;
        tx.IdType = FDCAN_STANDARD_ID;
        tx.TxFrameType = FDCAN_DATA_FRAME;
        tx.DataLength = 2;
        tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        tx.BitRateSwitch = FDCAN_BRS_OFF;
        tx.FDFormat = FDCAN_CLASSIC_CAN;
        tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        tx.MessageMarker = 0;
        HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, nmt_frame);

        HAL_Delay(30);

        FDCAN_ErrorCountersTypeDef ec;
        HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec);
        printf("[CAN]   try %s: TEC=%lu\r\n", names[i], (unsigned long)ec.TxErrorCnt);

        if (ec.TxErrorCnt == 0) {
            printf("[CAN]   %s ACK OK!\r\n", names[i]);
            return bauds[i];
        }
    }

    printf("[CAN] Auto baud detect FAILED (no ACK at any rate)\r\n");
    return CANOPEN_BAUDRATE;
}

/* ======================== CAN 帧收发 ======================== */
static int CAN_SendFrame(uint16_t id, const uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef txHeader;
    if (!can_ready) return -1;
    if (len > 8) len = 8;

    txHeader.Identifier = id;
    txHeader.IdType = FDCAN_STANDARD_ID;
    txHeader.TxFrameType = FDCAN_DATA_FRAME;
    txHeader.DataLength = len; /* DLC 值 0~15, HAL 内部左移 16 位写入 TX 元素 */
    txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txHeader.BitRateSwitch = FDCAN_BRS_OFF;
    txHeader.FDFormat = FDCAN_CLASSIC_CAN;
    txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txHeader.MessageMarker = 0;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &txHeader, (uint8_t *)data) != HAL_OK) {
        return -1;
    }
    return 0;
}

/* HAL 回调: RX FIFO 0 收到新消息 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[8];

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0) return;

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK)
            break;

        uint16_t id = (uint16_t)rxHeader.Identifier;
        /* DataLength 是 DLC 值 0~15, 转换为字节数 */
        static const uint8_t dlc_to_bytes[] = {0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
        uint8_t len = (rxHeader.DataLength <= 15) ? dlc_to_bytes[rxHeader.DataLength] : 8;

#if CAN_SNIFFER_MODE
        /* 嗅探模式: 缓存所有收到的帧, 由任务打印; 不做任何协议解析 */
        sniff_buf[sniff_head].id  = rxHeader.Identifier;
        sniff_buf[sniff_head].ide = (rxHeader.IdType == FDCAN_EXTENDED_ID) ? 1 : 0;
        sniff_buf[sniff_head].len = len;
        for (uint8_t i = 0; i < len && i < 8; i++)
            sniff_buf[sniff_head].data[i] = rxData[i];
        sniff_head = (sniff_head + 1) % SNIFFER_BUF_SIZE;
        continue;
#endif

        /* ---- SDO 响应 (0x580 + node) ---- */
        if (id >= 0x580 && id <= 0x58F) {
            uint8_t node = (uint8_t)(id - 0x580);
            uint8_t cs = rxData[0];
            (void)node;

            if (cs == 0x60) {
                /* 写成功 */
                sdo_rx_len = 0;
                sdo_result = 1;
            } else if ((cs & 0xE0) == 0x40) {
                /* 读成功 (expedited) */
                sdo_rx_data = 0;
                uint8_t n = (cs >> 2) & 0x03; /* 0=4bytes,1=3bytes,2=2bytes,3=1byte */
                sdo_rx_len = (n == 0) ? 4 : (4 - n);
                for (uint8_t i = 0; i < 4; i++)
                    sdo_rx_data |= ((uint32_t)rxData[4 + i]) << (8 * i);
                sdo_result = 1;
            } else if (cs == 0x80) {
                /* SDO 中止 */
                sdo_result = 0; /* 失败 */
            }
            sdo_done = 1;
        }
        /* ---- TPDO1 (0x180 + node) ----
         * 默认映射: 实际位置(4B) + 状态字(2B)
         * 重配置后映射: 状态字(2B) + 实际速度(4B)
         * 两种布局都解析, 按 6 字节帧处理:
         *   - 若我们已重配置 TPDO1 (tpdo_reconfigured=1), 按 状态字+实际速度 解析
         *   - 否则按默认 实际位置+状态字 解析 (状态字在末尾 2 字节)
         */
        else if (id >= 0x180 && id <= 0x18F) {
            uint8_t node = (uint8_t)(id - 0x180);
            if (node < 16 && len >= 6) {
                if (servo_states[node].tpdo_reconfigured) {
                    /* 重配置后: [0:1]=状态字, [2:5]=实际速度(DEC) */
                    servo_states[node].statusword =
                        (uint16_t)(rxData[0] | (rxData[1] << 8));
                    servo_states[node].actual_velocity =
                        dec_to_rpm((int32_t)(rxData[2] | (rxData[3] << 8) |
                                             (rxData[4] << 16) | (rxData[5] << 24)));
                } else {
                    /* 默认: [0:3]=实际位置, [4:5]=状态字 */
                    servo_states[node].statusword =
                        (uint16_t)(rxData[4] | (rxData[5] << 8));
                }
                servo_states[node].last_update_ms = HAL_GetTick();
            }
        }
        /* ---- 心跳 (0x700 + node): 可用于节点在线检测 ---- */
        else if (id >= 0x700 && id <= 0x70F) {
            uint8_t node = (uint8_t)(id - 0x700);
            if (node < 16) {
                servo_states[node].last_update_ms = HAL_GetTick();
            }
        }
    }
}

/* ======================== SDO (expedited) ======================== */
static int SDO_WaitDone(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    while (!sdo_done) {
        if ((HAL_GetTick() - start) >= timeout_ms) {
            sdo_result = 2; /* 超时 */
            sdo_done = 1;
            return 0;
        }
    }
    return (sdo_result == 1) ? 1 : 0;
}

/* 读取并打印 CAN 错误计数器, 用于诊断总线问题 */
static void CAN_DumpErrorCounters(const char *tag)
{
    FDCAN_ErrorCountersTypeDef ec;
    HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec);
    printf("[CAN] %s TEC=%lu REC=%lu LEC=0x%lx EALC=0x%lx\r\n",
           tag, (unsigned long)ec.TxErrorCnt, (unsigned long)ec.RxErrorCnt,
           (unsigned long)ec.ErrorLogging, (unsigned long)ec.RxErrorPassive);
}

int App_CANopen_SDO_Write(uint8_t node_id, uint16_t index, uint8_t subindex,
                          uint32_t data, uint8_t data_len)
{
    uint8_t buf[8] = {0};
    uint8_t cs;

    switch (data_len) {
        case 1: cs = 0x2F; break;
        case 2: cs = 0x2B; break;
        case 4: cs = 0x23; break;
        default: cs = 0x23; data_len = 4; break;
    }
    buf[0] = cs;
    buf[1] = (uint8_t)(index & 0xFF);
    buf[2] = (uint8_t)((index >> 8) & 0xFF);
    buf[3] = subindex;
    buf[4] = (uint8_t)(data & 0xFF);
    buf[5] = (uint8_t)((data >> 8) & 0xFF);
    buf[6] = (uint8_t)((data >> 16) & 0xFF);
    buf[7] = (uint8_t)((data >> 24) & 0xFF);

    sdo_done = 0;
    sdo_result = 0;
    if (CAN_SendFrame((uint16_t)(0x600 + node_id), buf, 8) != 0) {
        printf("[SDO] node=%d write 0x%04X.%d SEND FAIL\r\n", node_id, index, subindex);
        return -1;
    }
    if (!SDO_WaitDone(50)) {
        printf("[SDO] node=%d write 0x%04X.%d %s\r\n",
               node_id, index, subindex,
               (sdo_result == 2) ? "TIMEOUT" : "ABORT");
        return -1;
    }
    return 0;
}

int App_CANopen_SDO_Read(uint8_t node_id, uint16_t index, uint8_t subindex,
                         uint32_t *data, uint8_t *data_len)
{
    uint8_t buf[8] = {0};
    buf[0] = 0x40;
    buf[1] = (uint8_t)(index & 0xFF);
    buf[2] = (uint8_t)((index >> 8) & 0xFF);
    buf[3] = subindex;

    sdo_done = 0;
    sdo_result = 0;
    if (CAN_SendFrame((uint16_t)(0x600 + node_id), buf, 8) != 0) return -1;
    if (!SDO_WaitDone(20)) return -1;

    if (data) *data = (uint32_t)sdo_rx_data;
    if (data_len) *data_len = (uint8_t)sdo_rx_len;
    return 0;
}

/* ======================== NMT ======================== */
void App_CANopen_NMT(uint8_t node_id, uint8_t command)
{
    uint8_t buf[2];
    buf[0] = command;
    buf[1] = node_id;
    CAN_SendFrame(0x000, buf, 2);
}

/* ======================== 初始化 ======================== */
void App_CANopen_Init(void)
{
    memset((void *)servo_states, 0, sizeof(servo_states));

    /* 自动检测波特率 (尝试 500K/1M/250K) */
    uint8_t detected = CAN_AutoBaudDetect();

    /* 用检测到的波特率重新配置 (开启滤波+自动重传) */
    if (detected != CANOPEN_BAUDRATE) {
        /* 临时覆盖宏, 直接配置 */
        HAL_FDCAN_DeInit(&hfdcan1);
        hfdcan1.Instance = FDCAN1;
        hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
        hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
        hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
        hfdcan1.Init.AutoRetransmission = ENABLE;
        hfdcan1.Init.TransmitPause = DISABLE;
        hfdcan1.Init.ProtocolException = DISABLE;
        switch (detected) {
        case CANOPEN_BAUDRATE_1M:   hfdcan1.Init.NominalPrescaler = 10; break;
        case CANOPEN_BAUDRATE_500K: hfdcan1.Init.NominalPrescaler = 20; break;
        default:                    hfdcan1.Init.NominalPrescaler = 40; break;
        }
        hfdcan1.Init.NominalSyncJumpWidth = 1;
        hfdcan1.Init.NominalTimeSeg1 = 13;
        hfdcan1.Init.NominalTimeSeg2 = 3;
        hfdcan1.Init.DataPrescaler = 1;
        hfdcan1.Init.DataSyncJumpWidth = 1;
        hfdcan1.Init.DataTimeSeg1 = 1;
        hfdcan1.Init.DataTimeSeg2 = 1;
        hfdcan1.Init.StdFiltersNbr = 8;
        hfdcan1.Init.ExtFiltersNbr = 0;
        hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
        HAL_FDCAN_Init(&hfdcan1);

        FDCAN_FilterTypeDef sFilterConfig = {0};
        sFilterConfig.IdType       = FDCAN_STANDARD_ID;
        sFilterConfig.FilterIndex  = 0;
        sFilterConfig.FilterType   = FDCAN_FILTER_RANGE;
        sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
#if CAN_SNIFFER_MODE
        sFilterConfig.FilterID1    = 0x000;  /* 嗅探: 放行全部标准帧 */
        sFilterConfig.FilterID2    = 0x7FF;
#else
        sFilterConfig.FilterID1    = 0x180;
        sFilterConfig.FilterID2    = 0x7FF;
#endif
        HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig);
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
        HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
        HAL_FDCAN_Start(&hfdcan1);
        can_ready = 1;
        printf("[CAN] Using detected baud rate\r\n");
    } else {
        FDCAN_Reconfigure();
    }
}

/* ======================== 电机控制 API ======================== */
int App_Servo_SetMode(uint8_t node_id, int8_t mode)
{
    /* 0x6060 modes of operation, INT8 */
    return App_CANopen_SDO_Write(node_id, 0x6060, 0x00, (uint32_t)(uint8_t)mode, 1);
}

int App_Servo_Enable(uint8_t node_id)
{
    uint16_t sw = 0;
    uint32_t data; uint8_t len;

    /* 步骤0: 清除故障 (控制字 bit7=1, 0x0080) */
    App_Servo_GetStatusword(node_id, &sw);
    if (sw & 0x0008) {  /* bit3 = Fault */
        printf("[CAN] node=%d in FAULT state (sw=0x%04X), resetting...\r\n", node_id, sw);

        /* 读取错误码 (0x1001 错误寄存器, 0x1003 错误历史) */
        if (App_CANopen_SDO_Read(node_id, 0x1001, 0x00, &data, &len) == 0) {
            printf("[CAN] node=%d error register(0x1001)=0x%02X\r\n", node_id, (uint8_t)data);
        }
        if (App_CANopen_SDO_Read(node_id, 0x1003, 0x01, &data, &len) == 0) {
            printf("[CAN] node=%d last error(0x1003.1)=0x%08X\r\n", node_id, data);
        }

        App_CANopen_SDO_Write(node_id, 0x6040, 0x00, CW_FAULT_RESET, 2);
        HAL_Delay(50);
        App_CANopen_SDO_Write(node_id, 0x6040, 0x00, 0x0000, 2);
        HAL_Delay(20);
        App_Servo_GetStatusword(node_id, &sw);
        printf("[CAN] node=%d after FAULT_RESET: sw=0x%04X\r\n", node_id, sw);
    }

    /* 步骤1: shutdown (0x0006) -> Ready to Switch On */
    if (App_CANopen_SDO_Write(node_id, 0x6040, 0x00, CW_SHUTDOWN, 2) != 0) return -1;
    HAL_Delay(20);
    App_Servo_GetStatusword(node_id, &sw);
    printf("[CAN] node=%d after SHUTDOWN: sw=0x%04X\r\n", node_id, sw);

    /* 步骤2: switch on (0x0007) -> Switched On */
    if (App_CANopen_SDO_Write(node_id, 0x6040, 0x00, CW_SWITCH_ON, 2) != 0) return -1;
    HAL_Delay(20);
    App_Servo_GetStatusword(node_id, &sw);
    printf("[CAN] node=%d after SWITCH_ON: sw=0x%04X\r\n", node_id, sw);

    /* 如果 SWITCH_ON 后进入故障, 读取错误码 */
    if (sw & 0x0008) {
        if (App_CANopen_SDO_Read(node_id, 0x1001, 0x00, &data, &len) == 0) {
            printf("[CAN] node=%d FAULT! error register(0x1001)=0x%02X\r\n", node_id, (uint8_t)data);
        }
        if (App_CANopen_SDO_Read(node_id, 0x1003, 0x01, &data, &len) == 0) {
            printf("[CAN] node=%d FAULT! last error(0x1003.1)=0x%08X\r\n", node_id, data);
        }
    }

    /* 步骤3: enable operation (0x000F) -> Operation Enabled
     * Kinco 速度模式: 需先设置目标速度再使能 */
    App_Servo_SetVelocity(node_id, 0);
    HAL_Delay(10);
    if (App_CANopen_SDO_Write(node_id, 0x6040, 0x00, CW_ENABLE_OPERATION, 2) != 0) return -1;
    HAL_Delay(20);
    App_Servo_GetStatusword(node_id, &sw);
    printf("[CAN] node=%d after ENABLE_OP: sw=0x%04X (expect 0x0237)\r\n", node_id, sw);

    return 0;
}

int App_Servo_Disable(uint8_t node_id)
{
    return App_CANopen_SDO_Write(node_id, 0x6040, 0x00, CW_SHUTDOWN, 2);
}

int App_Servo_SetVelocity(uint8_t node_id, int32_t rpm)
{
    /* 0x60FF target velocity, INT32, 单位 DEC (内部单位)
     * DEC = (rpm * 512 * 编码器分辨率) / 1875
     */
    int32_t dec = rpm_to_dec(rpm);
    return App_CANopen_SDO_Write(node_id, 0x60FF, 0x00, (uint32_t)dec, 4);
}

int App_Servo_GetActualVelocity(uint8_t node_id, int32_t *rpm)
{
    uint32_t data; uint8_t len;
    /* 优先使用 TPDO 缓存 (若该节点已重配置且新鲜), 否则 SDO 读取 0x606C */
    if (node_id < 16 && servo_states[node_id].tpdo_reconfigured &&
        (HAL_GetTick() - servo_states[node_id].last_update_ms) < 100) {
        *rpm = servo_states[node_id].actual_velocity;
        return 0;
    }
    if (App_CANopen_SDO_Read(node_id, 0x606C, 0x00, &data, &len) != 0) return -1;
    /* 0x606C 实际速度, INT32, 单位 DEC, 需换算为 rpm */
    *rpm = dec_to_rpm((int32_t)data);
    return 0;
}

int App_Servo_GetStatusword(uint8_t node_id, uint16_t *status)
{
    if (node_id < 16 &&
        (HAL_GetTick() - servo_states[node_id].last_update_ms) < 100) {
        *status = servo_states[node_id].statusword;
        return 0;
    }
    uint32_t data; uint8_t len;
    if (App_CANopen_SDO_Read(node_id, 0x6041, 0x00, &data, &len) != 0) return -1;
    *status = (uint16_t)data;
    return 0;
}

/* ======================== TPDO1 重配置 ======================== */
/* 将默认 TPDO1 映射(实际位置+状态字)改为 状态字+实际速度,
 * 以便控制循环通过 PDO 快速获取速度反馈, 减少 SDO 读取开销。
 * 映射: 0x60410010(状态字,16bit) + 0x606C0020(实际速度,32bit) = 6 字节
 */
static int TPDO1_Reconfigure(uint8_t node_id)
{
    uint32_t cobid = (uint32_t)(0x180 + node_id);

    /* 1. 禁用 TPDO1 (设置 bit31) */
    if (App_CANopen_SDO_Write(node_id, 0x1800, 0x01, 0x80000000u | cobid, 4) != 0)
        return -1;

    /* 2. 清空映射数量 */
    if (App_CANopen_SDO_Write(node_id, 0x1A00, 0x00, 0, 1) != 0) return -1;

    /* 3. 映射1: 状态字 0x6041.00 (16bit) */
    if (App_CANopen_SDO_Write(node_id, 0x1A00, 0x01, 0x60410010u, 4) != 0) return -1;

    /* 4. 映射2: 实际速度 0x606C.00 (32bit) */
    if (App_CANopen_SDO_Write(node_id, 0x1A00, 0x02, 0x606C0020u, 4) != 0) return -1;

    /* 5. 设置映射数量为 2 */
    if (App_CANopen_SDO_Write(node_id, 0x1A00, 0x00, 2, 1) != 0) return -1;

    /* 6. 传输类型: 异步 (0xFF) */
    if (App_CANopen_SDO_Write(node_id, 0x1800, 0x02, 0xFF, 1) != 0) return -1;

    /* 7. 事件定时器: 10ms 周期上报 */
    if (App_CANopen_SDO_Write(node_id, 0x1800, 0x05, 10, 2) != 0) return -1;

    /* 8. 使能 TPDO1 (清除 bit31) */
    if (App_CANopen_SDO_Write(node_id, 0x1800, 0x01, cobid, 4) != 0) return -1;

    return 0;
}

/* ======================== 启动/停止 ======================== */
#if CAN_SNIFFER_MODE
/* 打印嗅探缓冲中所有待处理帧 (在任务上下文调用, 避免在 ISR 里 printf) */
void App_Sniffer_PrintPending(void)
{
    char line[110];
    while (sniff_tail != sniff_head) {
        sniff_frame_t f = sniff_buf[sniff_tail];
        sniff_tail = (sniff_tail + 1) % SNIFFER_BUF_SIZE;
        int n = snprintf(line, sizeof(line), "[SNIFFER] %s id=0x%0*lX dlc=%u data=",
                         f.ide ? "EXT" : "STD", f.ide ? 8 : 3,
                         (unsigned long)f.id, f.len);
        for (uint8_t i = 0; i < f.len && i < 8 && n < (int)sizeof(line) - 4; i++)
            n += snprintf(line + n, sizeof(line) - n, "%02X ", f.data[i]);
        snprintf(line + n, sizeof(line) - n, "\r\n");
        printf("%s", line);
    }
}
#endif

/* ======================== 启动/停止 ======================== */
int App_CANopen_Start(void)
{
    if (!can_ready) App_CANopen_Init();

#if CAN_SNIFFER_MODE
    printf("[SNIFFER] mode ON: receiving all CAN frames, motor control DISABLED.\r\n");
    return 0;
#endif

    /* 诊断: 打印初始错误计数器 */
    CAN_DumpErrorCounters("init");

    /* 1. NMT 启动所有节点 */
    App_CANopen_NMT(0, 0x01);
    HAL_Delay(100);

    /* 诊断: NMT 后错误计数器 (TEC>0 说明帧无 ACK) */
    CAN_DumpErrorCounters("after NMT");

    /* 2. 重配置 TPDO1 为 状态字+实际速度 */
#if CANOPEN_SINGLE_NODE_TEST != 2
    if (TPDO1_Reconfigure(CANOPEN_NODE_LEFT) == 0) {
        servo_states[CANOPEN_NODE_LEFT].tpdo_reconfigured = 1;
    } else {
        printf("[CAN] LEFT TPDO1 reconfig FAIL\r\n");
    }
#endif
#if CANOPEN_SINGLE_NODE_TEST != 1
    if (TPDO1_Reconfigure(CANOPEN_NODE_RIGHT) == 0) {
        servo_states[CANOPEN_NODE_RIGHT].tpdo_reconfigured = 1;
    } else {
        printf("[CAN] RIGHT TPDO1 reconfig FAIL\r\n");
    }
#endif
    HAL_Delay(50);

    /* 3. 配置为立即速度模式 (-3) 并使能 */
#if CANOPEN_SINGLE_NODE_TEST != 2
    if (App_Servo_SetMode(CANOPEN_NODE_LEFT, OP_MODE_IMMEDIATE_VELOCITY) != 0) {
        printf("[CAN] LEFT set mode FAIL\r\n");
    }
#endif
#if CANOPEN_SINGLE_NODE_TEST != 1
    if (App_Servo_SetMode(CANOPEN_NODE_RIGHT, OP_MODE_IMMEDIATE_VELOCITY) != 0) {
        printf("[CAN] RIGHT set mode FAIL\r\n");
    }
#endif
    HAL_Delay(50);

#if CANOPEN_SINGLE_NODE_TEST != 2
    if (App_Servo_Enable(CANOPEN_NODE_LEFT) != 0) {
        printf("[CAN] LEFT enable FAIL\r\n");
    }
#endif
#if CANOPEN_SINGLE_NODE_TEST != 1
    if (App_Servo_Enable(CANOPEN_NODE_RIGHT) != 0) {
        printf("[CAN] RIGHT enable FAIL\r\n");
    }
#endif
    printf("[CAN] Servos enabled (velocity mode)\r\n");

    /* 诊断: 读取状态字确认驱动器进入 Operation Enabled (0x0037) */
    HAL_Delay(20);
    uint16_t sw = 0;
#if CANOPEN_SINGLE_NODE_TEST != 2
    App_Servo_GetStatusword(CANOPEN_NODE_LEFT, &sw);
    printf("[CAN] LEFT  statusword=0x%04X (expect 0x0037=OpEnabled)\r\n", sw);
#endif
#if CANOPEN_SINGLE_NODE_TEST != 1
    App_Servo_GetStatusword(CANOPEN_NODE_RIGHT, &sw);
    printf("[CAN] RIGHT statusword=0x%04X (expect 0x0037=OpEnabled)\r\n", sw);
#endif

    return 0;
}

void App_CANopen_Stop(void)
{
#if CANOPEN_SINGLE_NODE_TEST != 2
    App_Servo_Disable(CANOPEN_NODE_LEFT);
#endif
#if CANOPEN_SINGLE_NODE_TEST != 1
    App_Servo_Disable(CANOPEN_NODE_RIGHT);
#endif
}
