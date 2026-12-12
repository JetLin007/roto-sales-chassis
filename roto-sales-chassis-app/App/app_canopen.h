#ifndef __APP_CANOPEN_H__
#define __APP_CANOPEN_H__

#include <stdint.h>

/* ======================== 波特率配置 ======================== */
/* Kinco 驱动器默认 CAN 波特率通常为 1Mbps，如需修改请同步改驱动器 */
#define CANOPEN_BAUDRATE_1M      1
#define CANOPEN_BAUDRATE_500K    2
#define CANOPEN_BAUDRATE_250K    3
#ifndef CANOPEN_BAUDRATE
#define CANOPEN_BAUDRATE         CANOPEN_BAUDRATE_500K
#endif

/* ======================== 节点 ID ======================== */
/* 左右轮电机节点 ID (由驱动器拨码开关决定) */
#ifndef CANOPEN_NODE_LEFT
#define CANOPEN_NODE_LEFT        1
#endif
#ifndef CANOPEN_NODE_RIGHT
#define CANOPEN_NODE_RIGHT       2
#endif

/* 单节点测试模式:
 *   0 = 双电机 (左右都操作)
 *   1 = 只测左节点 (ID=1), 跳过右节点
 *   2 = 只测右节点 (ID=2), 跳过左节点
 * 调试单台电机时设为对应节点号, 双电机运行时设为 0
 */
#ifndef CANOPEN_SINGLE_NODE_TEST
#define CANOPEN_SINGLE_NODE_TEST  0
#endif

/* CAN 总线嗅探模式 (调试新电机协议用, 例如大研 IDS850):
 *   1 = 只接收并打印所有 CAN 帧 (ID + 数据), 不跑 SDO/NMT/电机控制
 *   0 = 正常 CANopen 运行
 * 烧录嗅探固件后, 给目标电机上电/发指令, 从 USART1 抓帧即可. */
#ifndef CAN_SNIFFER_MODE
#define CAN_SNIFFER_MODE 0
#endif
#if CAN_SNIFFER_MODE
void App_Sniffer_PrintPending(void);
#endif

/* ======================== 电机参数 ======================== */
/* 编码器分辨率 (单圈脉冲数 x4, 典型 2500 线编码器 = 10000) */
#ifndef CANOPEN_ENCODER_RESOLUTION
#define CANOPEN_ENCODER_RESOLUTION   10000
#endif

/* 速度单位换算: Kinco 驱动器内部速度单位为 DEC, 而非 rpm
 *   DEC = (rpm * 512 * 编码器分辨率) / 1875
 *   rpm = DEC * 1875 / (512 * 编码器分辨率)
 * 例如编码器分辨率=10000 时, 1rpm ≈ 2730 DEC
 */
static inline int32_t rpm_to_dec(int32_t rpm)
{
    return (int32_t)((int64_t)rpm * 512 * CANOPEN_ENCODER_RESOLUTION / 1875);
}
static inline int32_t dec_to_rpm(int32_t dec)
{
    return (int32_t)((int64_t)dec * 1875 / (512 * CANOPEN_ENCODER_RESOLUTION));
}

/* ======================== DSP402 工作模式 ======================== */
#define OP_MODE_PROFILE_POSITION  1
#define OP_MODE_VELOCITY          3     /* 速度模式 (带位置+速度环) */
#define OP_MODE_TORQUE            4
#define OP_MODE_HOMING            6
#define OP_MODE_INTERPOLATED      7
#define OP_MODE_IMMEDIATE_VELOCITY (-3) /* 立即速度模式 (仅速度环, AGV 推荐) */

/* ======================== 控制字 (0x6040, 参考 Kinco 手册) ======================== */
#define CW_SHUTDOWN              0x0006  /* 电机断电 (shutdown) */
#define CW_SWITCH_ON             0x0007  /* 上电 (switch on) */
#define CW_ENABLE_OPERATION      0x000F  /* 使能运行 (enable operation) */
#define CW_DISABLE_VOLTAGE       0x0000  /* 禁止电压 */
#define CW_QUICK_STOP            0x000B  /* 快速停止 (手册值 0x0B) */
#define CW_FAULT_RESET           0x0086  /* 清除内部故障 (手册值 0x86, bit7=1) */

/* ======================== 状态字掩码 ======================== */
#define SW_READY_TO_SWITCH_ON    0x0001
#define SW_SWITCHED_ON           0x0002
#define SW_OPERATION_ENABLED     0x0004
#define SW_FAULT                 0x0008
#define SW_VOLTAGE_ENABLED       0x0010
#define SW_QUICK_STOP            0x0020
#define SW_SWITCH_ON_DISABLED    0x0040
#define SW_WARNING               0x0080

/* ======================== 初始化与启动 ======================== */
/* 初始化 FDCAN (波特率/滤波器) 并启动 CAN 控制器 */
void App_CANopen_Init(void);

/* 启动 CANopen: NMT 使能节点 + 配置速度模式 + 使能电机 */
int App_CANopen_Start(void);

/* 停止所有电机 (控制字写 6) */
void App_CANopen_Stop(void);

/* ======================== 电机速度控制 API ======================== */
/* 设置目标速度 (单位: rpm, 正值正转, 负值反转) */
int App_Servo_SetVelocity(uint8_t node_id, int32_t rpm);

/* 读取实际速度 (单位: rpm) */
int App_Servo_GetActualVelocity(uint8_t node_id, int32_t *rpm);

/* 读取状态字 */
int App_Servo_GetStatusword(uint8_t node_id, uint16_t *status);

/* 使能电机 (速度模式) */
int App_Servo_Enable(uint8_t node_id);

/* 失能电机 */
int App_Servo_Disable(uint8_t node_id);

/* 设置工作模式 */
int App_Servo_SetMode(uint8_t node_id, int8_t mode);

/* ======================== 低层次 CANopen (供调试/扩展) ======================== */
/* SDO 写 (expedited, 1/2/4 字节) */
int App_CANopen_SDO_Write(uint8_t node_id, uint16_t index, uint8_t subindex,
                          uint32_t data, uint8_t data_len);

/* SDO 读 (expedited, 返回 4 字节数据) */
int App_CANopen_SDO_Read(uint8_t node_id, uint16_t index, uint8_t subindex,
                         uint32_t *data, uint8_t *data_len);

/* NMT 命令 */
void App_CANopen_NMT(uint8_t node_id, uint8_t command);

#endif /* __APP_CANOPEN_H__ */
