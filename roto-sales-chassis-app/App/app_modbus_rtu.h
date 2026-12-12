#ifndef __APP_MODBUS_RTU_H__
#define __APP_MODBUS_RTU_H__

#include <stdint.h>

/*
 * Modbus RTU 保持寄存器映射 (功能码 0x03 读 / 0x06 写单个 / 0x10 写多个)
 * 从机地址: 0x01, 波特率 115200 8N1 (USART3 / RS485)
 *
 * 所有速度类寄存器单位为 实际值 × 100, 即分辨率 0.01:
 *   写入 50  -> 0.50 m/s 或 0.50 rad/s
 *   写入 -30 -> -0.30
 */

/* ---- 可读可写 (R/W) ---- */
#define MB_REG_TARGET_LINEAR      0x0000  /* int16, 目标线速度 ×100 (m/s), 写入立即生效 */
#define MB_REG_TARGET_ANGULAR     0x0001  /* int16, 目标角速度 ×100 (rad/s), 写入立即生效 */
#define MB_REG_CONTROL_CMD        0x0002  /* uint16, 控制命令: 1=应用当前目标, 2=急停 */

/* ---- 只读 (R) ---- */
#define MB_REG_ACTUAL_LINEAR      0x0003  /* int16, 实际线速度 ×100 (m/s) */
#define MB_REG_ACTUAL_ANGULAR     0x0004  /* int16, 实际角速度 ×100 (rad/s) */
#define MB_REG_LEFT_STATUSWORD    0x0005  /* uint16, 左电机状态字 (CiA402) */
#define MB_REG_RIGHT_STATUSWORD   0x0006  /* uint16, 右电机状态字 (CiA402) */

#if DAYAN_DRIVER_ENABLED
/* 抱闸测试通道 (仅大研构建): 写 0=合闸, 1=松闸, 2=恢复自动管理.
 * 写入直接下发 CAN 抱闸帧 (绕过控制环自动管理), 用于硬件验证; 读回显最近写入值. */
#define MB_REG_BRAKE_CMD          0x0007
#define MB_REG_COUNT              8
#else
#define MB_REG_COUNT              7       /* Kinco 构建不暴露抱闸寄存器 */
#endif

/* 控制命令值 */
#define MB_CTRL_APPLY   1
#define MB_CTRL_STOP    2

/* 抱闸测试寄存器值 (MB_REG_BRAKE_CMD) */
#define MB_BRAKE_LOCK     0
#define MB_BRAKE_RELEASE  1
#define MB_BRAKE_AUTO     2

/*
 * 处理一帧 Modbus RTU 请求: 校验 CRC -> 解析功能码 -> 读写寄存器 -> 发送应答.
 * 不处理 OTA 自定义功能码 (0x41~0x44), 由调用方先行拦截.
 * 返回: 0=已处理并发应答, -1=非本机地址/CRC错/不支持 (调用方忽略)
 */
int App_ModbusRTU_HandleFrame(const uint8_t *buf, uint16_t len);

#endif /* __APP_MODBUS_RTU_H__ */
