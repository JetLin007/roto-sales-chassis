#ifndef __APP_DAYAN_CAN_H__
#define __APP_DAYAN_CAN_H__

#include <stdint.h>

/* 驱动使能开关:
 *   0 = 本文件编译为空, 不产生符号, 不与 app_canopen 冲突 (当前 Kinco 正常运行)
 *   1 = 启用大研驱动, 此时需在 CMakeLists 把 app_canopen.c 加入黑名单
 * CAN ID 规则已从《CAN总线通讯应用说明V1.0》确认, 无需抓包即可切换. */
#ifndef DAYAN_DRIVER_ENABLED
#define DAYAN_DRIVER_ENABLED 0
#endif

/* 诊断开关: 1=打印前 12 帧 TX / 前 8 帧 RX 原始字节 + 周期性 TEC/REC
 *           (排查电机不应答时开启), 联调通过后置 0 关掉 */
#ifndef DAYAN_DEBUG
#define DAYAN_DEBUG 1
#endif

/* ====================================================================
 * 大研 (Dayan) IDS850PRO CAN 通讯驱动
 *   协议依据: 《CAN总线通讯应用说明 V1.0》(以此份为准)
 *
 * 自定义 8 字节帧 (非 CANopen, 非 Modbus), 无 CRC:
 *   仲裁 ID:  请求 = 从机ID;  应答/心跳 = 从机ID (同ID, 实测);  广播 = 0x00
 *   数据域 8 字节:
 *     Byte0: 从机组号
 *     Byte1: 功能码
 *     Byte2: 寄存器1地址
 *     Byte3: 数据1 高 8 位
 *     Byte4: 数据1 低 8 位
 *     Byte5: 寄存器2地址   (0xFF = 空操作)
 *     Byte6: 数据2 高 8 位
 *     Byte7: 数据2 低 8 位
 *
 * 功能码:
 *   点对点写 (即时生效): 主机 0x1A -> 从机 0x1B(正确) / 0x1C(错误)
 *   点对点读:           主机 0x2A -> 从机 0x2B(数据回填) / 0x2C(错误)
 *   自动报告 (心跳):     从机 0x88 (位置/电流/速度); 0xFF (报警)
 *
 * 速度换算: 寄存器 0x10 写值为 1:1 rpm, 反馈 0xE4 为 rpm*8192/3000 (读侧需除比例, 实测修正, 见下方)
 * ==================================================================== */

/* ======================== 波特率配置 ======================== */
#define DAYAN_BAUDRATE_1M     1
#define DAYAN_BAUDRATE_500K   2
#define DAYAN_BAUDRATE_250K   3
#ifndef DAYAN_BAUDRATE
#define DAYAN_BAUDRATE        DAYAN_BAUDRATE_500K
#endif

/* ======================== 节点 ID ======================== */
#ifndef DAYAN_NODE_LEFT
#define DAYAN_NODE_LEFT       1
#endif
#ifndef DAYAN_NODE_RIGHT
#define DAYAN_NODE_RIGHT      2
#endif
/* 单节点测试: 0=双电机, 1=只左, 2=只右 (与 canopen 语义一致) */
#ifndef DAYAN_SINGLE_NODE_TEST
#define DAYAN_SINGLE_NODE_TEST  0
#endif

/* chassis 调用方使用的宏名 (与 app_canopen.h 一致, 切换 include 时零改动).
 * #ifndef 守卫: 同一编译单元若同时 include app_canopen.h 不产生重定义警告. */
#ifndef CANOPEN_NODE_LEFT
#define CANOPEN_NODE_LEFT      DAYAN_NODE_LEFT
#endif
#ifndef CANOPEN_NODE_RIGHT
#define CANOPEN_NODE_RIGHT     DAYAN_NODE_RIGHT
#endif

/* ======================== CAN 仲裁 ID ========================
 *   请求   = 从机 ID
 *   应答   = 从机 ID           (实测: 同 ID 应答, 非 +0x100; CAN 工具抓包确认)
 *   心跳   = 从机 ID           (自动报告帧, 功能码 0x88/0xFF, 同 ID)
 *   广播   = 0x00 */
#define DAYAN_CAN_ID_REQ(id)       ((uint32_t)(id))
#define DAYAN_CAN_ID_RESP(id)      ((uint32_t)(id))
#define DAYAN_CAN_ID_HEARTBEAT(id) ((uint32_t)(id))
#define DAYAN_CAN_GROUP            0   /* 从机组号 (数据域 Byte0) */

/* ======================== 速度单位换算 (实测修正 2026-12, 优先于文档) ========================
 * 文档(表5-12/5.5节)描述含糊, 实测 IDS850PRO 固件两个寄存器单位不一致:
 *   写 0x10 (目标速度) 单位 = rpm 1:1               (写多少 rpm 就转多少)
 *   读 0xE4 (输出转速) 单位 = rpm * 8192 / 3000     (返回值需 *3000/8192 还原为 rpm)
 * 实测铁证 (旁路PID, 目标 cmd=286 rpm):
 *   写 0x10 = 286 (1:1)        -> 0xE4 读回  781 = 286 * 8192/3000   (2.7307 倍)
 *   写 0x10 = 780 (=286*2.73)  -> 0xE4 读回 2130 = 780 * 8192/3000   (2.7307 倍)
 *   两次 0xE4/写入值 都 = 8192/3000, 证明缩放只在读侧 (0xE4), 写侧 (0x10) 为 1:1.
 *   8192 疑为编码器分辨率, 3000 为额定转速 rpm, 属伺服常见 "反馈数字量=rpm*分辨率/额定转速".
 * 读写解耦为两个独立开关, 便于遇到不同固件时单独回退验证. */
#ifndef DAYAN_VEL_REG_ADDR
#define DAYAN_VEL_REG_ADDR    0x10     /* 目标速度寄存器 (表5-12) */
#endif
#ifndef DAYAN_VEL_WRITE_RATIO
#define DAYAN_VEL_WRITE_RATIO   0   /* 写0x10: 0=1:1 rpm (实测正确); 1=rpm*8192/3000 (会偏快2.73倍) */
#endif
#ifndef DAYAN_VEL_READ_RATIO
#define DAYAN_VEL_READ_RATIO    1   /* 读0xE4: 1=reg*3000/8192 还原 rpm (实测正确); 0=原值(偏大2.73倍) */
#endif

static inline int16_t dayan_rpm_to_reg(int32_t rpm)
{
#if DAYAN_VEL_WRITE_RATIO
    int32_t v = (int32_t)((int64_t)rpm * 8192 / 3000);
#else
    int32_t v = rpm;
#endif
    if (v >  32767) v =  32767;
    if (v < -32768) v = -32768;
    return (int16_t)v;
}
static inline int32_t dayan_reg_to_rpm(int16_t reg)
{
#if DAYAN_VEL_READ_RATIO
    return (int32_t)((int64_t)reg * 3000 / 8192);
#else
    return (int32_t)reg;   /* 1:1 (实测 0xE4 直接返回实际 rpm) */
#endif
}

/* ======================== 控制模式 (寄存器 0x02) ======================== */
#define DAYAN_MODE_VELOCITY_PC   0x00C4   /* 速度模式-PC数字输入 */
#define DAYAN_MODE_POSITION_PC   0x00D0   /* 位置模式-PC数字输入 */
#define DAYAN_MODE_TORQUE_PC     0x00C1   /* 力矩模式-PC数字输入 */

/* ======================== 控制来源切换 (寄存器 0x36) ======================== */
#define REG_CTRL_SOURCE          0x36
#define DY_CTRL_PC               0x0002   /* PC 控制 (内部指令启停) */
#define DY_CTRL_PLC              0x0022   /* PLC 控制 (端口使能) */

/* ======================== 通讯中断自动停机 (寄存器 0x1C) ========================
 * 应用说明 L443-450: 写 0x0007 开启 (仅 0x07 生效), 其他值关闭.
 * 开启后 CAN 通讯中断时驱动器自动停机 (安全保护). */
#define REG_COMM_LOSS_STOP       0x1C
#define DY_COMM_LOSS_STOP_ON     0x0007   /* 开启: CAN 断连自动停机 */
#define DY_COMM_LOSS_STOP_OFF    0x0000   /* 关闭 */

/* ======================== 抱闸控制 (厂家确认: 由使能/失能自动管理) ========================
 * 大研 IDS850PRO 无独立抱闸寄存器 (协议 V1.0 写参数列表无 0x26/0x5E/0x5F).
 * 抱闸动作由电机使能/失能指令 (寄存器 0x00) 内部自动完成:
 *   写 0x00 = 0x0001 (使能启动) -> 驱动器内部自动松闸 + 起动
 *   写 0x00 = 0x0000 (失能停机) -> 驱动器内部自动停止 + 抱闸
 * 因此 "松闸" = 使能, "合闸/抱闸" = 失能. 固件不再下发任何抱闸专用 CAN 帧. */
#define DY_BRAKE_RELEASE        0x0001 /* 松闸 = 使能 (写 0x00=1) */
#define DY_BRAKE_LOCK           0x0000 /* 抱闸 = 失能 (写 0x00=0) */

/* 抱闸时序 (ms). 松闸必须等机械释放后才能运动, 否则带载起动过流/磨损.
 * 虽然使能后驱动器内部管理抱闸, 软件侧仍保留释放延时作为机械保护. */
#ifndef DAYAN_BRAKE_RELEASE_DELAY_MS
#define DAYAN_BRAKE_RELEASE_DELAY_MS   200
#endif
/* 失能前先把速度降到 0 再失能, 减少带速抱闸磨损. */
#ifndef DAYAN_BRAKE_ENGAGE_DELAY_MS
#define DAYAN_BRAKE_ENGAGE_DELAY_MS    100
#endif

/* ======================== 功能码 ======================== */
#define FC_WRITE             0x1A   /* 点对点写, 不保存 */
#define FC_WRITE_ACK         0x1B   /* 写应答 (普通单寄存器) */
#define FC_WRITE_ACK2        0x1C   /* 写应答 (部分寄存器写回 0x1C 而非 0x1B, 实测总线抓包确认, 非错误) */
#define FC_WRITE_ERR         0x1C   /* (兼容旧名, 同 FC_WRITE_ACK2; 真正报警是 FC_ALARM=0xFF) */
#define FC_READ              0x2A   /* 点对点读 */
#define FC_READ_ACK          0x2B
#define FC_READ_ERR          0x2C
#define FC_BROADCAST_V       0x8A
#define FC_BROADCAST_V_ACK   0x8B
#define FC_BROADCAST_IO      0x9A
#define FC_AUTO_REPORT       0x88   /* 自动报告 (心跳): 位置/电流/速度 */
#define FC_ALARM             0xFF   /* 报警信号 */
#define FC_EMPTY_REG         0xFF   /* 寄存器2 空操作占位 */

/* ======================== 寄存器地址 ======================== */
#define REG_START_STOP       0x00   /* 写: 1=启动, 0=停止 */
#define REG_CONTROL_MODE     0x02   /* 控制模式 (见 DAYAN_MODE_*) */
#define REG_TARGET_CURRENT   0x08   /* 目标电流 (mA) */
#define REG_VEL_PROFILE      0x0A   /* 速度模式加减速时间 (高8=加速, 低8=减速, 单位100ms) */
/* 加减速默认值 (应用说明 5.5 实例 0x0103 = 加速100ms / 减速300ms, 以 0→3000RPM 为基准) */
#ifndef DAYAN_ACCEL_100MS
#define DAYAN_ACCEL_100MS    1      /* 加速时间 N*100ms */
#endif
#ifndef DAYAN_DECEL_100MS
#define DAYAN_DECEL_100MS    3      /* 减速时间 N*100ms */
#endif
#define REG_CAN_GROUP        0x0B   /* CAN 组号 */
#define REG_CAN_REPORT_TIME  0x0C   /* CAN 自动报告时间 (ms, >10 生效) */
#define REG_CAN_NODE_ID      0x0D   /* 从机 CAN-ID */
#define REG_CAN_REPORT_ITEM  0x2E   /* CAN 自动报告内容选择 */
#define REG_POS_CMD_HI       0x50   /* 位置指令 (高 16 位) */
#define REG_POS_CMD_LO       0x05   /* 位置指令 (低 16 位) */
#define REG_CLEAR_FAULT      0x4A   /* 清除故障 (写 0x0000) */
#define REG_CLEAR_POSITION   0x4B   /* 清零指令: 清除位置数据为 0 */
#define REG_CLEAR_MULTITURN  0x4C   /* 多圈清零: 清除多圈数据为 0 */
#define REG_EMERGENCY_STOP   0x4D   /* 急停 */
#define REG_POS_DONE         0x55   /* 定位完成信号 */
/* 自动报告内容选择 (REG_CAN_REPORT_ITEM) */
#define REPORT_ITEM_ALL      0      /* 位置反馈(两条)+电流+速度 */
#define REPORT_ITEM_POS      1      /* 仅位置反馈 (一条) */
#define REPORT_ITEM_CURR_SPD 2      /* 仅电流+速度 (一条)  ← 底盘控制首选 */
/* 读寄存器 */
#define REG_BUS_VOLTAGE      0xE1   /* 母线电压 */
#define REG_OUTPUT_CURRENT   0xE2   /* 输出电流 (返回值/100 = A) */
#define REG_FAULT_STATUS     0xE3   /* 故障状态, 低 8 位 = Status_word */
#define REG_OUTPUT_SPEED     0xE4   /* 输出转速 */
#define REG_POS_FB_HI        0xE8   /* 位置反馈 (高 16 位) */
#define REG_POS_FB_LO        0xE9   /* 位置反馈 (低 16 位) */

/* Status_word 位定义 (REG_FAULT_STATUS 低 8 位, 高有效) */
#define DY_STAT_RUN          0x01   /* bit0: 1=启动 */
#define DY_STAT_OV_I         0x02   /* 过流 */
#define DY_STAT_OV_U         0x04   /* 过压 */
#define DY_STAT_ERR_ENC      0x08   /* 编码器故障 */
#define DY_STAT_POS_ERR      0x10   /* bit4: 1=位置偏差过大 (原文 Status_ov_t) */
#define DY_STAT_OV_Q         0x20   /* 欠压 */
#define DY_STAT_OV_LOAD      0x40   /* 过载 */
#define DY_STAT_EXT_CTRL     0x80   /* 1=外部PLC控制, 0=PC控制 */

/* ======================== 对外 API (与 app_canopen.h 签名完全一致) ======================== */
void App_CANopen_Init(void);       /* FDCAN 硬件初始化 (500K) */
int  App_CANopen_Start(void);      /* 配置速度模式 + 使能电机 */
void App_CANopen_Stop(void);       /* 停止所有电机 */

int  App_Servo_SetVelocity(uint8_t node_id, int32_t rpm);
int  App_Servo_GetActualVelocity(uint8_t node_id, int32_t *rpm);
int  App_Servo_GetStatusword(uint8_t node_id, uint16_t *status);
int  App_Servo_Enable(uint8_t node_id);
int  App_Servo_Disable(uint8_t node_id);
int  App_Servo_SetMode(uint8_t node_id, int8_t mode);

/* ======================== 大研运行时接口 (仅大研构建, app_chassis 在 #if 下调用) ======================== */
void App_Dayan_BrakeLock(void);  /* 急停: 失能电机 -> 内部自动抱闸 (安全停机). 发速度 cmd 会自动使能恢复. */
int  App_Dayan_BrakeNotReady(int32_t left_cmd, int32_t right_cmd);
                                 /* 控制环调用: 1=松闸/使能中未就绪, 须把左右 cmd 强制 0; 0=就绪可运动.
                                  * 检测到非零 cmd 且电机失能(抱闸)时自动使能(松闸)并计时 DAYAN_BRAKE_RELEASE_DELAY_MS. */

/* 抱闸手动测试通道 (Modbus 0x0007 调用, 用于硬件验证抱闸是否动作):
 *   BrakeTest(release): release!=0 -> 使能(松闸), ==0 -> 失能(抱闸). 进入手动模式, 控制环不再自动管理使能.
 *   BrakeAuto(): 退出手动模式, 重新使能恢复控制环自动管理. */
void App_Dayan_BrakeTest(uint8_t release);
void App_Dayan_BrakeAuto(void);
int  App_Dayan_BrakeIsManual(void);   /* 1=手动模式 */

#endif /* __APP_DAYAN_CAN_H__ */
