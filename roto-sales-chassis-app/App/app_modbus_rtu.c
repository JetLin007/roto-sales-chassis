/**
 * @file    app_modbus_rtu.c
 * @brief   Modbus RTU 从站: 寄存器读写 + CRC16 校验 + 应答发送
 *          仅处理标准功能码 0x03/0x06/0x10; OTA 自定义功能码由调用方拦截.
 * @note    USART3 / RS485, 从机地址 0x01, 115200 8N1, 波特率在 usart.c 配置.
 */
#include "app_modbus_rtu.h"
#include "app_modbus.h"
#include "app_chassis.h"
#include "app_canopen.h"
#if DAYAN_DRIVER_ENABLED
#include "app_dayan_can.h"     /* 抱闸手动测试通道 (仅大研构建) */
#endif
#include "main.h"
#include <string.h>

extern UART_HandleTypeDef huart3;

#if DAYAN_DRIVER_ENABLED
/* 0x0007 抱闸测试寄存器最近写入值 (供读回显, 确认指令被接收). */
static volatile uint16_t g_mb_brake_last = MB_BRAKE_AUTO;
#endif

/* ======================== CRC16 (Modbus) ======================== */
static uint16_t crc16_modbus(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
            else              crc >>= 1;
        }
    }
    return crc;
}

/* float 放大 100 倍转 int16 (四舍五入), 不依赖 newlib-nano 缺失的 lroundf */
static int16_t mb_scale100(float v)
{
    float s = v * 100.0f;
    return (int16_t)(s >= 0.0f ? s + 0.5f : s - 0.5f);
}

/* ======================== 寄存器访问 ======================== */
/* 读取单个寄存器 (返回 uint16 视角; 有符号寄存器由调用方解释) */
static uint16_t mb_reg_read(uint16_t addr)
{
    float tl = 0, ta = 0, al = 0, aa = 0;
    App_Chassis_GetStatus(&tl, &ta, &al, &aa);

    switch (addr) {
        case MB_REG_TARGET_LINEAR:
            return (uint16_t)mb_scale100(tl);
        case MB_REG_TARGET_ANGULAR:
            return (uint16_t)mb_scale100(ta);
        case MB_REG_CONTROL_CMD:
            return 0;   /* 写触发型, 读恒为 0 */
        case MB_REG_ACTUAL_LINEAR:
            return (uint16_t)mb_scale100(al);
        case MB_REG_ACTUAL_ANGULAR:
            return (uint16_t)mb_scale100(aa);
        case MB_REG_LEFT_STATUSWORD: {
            uint16_t sw = 0;
            App_Servo_GetStatusword(CANOPEN_NODE_LEFT, &sw);
            return sw;
        }
        case MB_REG_RIGHT_STATUSWORD: {
            uint16_t sw = 0;
            App_Servo_GetStatusword(CANOPEN_NODE_RIGHT, &sw);
            return sw;
        }
#if DAYAN_DRIVER_ENABLED
        case MB_REG_BRAKE_CMD:
            return g_mb_brake_last;   /* 回显最近写入的抱闸测试指令 */
#endif
        default:
            return 0;
    }
}

/* 写单个寄存器: 0=成功, -1=非法地址 */
static int mb_reg_write(uint16_t addr, uint16_t value)
{
    switch (addr) {
        case MB_REG_TARGET_LINEAR: {
            float v = (float)(int16_t)value / 100.0f;
            float tl, ta, al, aa;
            App_Chassis_GetStatus(&tl, &ta, &al, &aa);
            App_Chassis_SetTarget(v, ta);   /* 保持当前角速度 */
            return 0;
        }
        case MB_REG_TARGET_ANGULAR: {
            float w = (float)(int16_t)value / 100.0f;
            float tl, ta, al, aa;
            App_Chassis_GetStatus(&tl, &ta, &al, &aa);
            App_Chassis_SetTarget(tl, w);   /* 保持当前线速度 */
            return 0;
        }
        case MB_REG_CONTROL_CMD: {
            if (value == MB_CTRL_STOP) {
                App_Chassis_EmergencyStop();
            }
            /* MB_CTRL_APPLY: 目标寄存器已在写入时即时生效, 此处无需额外动作 */
            return 0;
        }
#if DAYAN_DRIVER_ENABLED
        case MB_REG_BRAKE_CMD: {
            /* 抱闸手动测试通道: 0=合闸, 1=松闸, 2=恢复自动管理. 直接下发 CAN 帧. */
            if (value == MB_BRAKE_AUTO) {
                App_Dayan_BrakeAuto();
            } else {
                App_Dayan_BrakeTest(value != 0);
            }
            g_mb_brake_last = value;
            return 0;
        }
#endif
        default:
            return -1;
    }
}

/* 检查寄存器区间 [start, start+qty) 是否全部合法 */
static int mb_range_valid(uint16_t start, uint16_t qty)
{
    if (qty == 0 || qty > MB_REG_COUNT) return 0;
    if (start >= MB_REG_COUNT) return 0;
    if ((uint32_t)start + (uint32_t)qty > MB_REG_COUNT) return 0;
    return 1;
}

/* ======================== 应答发送 ======================== */
static void mb_send(uint8_t *frame, uint16_t len)
{
    uint16_t crc = crc16_modbus(frame, len);
    frame[len]     = (uint8_t)(crc & 0xFF);
    frame[len + 1] = (uint8_t)((crc >> 8) & 0xFF);
    /* RS485 自动方向电路 (TP8485), 阻塞发送即可; 超时 100ms */
    HAL_UART_Transmit(&huart3, frame, len + 2, 100);
}

static void mb_send_exception(uint8_t slave, uint8_t func, uint8_t code)
{
    uint8_t f[5];
    f[0] = slave;
    f[1] = (uint8_t)(func | 0x80);
    f[2] = code;
    mb_send(f, 3);
}

/* ======================== 入口: 处理一帧 ======================== */
int App_ModbusRTU_HandleFrame(const uint8_t *buf, uint16_t len)
{
    /* 最小帧: addr + func + crc(2) = 4 */
    if (buf == NULL || len < 4) return -1;

    /* 只响应本机地址 (0x00 广播暂不支持) */
    if (buf[0] != MODBUS_SLAVE_ADDR) return -1;

    /* CRC 校验 */
    uint16_t crc_recv = (uint16_t)(buf[len - 2] | (buf[len - 1] << 8));
    if (crc16_modbus(buf, len - 2) != crc_recv) return -1;

    uint8_t slave = buf[0];
    uint8_t func  = buf[1];
    uint8_t f[256];   /* 应答缓冲 (足够覆盖最大响应) */
    uint16_t f_len;

    switch (func) {
    /* ---- 0x03: 读保持寄存器 ---- */
    case 0x03: {
        if (len != 8) { mb_send_exception(slave, func, 0x03); return 0; }
        uint16_t start = (uint16_t)((buf[2] << 8) | buf[3]);
        uint16_t qty   = (uint16_t)((buf[4] << 8) | buf[5]);
        if (!mb_range_valid(start, qty)) {
            mb_send_exception(slave, func, 0x02); return 0;
        }
        f[0] = slave;
        f[1] = 0x03;
        f[2] = (uint8_t)(qty * 2);
        f_len = 3;
        for (uint16_t i = 0; i < qty; i++) {
            uint16_t v = mb_reg_read(start + i);
            f[f_len++] = (uint8_t)(v >> 8);
            f[f_len++] = (uint8_t)(v & 0xFF);
        }
        mb_send(f, f_len);
        return 0;
    }

    /* ---- 0x06: 写单个寄存器 ---- */
    case 0x06: {
        if (len != 8) { mb_send_exception(slave, func, 0x03); return 0; }
        uint16_t addr  = (uint16_t)((buf[2] << 8) | buf[3]);
        uint16_t value = (uint16_t)((buf[4] << 8) | buf[5]);
        if (addr >= MB_REG_COUNT) {
            mb_send_exception(slave, func, 0x02); return 0;
        }
        if (mb_reg_write(addr, value) != 0) {
            mb_send_exception(slave, func, 0x02); return 0;
        }
        /* 正常应答: 回显请求帧 (去掉 CRC) */
        memcpy(f, buf, 6);
        mb_send(f, 6);
        return 0;
    }

    /* ---- 0x10: 写多个寄存器 ---- */
    case 0x10: {
        if (len < 9) { mb_send_exception(slave, func, 0x03); return 0; }
        uint16_t start = (uint16_t)((buf[2] << 8) | buf[3]);
        uint16_t qty   = (uint16_t)((buf[4] << 8) | buf[5]);
        uint8_t  bc    = buf[6];
        if (bc != qty * 2 || len != (uint16_t)(9 + bc)) {
            mb_send_exception(slave, func, 0x03); return 0;
        }
        if (!mb_range_valid(start, qty)) {
            mb_send_exception(slave, func, 0x02); return 0;
        }
        for (uint16_t i = 0; i < qty; i++) {
            uint16_t v = (uint16_t)((buf[7 + i * 2] << 8) | buf[8 + i * 2]);
            if (mb_reg_write(start + i, v) != 0) {
                mb_send_exception(slave, func, 0x02); return 0;
            }
        }
        /* 正常应答: addr+func+start+qty */
        f[0] = slave;
        f[1] = 0x10;
        f[2] = buf[2];
        f[3] = buf[3];
        f[4] = buf[4];
        f[5] = buf[5];
        mb_send(f, 6);
        return 0;
    }

    default:
        mb_send_exception(slave, func, 0x01);   /* 非法功能码 */
        return 0;
    }
}
