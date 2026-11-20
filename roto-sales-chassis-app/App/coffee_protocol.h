#ifndef __COFFEE_PROTOCOL_H__
#define __COFFEE_PROTOCOL_H__

#include <stdint.h>
#include <stddef.h>

/* ============================================================================
 * 咖啡机饮品制作通信协议 (USB 转 RS232) —— 数据帧编解码层
 * 参考《咖啡机饮品制作通信协议 V1.1 (CN)》第 5 章
 *
 *   帧结构: 帧头(1) + 总长度(2) + 消息类型(1) + Payload(N) + CRC16(2)
 *     - 帧头     : 0xF1
 *     - 总长度   : 后续数据长度 = 消息类型 + Payload + CRC  (不含帧头与自身)
 *     - 消息类型 : 0x01 普通消息 / 0x02 心跳
 *     - Payload  : JSON 字符串 (UTF-8, 无结尾 '\0')
 *     - CRC      : CRC-16/MODBUS, 多项式 0x8005(反射 0xA001), 初值 0xFFFF
 * ==========================================================================*/

/* ======================= 可配置项 (对接真机时只改这里) ======================= */
/* CRC 字节序: 1 = 低字节在前 (Modbus 惯例)   0 = 高字节在前 */
#define COFFEE_CRC_LOW_BYTE_FIRST   1
/* CRC 覆盖范围: 0 = 只算 消息类型 + Payload   1 = 算 帧头 + 总长度 + 消息类型 + Payload */
#define COFFEE_CRC_INCLUDE_HEADER   0
/* 总长度字段字节序: 1 = 大端(高字节在前)   0 = 小端 */
#define COFFEE_LEN_BIG_ENDIAN       1

/* ======================= 协议常量 ======================= */
#define COFFEE_FRAME_HEAD           0xF1
#define COFFEE_MSG_TYPE_NORMAL      0x01
#define COFFEE_MSG_TYPE_HEARTBEAT   0x02

#define COFFEE_MAX_PAYLOAD          1024
#define COFFEE_MAX_FRAME            (1 + 2 + 1 + COFFEE_MAX_PAYLOAD + 2)

/* 机器状态 - Status 对照表 */
enum {
    COFFEE_ST_STANDBY       = 0,   /* 正常待机 */
    COFFEE_ST_DOOR_OPEN     = 1,   /* 开门状态 */
    COFFEE_ST_TESTING       = 2,   /* 测试中 */
    COFFEE_ST_RINSING       = 3,   /* 冲洗中 */
    COFFEE_ST_SANITIZING    = 4,   /* 消毒中 */
    COFFEE_ST_DISPENSING    = 5,   /* 分杯中 */
    COFFEE_ST_BREWING       = 6,   /* 咖啡酿造中 */
    COFFEE_ST_DOSING        = 7,   /* 料盒出粉中 */
    COFFEE_ST_DONE_WAIT     = 8,   /* 咖啡完成等待取杯 */
    COFFEE_ST_WARNING       = 9,   /* 机器警告状态 */
    COFFEE_ST_FAULT         = 10,  /* 机器故障状态 */
    COFFEE_ST_RFID_DOOR     = 11,  /* 有 RFID 开门请求 */
    COFFEE_ST_HEATING       = 12,  /* 锅炉加热中 */
    COFFEE_ST_POWERON_INIT  = 13,  /* 开机未初始化 */
    COFFEE_ST_NOT_HOME      = 14   /* 未处于售卖首页 */
};

/* 饮品制作结果 - result */
enum {
    COFFEE_RESULT_FAIL      = 0,   /* 制作失败 */
    COFFEE_RESULT_OK        = 1,   /* 制作成功 */
    COFFEE_RESULT_PAUSE     = 2,   /* 制作暂停 */
    COFFEE_RESULT_RESUME    = 3    /* 制作恢复 */
};

/* ======================= CRC-16/MODBUS ======================= */
uint16_t Coffee_Crc16(const uint8_t *data, uint16_t len);

/* ======================= 组帧 ======================= */
/* 把 JSON 字符串打包成完整数据帧写入 out。
 * 返回: 帧总长度 (>=7), 失败返回 -1 */
int Coffee_PackFrame(uint8_t msg_type, const char *payload,
                     uint8_t *out, uint16_t out_size);

/* ======================= 流式解析器 (处理粘包/拆包) ======================= */
typedef struct {
    /* 内部状态 */
    uint8_t  frame[COFFEE_MAX_FRAME];
    uint16_t frame_len;      /* 已收集字节数 */
    uint16_t body_len;       /* 本帧 body 长度 (消息类型+Payload+CRC) */
    uint8_t  stage;          /* 0=等帧头 1=等长度高 2=等长度低 3=收 body */
    /* 解析结果 (解析成功时有效) */
    uint8_t  msg_type;
    char     payload[COFFEE_MAX_PAYLOAD + 1];
    uint16_t payload_len;
} CoffeeRxParser;

void Coffee_RxReset(CoffeeRxParser *p);

/* 逐字节投喂; 返回 1 表示解析出一帧完整且 CRC 正确的数据,
 * 此时 p->msg_type / p->payload / p->payload_len 有效 */
int Coffee_RxFeed(CoffeeRxParser *p, uint8_t byte);

/* ======================= 指令 JSON 构造 (应答方: 咖啡机) ======================= */
/* 各函数把构造好的 JSON 字符串写入 buf, 返回长度, 失败返回 -1 */
int Coffee_BuildHeartBeat(char *buf, size_t size);

int Coffee_BuildMachineStatusReply(char *buf, size_t size,
                                   const char *machine_num, int status,
                                   const char *fault /* 可为 NULL */);

int Coffee_BuildAcceptOrder(char *buf, size_t size,
                            const char *order_id, int accept,
                            int status, const char *fault /* 可为 NULL */);

int Coffee_BuildMakeResult(char *buf, size_t size,
                           const char *order_id, int result,
                           int status, const char *fault /* 可为 NULL */);

int Coffee_BuildCanisterListReply(char *buf, size_t size);
int Coffee_BuildProductListReply(char *buf, size_t size);
int Coffee_BuildOrderResult(char *buf, size_t size,
                            const char *order_id, int result);

/* ======================= 指令 JSON 构造 (发起方: 点单系统) ======================= */
int Coffee_BuildMachineStatusQuery(char *buf, size_t size);
int Coffee_BuildCanisterListQuery(char *buf, size_t size);
int Coffee_BuildProductListQuery(char *buf, size_t size);
int Coffee_BuildQueryOrder(char *buf, size_t size, const char *order_id);
int Coffee_BuildMake(char *buf, size_t size,
                     const char *order_id, const char *timestamp,
                     const char *product_id, const char *recipe_name);

/* ======================= 指令 JSON 解析 ======================= */
/* 取 payload 中的 "cmd" 字段, 写入 cmd_out。返回 1 成功, 0 失败 */
int Coffee_GetCmd(const char *payload, char *cmd_out, size_t cmd_size);

/* 取 payload 中 data.orderId, 写入 out。返回 1 成功 */
int Coffee_GetOrderId(const char *payload, char *out, size_t out_size);

/* 取 payload 中 data.product.productId, 写入 out。返回 1 成功 */
int Coffee_GetProductId(const char *payload, char *out, size_t out_size);

/* 取 payload 中 data.machineNum, 写入 out。返回 1 成功 */
int Coffee_GetMachineNum(const char *payload, char *out, size_t out_size);

/* 取 payload 中 data.status, 成功返回 1 并写 *status */
int Coffee_GetStatus(const char *payload, int *status);

/* 取 payload 中 data.result, 成功返回 1 并写 *result */
int Coffee_GetResult(const char *payload, int *result);

/* 生成符合技诺规则的订单号: yyyyMMddHHmmss + 机器号(5) + 5位随机数,
 * 结果写入 out (至少 26 字节)。返回 1 成功 */
int Coffee_GenOrderId(const char *machine_num, char *out, size_t out_size);

#endif /* __COFFEE_PROTOCOL_H__ */
