#include "coffee_protocol.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "cJSON.h"
#include "stm32g4xx_hal.h"

/* ======================= CRC-16/MODBUS ======================= */
uint16_t Coffee_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    uint16_t i;
    uint8_t  b;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (b = 0; b < 8; b++) {
            if (crc & 0x0001) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

/* ======================= 组帧 ======================= */
int Coffee_PackFrame(uint8_t msg_type, const char *payload,
                     uint8_t *out, uint16_t out_size)
{
    uint16_t payload_len;
    uint16_t body_len;
    uint16_t frame_len;
    uint16_t crc;
    uint16_t crc_start;
    uint16_t crc_len;

    if (out == NULL || payload == NULL) {
        return -1;
    }
    payload_len = (uint16_t)strlen(payload);
    if (payload_len > COFFEE_MAX_PAYLOAD) {
        return -1;
    }
    body_len  = (uint16_t)(1 + payload_len + 2);        /* type + payload + crc */
    frame_len = (uint16_t)(1 + 2 + body_len);           /* head + len + body    */
    if (frame_len > out_size) {
        return -1;
    }

    out[0] = COFFEE_FRAME_HEAD;
#if COFFEE_LEN_BIG_ENDIAN
    out[1] = (uint8_t)(body_len >> 8);
    out[2] = (uint8_t)(body_len & 0xFF);
#else
    out[1] = (uint8_t)(body_len & 0xFF);
    out[2] = (uint8_t)(body_len >> 8);
#endif
    out[3] = msg_type;
    memcpy(&out[4], payload, payload_len);

#if COFFEE_CRC_INCLUDE_HEADER
    crc_start = 0;
    crc_len   = (uint16_t)(frame_len - 2);
#else
    crc_start = 3;
    crc_len   = (uint16_t)(frame_len - 2 - 3);
#endif
    crc = Coffee_Crc16(&out[crc_start], crc_len);

#if COFFEE_CRC_LOW_BYTE_FIRST
    out[frame_len - 2] = (uint8_t)(crc & 0xFF);
    out[frame_len - 1] = (uint8_t)(crc >> 8);
#else
    out[frame_len - 2] = (uint8_t)(crc >> 8);
    out[frame_len - 1] = (uint8_t)(crc & 0xFF);
#endif
    return (int)frame_len;
}

/* ======================= 流式解析器 ======================= */
void Coffee_RxReset(CoffeeRxParser *p)
{
    if (p == NULL) {
        return;
    }
    p->frame_len   = 0;
    p->body_len    = 0;
    p->stage       = 0;
    p->payload_len = 0;
    p->payload[0]  = '\0';
}

/* 复位解析状态 (不影响已解析出的 payload 结果) */
static void coffee_reset_state(CoffeeRxParser *p)
{
    p->frame_len = 0;
    p->body_len  = 0;
    p->stage     = 0;
}

/* 校验并把 payload 取到解析结果中; 成功返回 1 */
static int coffee_extract(CoffeeRxParser *p)
{
    uint16_t frame_len = p->frame_len;
    const uint8_t *f = p->frame;
    uint16_t crc_recv;
    uint16_t crc_calc;
    uint16_t crc_start;
    uint16_t crc_len;
    uint16_t plen;

    if (frame_len < 7) {
        return 0;
    }

#if COFFEE_CRC_LOW_BYTE_FIRST
    crc_recv = (uint16_t)(f[frame_len - 2] | ((uint16_t)f[frame_len - 1] << 8));
#else
    crc_recv = (uint16_t)(((uint16_t)f[frame_len - 2] << 8) | f[frame_len - 1]);
#endif

#if COFFEE_CRC_INCLUDE_HEADER
    crc_start = 0;
    crc_len   = (uint16_t)(frame_len - 2);
#else
    crc_start = 3;
    crc_len   = (uint16_t)(frame_len - 2 - 3);
#endif
    crc_calc = Coffee_Crc16(&f[crc_start], crc_len);
    if (crc_calc != crc_recv) {
        return 0;
    }

    plen = (uint16_t)(p->body_len - 1 - 2);   /* body - type - crc */
    if (plen > COFFEE_MAX_PAYLOAD) {
        return 0;
    }
    p->msg_type = f[3];
    memcpy(p->payload, &f[4], plen);
    p->payload[plen] = '\0';
    p->payload_len   = plen;
    return 1;
}

int Coffee_RxFeed(CoffeeRxParser *p, uint8_t byte)
{
    if (p == NULL) {
        return 0;
    }

    switch (p->stage) {
    case 0: /* 等帧头 */
        if (byte == COFFEE_FRAME_HEAD) {
            p->frame[0] = byte;
            p->frame_len = 1;
            p->stage = 1;
        }
        break;

    case 1: /* 长度高字节 */
        p->frame[1] = byte;
        p->frame_len = 2;
        p->stage = 2;
        break;

    case 2: /* 长度低字节 */
        p->frame[2] = byte;
        p->frame_len = 3;
#if COFFEE_LEN_BIG_ENDIAN
        p->body_len = (uint16_t)(((uint16_t)p->frame[1] << 8) | p->frame[2]);
#else
        p->body_len = (uint16_t)(((uint16_t)p->frame[2] << 8) | p->frame[1]);
#endif
        if (p->body_len < 3 || p->body_len > (1 + COFFEE_MAX_PAYLOAD + 2)) {
            coffee_reset_state(p);
        } else {
            p->stage = 3;
        }
        break;

    case 3: /* 收 body */
        if (p->frame_len < COFFEE_MAX_FRAME) {
            p->frame[p->frame_len++] = byte;
        }
        if (p->frame_len >= (uint16_t)(3 + p->body_len)) {
            int ok = coffee_extract(p);
            coffee_reset_state(p);   /* 无论成败都复位 */
            return ok ? 1 : 0;
        }
        break;

    default:
        p->stage = 0;
        break;
    }
    return 0;
}

/* ======================= cJSON 小工具 ======================= */
static int json_to_buf(cJSON *root, char *buf, size_t size)
{
    int ret = -1;
    char *s;

    if (root == NULL) {
        return -1;
    }
    s = cJSON_PrintUnformatted(root);
    if (s != NULL) {
        size_t l = strlen(s);
        if (l < size) {
            memcpy(buf, s, l + 1);
            ret = (int)l;
        }
        cJSON_free(s);
    }
    cJSON_Delete(root);
    return ret;
}

static void add_faults(cJSON *data, const char *fault)
{
    cJSON *faults;
    cJSON *data_obj = data;

    if (data_obj == NULL) {
        return;
    }
    faults = cJSON_CreateArray();
    if (faults == NULL) {
        return;
    }
    if (fault != NULL && fault[0] != '\0') {
        cJSON_AddItemToArray(faults, cJSON_CreateString(fault));
    }
    cJSON_AddItemToObject(data_obj, "faults", faults);
}

/* ======================= 指令 JSON 构造: 咖啡机(应答) ======================= */
int Coffee_BuildHeartBeat(char *buf, size_t size)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "cmd", "heartBeat");
    return json_to_buf(root, buf, size);
}

int Coffee_BuildMachineStatusReply(char *buf, size_t size,
                                   const char *machine_num, int status,
                                   const char *fault)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *data;

    cJSON_AddStringToObject(root, "cmd", "machineStatusReply");
    data = cJSON_CreateObject();
    cJSON_AddStringToObject(data, "machineNum", machine_num ? machine_num : "");
    cJSON_AddNumberToObject(data, "status", status);
    add_faults(data, fault);
    cJSON_AddItemToObject(root, "data", data);
    return json_to_buf(root, buf, size);
}

int Coffee_BuildAcceptOrder(char *buf, size_t size,
                            const char *order_id, int accept,
                            int status, const char *fault)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *data;

    cJSON_AddStringToObject(root, "cmd", "acceptOrder");
    data = cJSON_CreateObject();
    cJSON_AddStringToObject(data, "orderId", order_id ? order_id : "");
    cJSON_AddBoolToObject(data, "accept", accept ? 1 : 0);
    cJSON_AddNumberToObject(data, "status", status);
    add_faults(data, fault);
    cJSON_AddItemToObject(root, "data", data);
    return json_to_buf(root, buf, size);
}

int Coffee_BuildMakeResult(char *buf, size_t size,
                           const char *order_id, int result,
                           int status, const char *fault)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *data;

    cJSON_AddStringToObject(root, "cmd", "makeResult");
    data = cJSON_CreateObject();
    cJSON_AddStringToObject(data, "orderId", order_id ? order_id : "");
    cJSON_AddNumberToObject(data, "result", result);
    cJSON_AddNumberToObject(data, "status", status);
    add_faults(data, fault);
    cJSON_AddItemToObject(root, "data", data);
    return json_to_buf(root, buf, size);
}

int Coffee_BuildCanisterListReply(char *buf, size_t size)
{
    static const struct { const char *id; const char *name; } demo[] = {
        { "170", "Coffee bean" },
        { "225", "Hot milk" },
        { "226", "Hot Milk Foam" },
    };
    cJSON *root = cJSON_CreateObject();
    cJSON *data = cJSON_CreateArray();
    size_t i;

    for (i = 0; i < sizeof(demo) / sizeof(demo[0]); i++) {
        cJSON *item = cJSON_CreateObject();
        cJSON_AddStringToObject(item, "canisterId", demo[i].id);
        cJSON_AddStringToObject(item, "canisterName", demo[i].name);
        cJSON_AddItemToArray(data, item);
    }
    cJSON_AddStringToObject(root, "cmd", "canisterListReply");
    cJSON_AddItemToObject(root, "data", data);
    return json_to_buf(root, buf, size);
}

int Coffee_BuildProductListReply(char *buf, size_t size)
{
    static const struct {
        const char *id; const char *name; const char *recipe;
        const char *pic; const char *visible; const char *save_out;
        const char *price; const char *canisters;   /* 料盒 id, 逗号分隔 */
    } demo[] = {
        { "103", "Espresso", "意式浓缩", "ic_Espresso.png", "true",  "false", "14.85", "170" },
        { "243", "latte",    "拿铁",     "ic_Latte.png",    "false", "true",  "0.85",  "226,170,225" },
    };
    cJSON *root = cJSON_CreateObject();
    cJSON *data = cJSON_CreateArray();
    size_t i;

    for (i = 0; i < sizeof(demo) / sizeof(demo[0]); i++) {
        cJSON *item = cJSON_CreateObject();
        cJSON *ids = cJSON_CreateArray();
        char canisters[32];
        char *tok;
        char *save = NULL;

        cJSON_AddStringToObject(item, "productId", demo[i].id);
        cJSON_AddStringToObject(item, "productName", demo[i].name);
        cJSON_AddStringToObject(item, "recipeName", demo[i].recipe);
        cJSON_AddStringToObject(item, "picPath", demo[i].pic);
        cJSON_AddStringToObject(item, "picPathBig", demo[i].pic);
        cJSON_AddStringToObject(item, "visible", demo[i].visible);
        cJSON_AddStringToObject(item, "saveOut", demo[i].save_out);
        cJSON_AddStringToObject(item, "price", demo[i].price);

        strncpy(canisters, demo[i].canisters, sizeof(canisters) - 1);
        canisters[sizeof(canisters) - 1] = '\0';
        for (tok = strtok_r(canisters, ",", &save); tok != NULL;
             tok = strtok_r(NULL, ",", &save)) {
            cJSON_AddItemToArray(ids, cJSON_CreateString(tok));
        }
        cJSON_AddItemToObject(item, "canisterIds", ids);
        cJSON_AddItemToArray(data, item);
    }
    cJSON_AddStringToObject(root, "cmd", "productListReply");
    cJSON_AddItemToObject(root, "data", data);
    return json_to_buf(root, buf, size);
}

int Coffee_BuildOrderResult(char *buf, size_t size,
                            const char *order_id, int result)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *data = cJSON_CreateObject();

    cJSON_AddStringToObject(root, "cmd", "orderResult");
    cJSON_AddStringToObject(data, "orderId", order_id ? order_id : "");
    cJSON_AddNumberToObject(data, "result", result);
    cJSON_AddItemToObject(root, "data", data);
    return json_to_buf(root, buf, size);
}

/* ======================= 指令 JSON 构造: 点单系统(发起) ======================= */
int Coffee_BuildMachineStatusQuery(char *buf, size_t size)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "cmd", "machineStatus");
    return json_to_buf(root, buf, size);
}

int Coffee_BuildCanisterListQuery(char *buf, size_t size)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "cmd", "canisterList");
    return json_to_buf(root, buf, size);
}

int Coffee_BuildProductListQuery(char *buf, size_t size)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "cmd", "productList");
    return json_to_buf(root, buf, size);
}

int Coffee_BuildQueryOrder(char *buf, size_t size, const char *order_id)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *data = cJSON_CreateObject();

    cJSON_AddStringToObject(root, "cmd", "queryOrder");
    cJSON_AddStringToObject(data, "orderId", order_id ? order_id : "");
    cJSON_AddItemToObject(root, "data", data);
    return json_to_buf(root, buf, size);
}

int Coffee_BuildMake(char *buf, size_t size,
                     const char *order_id, const char *timestamp,
                     const char *product_id, const char *recipe_name)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *data = cJSON_CreateObject();
    cJSON *product = cJSON_CreateObject();

    cJSON_AddStringToObject(root, "cmd", "make");
    cJSON_AddStringToObject(data, "orderId", order_id ? order_id : "");
    cJSON_AddStringToObject(data, "timestamp", timestamp ? timestamp : "");
    cJSON_AddStringToObject(product, "productId", product_id ? product_id : "");
    cJSON_AddStringToObject(product, "recipeName", recipe_name ? recipe_name : "");
    cJSON_AddStringToObject(product, "picPath", "");
    cJSON_AddStringToObject(product, "picPathBig", "");
    cJSON_AddItemToObject(product, "options", cJSON_CreateObject());
    cJSON_AddItemToObject(data, "product", product);
    cJSON_AddItemToObject(root, "data", data);
    return json_to_buf(root, buf, size);
}

/* ======================= 指令 JSON 解析 ======================= */
static cJSON *parse_data_object(const char *payload, cJSON **root_out)
{
    cJSON *root = cJSON_Parse(payload);
    cJSON *data;

    if (root == NULL) {
        return NULL;
    }
    data = cJSON_GetObjectItemCaseSensitive(root, "data");
    if (!cJSON_IsObject(data)) {
        data = NULL;
    }
    if (root_out != NULL) {
        *root_out = root;
    } else {
        cJSON_Delete(root);
    }
    return data;
}

int Coffee_GetCmd(const char *payload, char *cmd_out, size_t cmd_size)
{
    cJSON *root = cJSON_Parse(payload);
    cJSON *cmd;
    int ret = 0;

    if (root == NULL) {
        return 0;
    }
    cmd = cJSON_GetObjectItemCaseSensitive(root, "cmd");
    if (cJSON_IsString(cmd) && cmd->valuestring != NULL) {
        strncpy(cmd_out, cmd->valuestring, cmd_size - 1);
        cmd_out[cmd_size - 1] = '\0';
        ret = 1;
    }
    cJSON_Delete(root);
    return ret;
}

int Coffee_GetOrderId(const char *payload, char *out, size_t out_size)
{
    cJSON *root = NULL;
    cJSON *data = parse_data_object(payload, &root);
    cJSON *item;
    int ret = 0;

    if (root == NULL) {
        return 0;
    }
    item = data ? cJSON_GetObjectItemCaseSensitive(data, "orderId") : NULL;
    if (cJSON_IsString(item) && item->valuestring != NULL) {
        strncpy(out, item->valuestring, out_size - 1);
        out[out_size - 1] = '\0';
        ret = 1;
    }
    cJSON_Delete(root);
    return ret;
}

int Coffee_GetProductId(const char *payload, char *out, size_t out_size)
{
    cJSON *root = NULL;
    cJSON *data = parse_data_object(payload, &root);
    cJSON *product;
    cJSON *item;
    int ret = 0;

    if (root == NULL) {
        return 0;
    }
    product = data ? cJSON_GetObjectItemCaseSensitive(data, "product") : NULL;
    item = cJSON_IsObject(product) ? cJSON_GetObjectItemCaseSensitive(product, "productId") : NULL;
    if (cJSON_IsString(item) && item->valuestring != NULL) {
        strncpy(out, item->valuestring, out_size - 1);
        out[out_size - 1] = '\0';
        ret = 1;
    }
    cJSON_Delete(root);
    return ret;
}

int Coffee_GetMachineNum(const char *payload, char *out, size_t out_size)
{
    cJSON *root = NULL;
    cJSON *data = parse_data_object(payload, &root);
    cJSON *item;
    int ret = 0;

    if (root == NULL) {
        return 0;
    }
    item = data ? cJSON_GetObjectItemCaseSensitive(data, "machineNum") : NULL;
    if (cJSON_IsString(item) && item->valuestring != NULL) {
        strncpy(out, item->valuestring, out_size - 1);
        out[out_size - 1] = '\0';
        ret = 1;
    }
    cJSON_Delete(root);
    return ret;
}

static int get_data_number(const char *payload, const char *key, int *value)
{
    cJSON *root = NULL;
    cJSON *data = parse_data_object(payload, &root);
    cJSON *item;
    int ret = 0;

    if (root == NULL) {
        return 0;
    }
    item = data ? cJSON_GetObjectItemCaseSensitive(data, key) : NULL;
    if (cJSON_IsNumber(item)) {
        *value = (int)item->valuedouble;
        ret = 1;
    }
    cJSON_Delete(root);
    return ret;
}

int Coffee_GetStatus(const char *payload, int *status)
{
    return get_data_number(payload, "status", status);
}

int Coffee_GetResult(const char *payload, int *result)
{
    return get_data_number(payload, "result", result);
}

/* ======================= 订单号生成 ======================= */
int Coffee_GenOrderId(const char *machine_num, char *out, size_t out_size)
{
    /* 无 RTC 时使用开机毫秒数模拟递增时间, 便于测试唯一性 */
    static uint32_t counter = 0;
    uint32_t secs;
    char machine[6];
    size_t i;

    if (out_size < 25) {
        return 0;
    }
    secs = HAL_GetTick() / 1000U;
    counter++;

    /* 14 位“时间”: 固定基准 20250717102137 + 秒数 */
    {
        unsigned long long t = 20250717102137ULL + secs;
        snprintf(out, out_size, "%014llu", t);
    }

    /* 5 位机器号 */
    if (machine_num == NULL) {
        machine_num = "00000";
    }
    for (i = 0; i < 5; i++) {
        machine[i] = (machine_num[i] != '\0') ? machine_num[i] : '0';
    }
    machine[5] = '\0';
    strncat(out, machine, out_size - strlen(out) - 1);

    /* 5 位随机数 (用 tick 与计数混合作种子) */
    {
        uint32_t r = HAL_GetTick() * 1103515245U + counter * 12345U + 0x9E3779B9U;
        char rnd[8];
        r &= 0x00FFFFFFU;
        r %= 100000U;
        snprintf(rnd, sizeof(rnd), "%05lu", (unsigned long)r);
        strncat(out, rnd, out_size - strlen(out) - 1);
    }
    return 1;
}
