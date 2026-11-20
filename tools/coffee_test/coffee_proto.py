# -*- coding: utf-8 -*-
"""
咖啡机 RS232 串口协议编解码库 —— 与固件 App/coffee_protocol.c 严格对齐。

数据帧结构 (默认配置, 与 coffee_protocol.h 中的三个可配置宏一致):

    +--------+------------+----------+----------------+-----------+
    |  0xF1  | 总长度(2B) | 类型(1B) |  Payload(JSON) | CRC16(2B) |
    +--------+------------+----------+----------------+-----------+
      帧头       大端       0x01/0x02      UTF-8        低字节在前

  * 总长度 = 类型(1) + Payload(N) + CRC(2), 不含帧头与总长度自身
  * CRC16  = Modbus (多项式 0x8005 反射为 0xA001, 初值 0xFFFF), 覆盖 类型 + Payload
  * 0x01   = 普通消息      0x02 = 心跳

本模块为纯 Python 实现, 不依赖 pyserial, 可脱离硬件做单元自测。
"""

from __future__ import annotations

import json
import random
from dataclasses import dataclass
from datetime import datetime
from typing import List, Optional, Union

# ======================= 协议常量 =======================
FRAME_HEAD = 0xF1
MSG_TYPE_NORMAL = 0x01
MSG_TYPE_HEARTBEAT = 0x02

MAX_PAYLOAD = 1024
MAX_FRAME = 1 + 2 + 1 + MAX_PAYLOAD + 2

# 机器状态 Status 对照表 (与 coffee_protocol.h 一致)
STANDBY = 0        # 正常待机
DOOR_OPEN = 1      # 开门状态
TESTING = 2        # 测试中
RINSING = 3        # 冲洗中
SANITIZING = 4     # 消毒中
DISPENSING = 5     # 分杯中
BREWING = 6        # 咖啡酿造中
DOSING = 7         # 料盒出粉中
DONE_WAIT = 8      # 咖啡完成等待取杯
WARNING = 9        # 机器警告
FAULT = 10         # 机器故障
RFID_DOOR = 11     # 有 RFID 开门请求
HEATING = 12       # 锅炉加热中
POWERON_INIT = 13  # 开机未初始化
NOT_HOME = 14      # 未处于售卖首页

STATUS_TEXT = {
    STANDBY: "正常待机", DOOR_OPEN: "开门状态", TESTING: "测试中",
    RINSING: "冲洗中", SANITIZING: "消毒中", DISPENSING: "分杯中",
    BREWING: "咖啡酿造中", DOSING: "料盒出粉中", DONE_WAIT: "完成等待取杯",
    WARNING: "机器警告", FAULT: "机器故障", RFID_DOOR: "RFID开门请求",
    HEATING: "锅炉加热中", POWERON_INIT: "开机未初始化", NOT_HOME: "未处于售卖首页",
}

# 制作结果 result 对照表
RESULT_FAIL = 0    # 制作失败
RESULT_OK = 1      # 制作成功
RESULT_PAUSE = 2   # 制作暂停
RESULT_RESUME = 3  # 制作恢复

RESULT_TEXT = {RESULT_FAIL: "失败", RESULT_OK: "成功", RESULT_PAUSE: "暂停", RESULT_RESUME: "恢复"}


# ======================= CRC-16/MODBUS =======================
def crc16_modbus(data: bytes) -> int:
    """CRC-16/MODBUS: 多项式 0xA001(反射), 初值 0xFFFF。返回整型。"""
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def _json_dumps(obj) -> str:
    """与 cJSON_PrintUnformatted 一致: 紧凑、无多余空格、保留中文。"""
    return json.dumps(obj, ensure_ascii=False, separators=(",", ":"))


# ======================= 组帧 / 解析 =======================
def pack_frame(msg_type: int,
               payload: Union[str, dict, list],
               *,
               crc_low_byte_first: bool = True,
               len_big_endian: bool = True,
               crc_include_header: bool = False) -> bytes:
    """把 JSON payload 打包成完整数据帧。参数默认值与固件宏一致。"""
    if isinstance(payload, (dict, list)):
        payload = _json_dumps(payload)
    pdata = payload.encode("utf-8")
    if len(pdata) > MAX_PAYLOAD:
        raise ValueError("payload too large: %d > %d" % (len(pdata), MAX_PAYLOAD))

    body_len = 1 + len(pdata) + 2
    frame = bytearray()
    frame.append(FRAME_HEAD)
    if len_big_endian:
        frame += bytes([(body_len >> 8) & 0xFF, body_len & 0xFF])
    else:
        frame += bytes([body_len & 0xFF, (body_len >> 8) & 0xFF])
    frame.append(msg_type)
    frame += pdata

    crc = crc16_modbus(bytes(frame) if crc_include_header else bytes(frame[3:]))
    if crc_low_byte_first:
        frame += bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    else:
        frame += bytes([(crc >> 8) & 0xFF, crc & 0xFF])
    return bytes(frame)


@dataclass
class Frame:
    """一帧解析结果。"""
    msg_type: int
    payload: str
    raw: bytes

    @property
    def json(self):
        """payload 反序列化 (失败返回 None)。"""
        try:
            return json.loads(self.payload)
        except (ValueError, TypeError):
            return None

    @property
    def cmd(self) -> Optional[str]:
        obj = self.json
        if isinstance(obj, dict):
            return obj.get("cmd")
        return None

    def __str__(self) -> str:
        return "type=0x%02X cmd=%s payload=%s" % (self.msg_type, self.cmd, self.payload)


class FrameParser:
    """逐字节状态机, 处理粘包/拆包; 与固件 Coffee_RxFeed 行为一致。"""

    def __init__(self) -> None:
        self._frame = bytearray()
        self._stage = 0
        self._body_len = 0

    def reset(self) -> None:
        self._frame = bytearray()
        self._stage = 0
        self._body_len = 0

    def feed_byte(self, byte: int) -> Optional[Frame]:
        if self._stage == 0:                      # 等帧头
            if byte == FRAME_HEAD:
                self._frame = bytearray([byte])
                self._stage = 1
        elif self._stage == 1:                    # 长度高字节
            self._frame.append(byte)
            self._stage = 2
        elif self._stage == 2:                    # 长度低字节
            self._frame.append(byte)
            self._body_len = (self._frame[1] << 8) | self._frame[2]
            if self._body_len < 3 or self._body_len > (1 + MAX_PAYLOAD + 2):
                self.reset()                      # 长度非法, 重新找帧头
            else:
                self._stage = 3
        elif self._stage == 3:                    # 收 body
            self._frame.append(byte)
            if len(self._frame) >= 3 + self._body_len:
                frame = self._extract()
                self.reset()
                return frame
        else:
            self.reset()
        return None

    def _extract(self) -> Optional[Frame]:
        f = self._frame
        if len(f) < 7:
            return None
        crc_recv = f[-2] | (f[-1] << 8)           # 低字节在前
        crc_calc = crc16_modbus(bytes(f[3:-2]))   # 覆盖 类型 + Payload
        if crc_recv != crc_calc:
            return None
        plen = self._body_len - 1 - 2
        payload = bytes(f[4:4 + plen]).decode("utf-8", errors="replace")
        return Frame(msg_type=f[3], payload=payload, raw=bytes(f))

    def feed(self, data: bytes) -> List[Frame]:
        out: List[Frame] = []
        for b in data:
            fr = self.feed_byte(b)
            if fr is not None:
                out.append(fr)
        return out


# ======================= Payload 构造: 发起方(点单系统) =======================
def build_heartbeat() -> str:
    return _json_dumps({"cmd": "heartBeat"})


def build_machine_status_query() -> str:
    return _json_dumps({"cmd": "machineStatus"})


def build_canister_list_query() -> str:
    return _json_dumps({"cmd": "canisterList"})


def build_product_list_query() -> str:
    return _json_dumps({"cmd": "productList"})


def build_query_order(order_id: str) -> str:
    return _json_dumps({"cmd": "queryOrder", "data": {"orderId": order_id}})


def build_make(order_id: str, timestamp: str,
               product_id: str, recipe_name: str = "") -> str:
    return _json_dumps({
        "cmd": "make",
        "data": {
            "orderId": order_id,
            "timestamp": timestamp,
            "product": {
                "productId": product_id,
                "recipeName": recipe_name or product_id,
                "picPath": "",
                "picPathBig": "",
                "options": {},
            },
        },
    })


# ======================= Payload 构造: 应答方(咖啡机) =======================
def build_heartbeat_reply() -> str:
    return _json_dumps({"cmd": "heartBeat"})


def build_machine_status_reply(machine_num: str, status: int,
                               faults: Optional[List[str]] = None) -> str:
    return _json_dumps({
        "cmd": "machineStatusReply",
        "data": {
            "machineNum": machine_num,
            "status": int(status),
            "faults": list(faults) if faults else [],
        },
    })


def build_accept_order(order_id: str, accept: bool, status: int,
                       faults: Optional[List[str]] = None) -> str:
    return _json_dumps({
        "cmd": "acceptOrder",
        "data": {
            "orderId": order_id,
            "accept": bool(accept),
            "status": int(status),
            "faults": list(faults) if faults else [],
        },
    })


def build_make_result(order_id: str, result: int, status: int,
                      faults: Optional[List[str]] = None) -> str:
    return _json_dumps({
        "cmd": "makeResult",
        "data": {
            "orderId": order_id,
            "result": int(result),
            "status": int(status),
            "faults": list(faults) if faults else [],
        },
    })


DEFAULT_CANISTERS = [
    {"canisterId": "170", "canisterName": "Coffee bean"},
    {"canisterId": "225", "canisterName": "Hot milk"},
    {"canisterId": "226", "canisterName": "Hot Milk Foam"},
]

DEFAULT_PRODUCTS = [
    {"productId": "103", "productName": "Espresso", "recipeName": "意式浓缩",
     "picPath": "ic_Espresso.png", "picPathBig": "ic_Espresso.png",
     "visible": "true", "saveOut": "false", "price": "14.85",
     "canisterIds": ["170"]},
    {"productId": "243", "productName": "latte", "recipeName": "拿铁",
     "picPath": "ic_Latte.png", "picPathBig": "ic_Latte.png",
     "visible": "false", "saveOut": "true", "price": "0.85",
     "canisterIds": ["226", "170", "225"]},
]


def build_canister_list_reply(items: Optional[List[dict]] = None) -> str:
    return _json_dumps({"cmd": "canisterListReply",
                        "data": list(items) if items is not None else DEFAULT_CANISTERS})


def build_product_list_reply(items: Optional[List[dict]] = None) -> str:
    return _json_dumps({"cmd": "productListReply",
                        "data": list(items) if items is not None else DEFAULT_PRODUCTS})


def build_order_result(order_id: str, result: int) -> str:
    return _json_dumps({"cmd": "orderResult",
                        "data": {"orderId": order_id, "result": int(result)}})


# ======================= 辅助 =======================
def gen_order_id(machine_num: str = "00000") -> str:
    """生成 14 位时间 + 5 位机器号 + 5 位随机数 = 24 位订单号 (协议第 8 节)。"""
    ts = datetime.now().strftime("%Y%m%d%H%M%S")
    machine = (machine_num + "00000")[:5]
    return ts + machine + ("%05d" % random.randint(0, 99999))


def hexdump(data: bytes, prefix: str = "") -> str:
    """把字节流渲染成 "F1 00 2A ..." 形式。"""
    body = " ".join("%02X" % b for b in data)
    return (prefix + body) if prefix else body


def machine_num_of(frame: Frame) -> str:
    obj = frame.json
    if isinstance(obj, dict) and isinstance(obj.get("data"), dict):
        return obj["data"].get("machineNum", "")
    return ""


def status_of(frame: Frame) -> Optional[int]:
    obj = frame.json
    if isinstance(obj, dict) and isinstance(obj.get("data"), dict):
        v = obj["data"].get("status")
        return int(v) if isinstance(v, (int, float)) else None
    return None


def order_id_of(frame: Frame) -> str:
    obj = frame.json
    if isinstance(obj, dict) and isinstance(obj.get("data"), dict):
        return obj["data"].get("orderId", "")
    return ""


def result_of(frame: Frame) -> Optional[int]:
    obj = frame.json
    if isinstance(obj, dict) and isinstance(obj.get("data"), dict):
        v = obj["data"].get("result")
        return int(v) if isinstance(v, (int, float)) else None
    return None
