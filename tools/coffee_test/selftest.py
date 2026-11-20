# -*- coding: utf-8 -*-
"""
离线自测 (无需硬件/串口) —— 验证帧编解码、CRC、粘包/拆包 与 双向对话一致性。

运行:
    python selftest.py

覆盖:
    1. CRC-16/MODBUS 标准测试向量
    2. 组帧 -> 逐字节解析 往返一致
    3. 粘包 (一包多帧) 与 拆包 (半包分多次投喂)
    4. CRC 错误 / 非法长度 帧被丢弃
    5. 点单系统 <-> 咖啡机 内存对话 (双向角色逻辑一致性)
"""

from __future__ import annotations

import json
import sys

from coffee_proto import (BREWING, MSG_TYPE_HEARTBEAT, MSG_TYPE_NORMAL,
                          RESULT_OK, STANDBY, FrameParser,
                          build_accept_order, build_canister_list_query,
                          build_canister_list_reply, build_heartbeat,
                          build_heartbeat_reply, build_make,
                          build_make_result, build_machine_status_query,
                          build_machine_status_reply, build_order_result,
                          build_product_list_query, build_product_list_reply,
                          build_query_order, crc16_modbus, hexdump,
                          order_id_of, pack_frame)

_fail = 0
_pass = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    global _fail, _pass
    if cond:
        _pass += 1
        print("  [PASS] %s" % name)
    else:
        _fail += 1
        print("  [FAIL] %s %s" % (name, detail))


# ======================= 1. CRC =======================
def test_crc() -> None:
    print("\n[1] CRC-16/MODBUS 测试向量")
    v = crc16_modbus(b"123456789")
    check("CRC('123456789') == 0x4B37", v == 0x4B37, "实际=0x%04X" % v)
    v2 = crc16_modbus(b"")
    check("CRC('') == 0xFFFF (初值)", v2 == 0xFFFF, "实际=0x%04X" % v2)


# ======================= 2. 往返 =======================
def test_roundtrip() -> None:
    print("\n[2] 组帧 -> 逐字节解析 往返")
    payload = build_machine_status_reply("00000", 6)
    frame = pack_frame(MSG_TYPE_NORMAL, payload)

    check("帧头为 0xF1", frame[0] == 0xF1)
    body_len = (frame[1] << 8) | frame[2]
    check("总长度字段 == len(帧)-3", body_len == len(frame) - 3,
          "字段=%d 实际=%d" % (body_len, len(frame) - 3))
    check("类型 == 0x01", frame[3] == MSG_TYPE_NORMAL)

    parser = FrameParser()
    got = None
    for b in frame:                      # 逐字节投喂, 模拟串口流
        got = parser.feed_byte(b)
    check("解析出 1 帧", got is not None)
    if got is not None:
        check("msg_type 一致", got.msg_type == MSG_TYPE_NORMAL)
        check("payload 一致", got.payload == payload, "得到=%s" % got.payload)
        check("cmd == machineStatusReply", got.cmd == "machineStatusReply")


# ======================= 3. 粘包 / 拆包 =======================
def test_sticky_and_split() -> None:
    print("\n[3] 粘包 / 拆包")
    f1 = pack_frame(MSG_TYPE_NORMAL, build_machine_status_query())
    f2 = pack_frame(MSG_TYPE_HEARTBEAT, build_heartbeat())
    f3 = pack_frame(MSG_TYPE_NORMAL, build_canister_list_reply())

    parser = FrameParser()
    frames = parser.feed(f1 + f2 + f3)      # 三个帧粘在一个数据块里
    check("粘包: 一次投喂解析出 3 帧", len(frames) == 3, "实际=%d" % len(frames))
    if len(frames) == 3:
        check("粘包: 顺序与类型正确",
              frames[0].cmd == "machineStatus" and
              frames[1].cmd == "heartBeat" and
              frames[1].msg_type == MSG_TYPE_HEARTBEAT and
              frames[2].cmd == "canisterListReply")

    parser = FrameParser()
    blob = f1 + f2
    out = []
    out += parser.feed(blob[0:5])           # 半包
    out += parser.feed(blob[5:9])           # 又是一个半包
    out += parser.feed(blob[9:])            # 剩下
    check("拆包: 分 3 次投喂仍解析出 2 帧", len(out) == 2, "实际=%d" % len(out))
    if len(out) == 2:
        check("拆包: payload 正确", out[0].cmd == "machineStatus"
              and out[1].cmd == "heartBeat")


# ======================= 4. 错误帧 =======================
def test_bad_frames() -> None:
    print("\n[4] 错误帧被丢弃")
    frame = bytearray(pack_frame(MSG_TYPE_NORMAL, build_heartbeat()))
    frame[-1] ^= 0xFF                       # 破坏 CRC
    parser = FrameParser()
    frames = parser.feed(bytes(frame))
    check("CRC 错误帧被丢弃", len(frames) == 0)

    # 垃圾字节后接一个合法帧, 应能重新同步
    good = pack_frame(MSG_TYPE_NORMAL, build_heartbeat())
    parser = FrameParser()
    frames = parser.feed(b"\x00\x11\x22" + good)
    check("垃圾字节后能重新同步", len(frames) == 1 and frames[0].cmd == "heartBeat")


# ======================= 5. 双向对话 =======================
def _machine_side_reply(payload: str, order_state: dict) -> list:
    """咖啡机侧: 根据请求 payload 生成回复列表 (memory 传输)。"""
    obj = json.loads(payload)
    cmd = obj.get("cmd")
    replies = []
    if cmd == "heartBeat":
        replies.append(build_heartbeat_reply())
    elif cmd == "machineStatus":
        replies.append(build_machine_status_reply("00000", STANDBY))
    elif cmd == "canisterList":
        replies.append(build_canister_list_reply())
    elif cmd == "productList":
        replies.append(build_product_list_reply())
    elif cmd == "make":
        oid = obj.get("data", {}).get("orderId", "")
        order_state[oid] = RESULT_OK
        replies.append(build_accept_order(oid, True, BREWING))
        replies.append(build_make_result(oid, RESULT_OK, STANDBY))
    elif cmd == "queryOrder":
        oid = obj.get("data", {}).get("orderId", "")
        replies.append(build_order_result(oid, order_state.get(oid, RESULT_OK)))
    return replies


def test_dialogue() -> None:
    print("\n[5] 点单系统 <-> 咖啡机 内存对话 (双向)")
    order_state = {}

    # 模拟一条串口: 点单系统发出的帧 -> 咖啡机解析 -> 回帧 -> 点单系统解析
    def exchange(order_payload: str):
        # 点单系统发送
        frame_bytes = pack_frame(MSG_TYPE_NORMAL, order_payload)
        # 咖啡机侧解析
        rx = FrameParser()
        got = rx.feed(frame_bytes)
        assert len(got) == 1, "咖啡机侧解析失败"
        # 咖啡机回复
        replies = _machine_side_reply(got[0].payload, order_state)
        # 点单系统侧解析全部回复
        rx2 = FrameParser()
        parsed = []
        for rp in replies:
            parsed += rx2.feed(pack_frame(MSG_TYPE_NORMAL, rp))
        return parsed

    r = exchange(build_machine_status_query())
    check("状态查询: 收到 machineStatusReply",
          len(r) == 1 and r[0].cmd == "machineStatusReply")

    r = exchange(build_canister_list_query())
    check("料盒查询: 收到 canisterListReply",
          len(r) == 1 and r[0].cmd == "canisterListReply")

    r = exchange(build_product_list_query())
    check("饮品查询: 收到 productListReply",
          len(r) == 1 and r[0].cmd == "productListReply")

    oid = "20250717102137000001234567"
    r = exchange(build_make(oid, "2025-07-17 10:21:37", "P001002"))
    check("制作: 收到 acceptOrder + makeResult",
          len(r) == 2 and r[0].cmd == "acceptOrder" and r[1].cmd == "makeResult")
    check("制作: orderId 透传正确",
          order_id_of(r[1]) == oid, "得到=%s" % order_id_of(r[1]))

    r = exchange(build_query_order(oid))
    check("订单查询: 收到 orderResult", len(r) == 1 and r[0].cmd == "orderResult")

    # 展示一条真实帧的十六进制, 方便和固件串口打印对照
    demo = pack_frame(MSG_TYPE_NORMAL, build_heartbeat())
    print("     示例帧 (heartBeat): %s" % hexdump(demo))


# ======================= main =======================
def main() -> int:
    print("========== 咖啡机协议离线自测 ==========")
    test_crc()
    test_roundtrip()
    test_sticky_and_split()
    test_bad_frames()
    test_dialogue()
    print("\n========== 汇总: %d 通过, %d 失败 ==========" % (_pass, _fail))
    return 0 if _fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
