# -*- coding: utf-8 -*-
"""
原始串口监听: 不做任何协议解析, 只把收到的每个字节按 十六进制 + ASCII 打印。
用于判断咖啡机到底有没有回数据、回的是什么。

用法:
    python raw_monitor.py COM26            # 默认 115200 8N1
    python raw_monitor.py COM26 9600       # 指定波特率
    python raw_monitor.py COM26 115200 -s  # 打开后自动发一次 machineStatus 请求
"""

from __future__ import annotations

import sys
import threading
import time

import serial

# 与 coffee_proto.pack_frame 默认配置一致: F1 | 长度(大端) | 类型 | JSON | CRC(低字节在前, 覆盖类型+JSON)
def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF

def pack(msg_type: int, payload: str) -> bytes:
    p = payload.encode("utf-8")
    body_len = 1 + len(p) + 2
    frame = bytearray([0xF1, (body_len >> 8) & 0xFF, body_len & 0xFF, msg_type])
    frame += p
    crc = crc16_modbus(bytes(frame[3:]))
    frame += bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    return bytes(frame)

def hexdump(data: bytes) -> str:
    return " ".join("%02X" % b for b in data)

def main(argv) -> int:
    if len(argv) < 2:
        print("用法: python raw_monitor.py <COM口> [波特率] [-s]")
        return 0

    port = argv[1]
    baud = int(argv[2]) if len(argv) >= 3 and argv[2].isdigit() else 115200
    send_status = "-s" in argv

    ser = serial.Serial(port, baud, timeout=0.2)
    ser.reset_input_buffer()
    print("已打开 %s @ %d 8N1, 开始监听 (Ctrl+C 退出)" % (port, baud))

    if send_status:
        time.sleep(0.3)
        f = pack(0x01, '{"cmd":"machineStatus"}')
        ser.write(f)
        ser.flush()
        print("[TX] %s" % hexdump(f))

    total = 0
    try:
        while True:
            data = ser.read(256)
            if not data:
                continue
            total += len(data)
            ts = time.strftime("%H:%M:%S")
            ascii_repr = "".join(chr(b) if 32 <= b < 127 else "." for b in data)
            print("[%s RX %3d 字节] %s" % (ts, len(data), hexdump(data)))
            print("                  |%s|" % ascii_repr)
    except KeyboardInterrupt:
        print("\n共收到 %d 字节, 退出" % total)
    finally:
        ser.close()
    return 0

if __name__ == "__main__":
    sys.exit(main(sys.argv))