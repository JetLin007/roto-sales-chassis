# -*- coding: utf-8 -*-
"""
串口链路封装: 后台读线程 + 帧解析 + 发送/等待, 供 client / server 复用。

依赖: pyserial  (pip install pyserial)
"""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Callable, Deque, Optional

import serial
from serial.tools import list_ports

from coffee_proto import (Frame, FrameParser, MSG_TYPE_NORMAL, hexdump,
                          pack_frame)


def available_ports():
    """返回可用串口列表 [(device, description), ...]。"""
    return [(p.device, p.description) for p in list_ports.comports()]


def print_port_list() -> None:
    ports = available_ports()
    if not ports:
        print("未发现可用串口")
        return
    print("可用串口:")
    for dev, desc in ports:
        print("  %-10s %s" % (dev, desc))


class SerialLink:
    """一个带后台接收线程的串口链路。"""

    def __init__(self, port: str, baudrate: int = 115200,
                 verbose: bool = True,
                 on_frame: Optional[Callable[[Frame], None]] = None) -> None:
        self.port = port
        self.baudrate = baudrate
        self.verbose = verbose
        self.on_frame = on_frame

        self._parser = FrameParser()
        self._queue: Deque[Frame] = deque(maxlen=128)
        self._cv = threading.Condition()
        self._wlock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self.ser = serial.Serial(port, baudrate, timeout=0.05)
        self.ser.reset_input_buffer()

    # ---------- 生命周期 ----------
    def start(self) -> None:
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        try:
            self.ser.close()
        except Exception:
            pass

    # ---------- 收发 ----------
    def send(self, msg_type: int, payload) -> bytes:
        frame = pack_frame(msg_type, payload)
        if self.verbose:
            print("[TX] %s" % hexdump(frame))
            print("     %s" % (payload if isinstance(payload, str) else str(payload)))
        with self._wlock:                       # 允许多线程(含定时器)并发发送
            self.ser.write(frame)
            self.ser.flush()
        return frame

    def send_normal(self, payload) -> bytes:
        return self.send(MSG_TYPE_NORMAL, payload)

    def send_heartbeat(self, payload) -> bytes:
        return self.send(0x02, payload)

    def wait_for(self, predicate: Callable[[Frame], bool],
                 timeout: float = 3.0) -> Optional[Frame]:
        """等待队列中出现满足条件的帧, 命中后将其从队列移除。超时返回 None。"""
        deadline = time.time() + timeout
        with self._cv:
            while True:
                for i, fr in enumerate(self._queue):
                    if predicate(fr):
                        del self._queue[i]
                        return fr
                remaining = deadline - time.time()
                if remaining <= 0:
                    return None
                self._cv.wait(remaining)

    # ---------- 后台线程 ----------
    def _reader_loop(self) -> None:
        while not self._stop.is_set():
            try:
                data = self.ser.read(256)
            except Exception as exc:      # 串口拔出等异常
                if not self._stop.is_set():
                    print("[ERR] 串口读取失败: %s" % exc)
                return
            if not data:
                continue
            for fr in self._parser.feed(data):
                if self.verbose:
                    print("[RX] %s" % hexdump(fr.raw))
                    print("     %s" % fr.payload)
                with self._cv:
                    self._queue.append(fr)
                    self._cv.notify_all()
                if self.on_frame is not None:
                    try:
                        self.on_frame(fr)
                    except Exception as exc:
                        print("[ERR] on_frame 处理异常: %s" % exc)
