# -*- coding: utf-8 -*-
"""
PC 端「咖啡机(应答方 / 模拟器)」测试工具 —— 对接开发板被烧录为「点单系统(发起方)」的角色。

对应固件编译宏: COFFEE_ROLE_MACHINE = 0  (板子当点单系统)

收到板子发来的指令后自动按协议回复:
    heartBeat   -> heartBeat
    machineStatus -> machineStatusReply
    canisterList  -> canisterListReply
    productList   -> productListReply
    make          -> acceptOrder, 延时后自动上报 makeResult
    queryOrder    -> orderResult

用法:
    python coffee_server.py                 # 列出串口
    python coffee_server.py COM5            # 打开 COM5 开始应答
    python coffee_server.py COM5 115200

交互命令:
    help              显示帮助
    status            查看当前模拟机器状态
    status <n>        设置模拟机器状态 (0-14)
    delay <ms>        设置 make 后上报 makeResult 的延时 (毫秒)
    quiet / verbose   关闭 / 打开原始帧打印
    quit / exit       退出
"""

from __future__ import annotations

import sys
import threading

from coffee_link import SerialLink, print_port_list
from coffee_proto import (BREWING, RESULT_OK, STANDBY, STATUS_TEXT, Frame,
                          build_accept_order, build_canister_list_reply,
                          build_heartbeat_reply, build_make_result,
                          build_machine_status_reply, build_order_result,
                          build_product_list_reply, order_id_of)

MACHINE_NUM = "00000"


class MachineSim:
    """咖啡机应答方模拟器。"""

    def __init__(self, link: SerialLink,
                 status: int = STANDBY, make_delay_ms: int = 3000) -> None:
        self.link = link
        self.status = status
        self.make_delay_ms = make_delay_ms
        self._timers = []

    # ---------- 收到板子指令的分发 ----------
    def handle(self, fr: Frame) -> None:
        cmd = fr.cmd
        if cmd == "heartBeat":
            print("  < 心跳 -> 回复 heartBeat")
            self.link.send_heartbeat(build_heartbeat_reply())
        elif cmd == "machineStatus":
            print("  < 查询状态 -> 回复 machineStatusReply")
            self.link.send_normal(
                build_machine_status_reply(MACHINE_NUM, self.status))
        elif cmd == "canisterList":
            print("  < 查询料盒 -> 回复 canisterListReply")
            self.link.send_normal(build_canister_list_reply())
        elif cmd == "productList":
            print("  < 查询饮品 -> 回复 productListReply")
            self.link.send_normal(build_product_list_reply())
        elif cmd == "make":
            self._on_make(fr)
        elif cmd == "queryOrder":
            oid = order_id_of(fr)
            print("  < 查询订单 %s -> 回复 orderResult" % oid)
            self.link.send_normal(build_order_result(oid, RESULT_OK))
        else:
            print("  < 未知指令: %s" % fr.payload)

    def _on_make(self, fr: Frame) -> None:
        oid = order_id_of(fr)
        print("  < 制作指令 orderId=%s -> 接单 + 延时上报 makeResult" % oid)
        self.link.send_normal(build_accept_order(oid, True, BREWING))
        t = threading.Timer(self.make_delay_ms / 1000.0, self._finish_make, args=(oid,))
        t.daemon = True
        t.start()
        self._timers.append(t)

    def _finish_make(self, oid: str) -> None:
        print("  > 模拟制作完成 -> 上报 makeResult orderId=%s" % oid)
        self.link.send_normal(build_make_result(oid, RESULT_OK, STANDBY))

    def stop(self) -> None:
        for t in self._timers:
            t.cancel()


# ======================= 交互命令 =======================
def print_help() -> None:
    print("""
---- 咖啡机(模拟器)命令 ----
  help              显示帮助
  status            查看当前模拟机器状态
  status <n>        设置模拟机器状态 (0-14)
  delay <ms>        设置 makeResult 上报延时 (毫秒)
  quiet / verbose   关闭 / 打开原始帧打印
  quit / exit       退出
---------------------------
""")


def interactive(link: SerialLink, sim: MachineSim) -> None:
    print_help()
    while True:
        try:
            line = input("machine> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()
        if cmd in ("quit", "exit", "q"):
            break
        elif cmd == "help":
            print_help()
        elif cmd == "status" and len(parts) == 1:
            print("当前模拟机器状态 = %d(%s)" % (sim.status,
                                               STATUS_TEXT.get(sim.status, "未知")))
        elif cmd == "status" and len(parts) >= 2:
            try:
                sim.status = int(parts[1])
                print("已设置模拟机器状态 = %d(%s)" % (sim.status,
                                                     STATUS_TEXT.get(sim.status, "未知")))
            except ValueError:
                print("状态必须是数字 0-14")
        elif cmd == "delay" and len(parts) >= 2:
            try:
                sim.make_delay_ms = int(parts[1])
                print("已设置 makeResult 延时 = %d ms" % sim.make_delay_ms)
            except ValueError:
                print("延时必须是毫秒数")
        elif cmd == "quiet":
            link.verbose = False
            print("已关闭原始帧打印")
        elif cmd == "verbose":
            link.verbose = True
            print("已打开原始帧打印")
        else:
            print("未知命令: %s (输入 help)" % line)


# ======================= 入口 =======================
def main(argv) -> int:
    if len(argv) < 2:
        print_port_list()
        print("\n用法: python coffee_server.py <COM口> [波特率]")
        return 0

    port = argv[1]
    baud = int(argv[2]) if len(argv) >= 3 and argv[2].isdigit() else 115200

    sim = {}          # 先占位, 待 link 建好后再实例化

    def on_frame(fr: Frame) -> None:
        sim["obj"].handle(fr)

    try:
        link = SerialLink(port, baud, on_frame=on_frame)
    except Exception as exc:
        print("[ERR] 打开串口 %s 失败: %s" % (port, exc))
        return 1

    machine = MachineSim(link)
    sim["obj"] = machine

    link.start()
    print("已打开 %s @ %d 8N1 (角色: 咖啡机/应答方, 机器号 %s)" % (port, baud, MACHINE_NUM))
    try:
        interactive(link, machine)
    finally:
        machine.stop()
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
