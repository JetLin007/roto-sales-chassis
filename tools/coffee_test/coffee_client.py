# -*- coding: utf-8 -*-
"""
PC 端「点单系统(发起方)」测试工具  —— 对接开发板被烧录为「咖啡机(应答方)」的角色。

对应固件编译宏: COFFEE_ROLE_MACHINE = 1  (板子当咖啡机/模拟器)

用法:
    python coffee_client.py                 # 列出串口
    python coffee_client.py COM5            # 打开 COM5, 进入交互式命令行
    python coffee_client.py COM5 115200
    python coffee_client.py COM5 -y         # 打开后自动跑一遍完整测试序列

交互命令:
    help                        显示帮助
    hb                          发送心跳
    status                      查询机器状态
    canister                    查询料盒列表
    product                     查询饮品列表
    make <productId> [orderId]  发送制作指令 (orderId 省略则自动生成)
    query <orderId>             查询订单结果
    auto                        自动跑一遍完整测试序列
    quit / exit                 退出
"""

from __future__ import annotations

import sys
import time

from coffee_link import SerialLink, print_port_list
from coffee_proto import (Frame, MSG_TYPE_HEARTBEAT, RESULT_TEXT, STATUS_TEXT,
                          build_canister_list_query, build_heartbeat,
                          build_machine_status_query, build_make,
                          build_product_list_query, build_query_order,
                          gen_order_id, machine_num_of, order_id_of, result_of,
                          status_of)

PASS = "[PASS]"
FAIL = "[FAIL]"

_last_make_order = None


# ======================= 等待辅助 =======================
def wait_cmd(link: SerialLink, cmd: str, timeout: float = 3.0):
    return link.wait_for(lambda f: f.cmd == cmd, timeout)


def timed_ts() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S")


# ======================= 单条测试 =======================
def t_heartbeat(link: SerialLink) -> bool:
    print("\n>>> 测试: 心跳")
    link.send_heartbeat(build_heartbeat())
    fr = wait_cmd(link, "heartBeat", 3.0)
    if fr is None:
        print(FAIL, "未收到 heartBeat 回复")
        return False
    print(PASS, "心跳正常")
    return True


def t_machine_status(link: SerialLink) -> bool:
    print("\n>>> 测试: 查询机器状态")
    link.send_normal(build_machine_status_query())
    fr = wait_cmd(link, "machineStatusReply", 3.0)
    if fr is None:
        print(FAIL, "未收到 machineStatusReply")
        return False
    st = status_of(fr)
    print(PASS, "机器号=%s 状态=%s(%s)" % (machine_num_of(fr), st,
                                          STATUS_TEXT.get(st, "未知")))
    return True


def t_canister_list(link: SerialLink) -> bool:
    print("\n>>> 测试: 查询料盒列表")
    link.send_normal(build_canister_list_query())
    fr = wait_cmd(link, "canisterListReply", 3.0)
    if fr is None:
        print(FAIL, "未收到 canisterListReply")
        return False
    obj = fr.json or {}
    items = obj.get("data") or []
    print(PASS, "料盒数量=%d" % len(items))
    for it in items:
        print("       #%s %s 余量%s%%" % (it.get("number"), it.get("name"),
                                         it.get("levelPercent")))
    return len(items) > 0


def t_product_list(link: SerialLink) -> bool:
    print("\n>>> 测试: 查询饮品列表")
    link.send_normal(build_product_list_query())
    fr = wait_cmd(link, "productListReply", 3.0)
    if fr is None:
        print(FAIL, "未收到 productListReply")
        return False
    obj = fr.json or {}
    items = obj.get("data") or []
    print(PASS, "饮品数量=%d" % len(items))
    for it in items:
        print("       %s %s 价格=%s" % (it.get("productId"), it.get("productName"),
                                       it.get("productPrice")))
    return len(items) > 0


def t_make(link: SerialLink, product_id: str = "P001002",
           order_id: str = None, timeout: float = 20.0) -> bool:
    global _last_make_order
    print("\n>>> 测试: 制作饮品 %s" % product_id)
    if not order_id:
        order_id = gen_order_id()

    link.send_normal(build_make(order_id, timed_ts(), product_id))

    acc = wait_cmd(link, "acceptOrder", 3.0)
    if acc is None:
        print(FAIL, "未收到 acceptOrder")
        return False
    print(PASS, "接单回复: %s" % acc.payload)

    print("    等待 makeResult (最长 %.0fs)..." % timeout)
    res = wait_cmd(link, "makeResult", timeout)
    if res is None:
        print(FAIL, "未收到 makeResult")
        return False
    r = result_of(res)
    _last_make_order = order_id
    print(PASS, "制作结果 orderId=%s result=%s(%s)" % (order_id_of(res), r,
                                                      RESULT_TEXT.get(r, "未知")))
    return r == 1


def t_query_order(link: SerialLink, order_id: str) -> bool:
    print("\n>>> 测试: 查询订单 %s" % order_id)
    link.send_normal(build_query_order(order_id))
    fr = wait_cmd(link, "orderResult", 3.0)
    if fr is None:
        print(FAIL, "未收到 orderResult")
        return False
    print(PASS, "订单结果: %s" % fr.payload)
    return True


# ======================= 自动序列 =======================
def run_auto(link: SerialLink) -> None:
    print("\n================ 自动测试开始 ================")
    results = []
    results.append(("心跳", t_heartbeat(link)))
    time.sleep(0.2)
    results.append(("机器状态", t_machine_status(link)))
    time.sleep(0.2)
    results.append(("料盒列表", t_canister_list(link)))
    time.sleep(0.2)
    results.append(("饮品列表", t_product_list(link)))
    time.sleep(0.2)
    ok_make = t_make(link, "P001002")
    results.append(("制作饮品", ok_make))
    if _last_make_order:
        time.sleep(0.2)
        results.append(("查询订单", t_query_order(link, _last_make_order)))

    print("\n================ 测试结果汇总 ================")
    passed = 0
    for name, ok in results:
        print("  %-10s %s" % (name, PASS if ok else FAIL))
        passed += 1 if ok else 0
    print("  合计: %d/%d 通过" % (passed, len(results)))
    print("=============================================")


# ======================= 交互命令 =======================
def print_help() -> None:
    print("""
---- 点单系统测试命令 ----
  help                        显示帮助
  hb                          发送心跳
  status                      查询机器状态
  canister                    查询料盒列表
  product                     查询饮品列表
  make <productId> [orderId]  发送制作指令
  query <orderId>             查询订单结果
  auto                        自动跑一遍完整测试序列
  quit / exit                 退出
--------------------------
""")


def interactive(link: SerialLink) -> None:
    print_help()
    while True:
        try:
            line = input("coffee> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()
        try:
            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "help":
                print_help()
            elif cmd == "hb":
                t_heartbeat(link)
            elif cmd == "status":
                t_machine_status(link)
            elif cmd == "canister":
                t_canister_list(link)
            elif cmd == "product":
                t_product_list(link)
            elif cmd == "make" and len(parts) >= 2:
                t_make(link, parts[1], parts[2] if len(parts) >= 3 else None)
            elif cmd == "query" and len(parts) >= 2:
                t_query_order(link, parts[1])
            elif cmd == "auto":
                run_auto(link)
            else:
                print("未知命令: %s (输入 help)" % line)
        except Exception as exc:
            print("[ERR] 命令执行异常: %s" % exc)


# ======================= 入口 =======================
def main(argv) -> int:
    if len(argv) < 2:
        print_port_list()
        print("\n用法: python coffee_client.py <COM口> [波特率] [-y]")
        return 0

    port = argv[1]
    baud = int(argv[2]) if len(argv) >= 3 and argv[2].isdigit() else 115200
    auto = ("-y" in argv) or ("--yes" in argv)

    try:
        link = SerialLink(port, baud)
    except Exception as exc:
        print("[ERR] 打开串口 %s 失败: %s" % (port, exc))
        return 1

    link.start()
    print("已打开 %s @ %d 8N1 (角色: 点单系统/发起方)" % (port, baud))
    try:
        if auto:
            run_auto(link)
        else:
            interactive(link)
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
