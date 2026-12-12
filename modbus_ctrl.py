"""
modbus_ctrl.py - 通过 Modbus RTU (RS485 / USART3) 控制底盘电机
================================================================

依赖: pip install pyserial
用法:
  python modbus_ctrl.py --port COM16
  python modbus_ctrl.py --port COM16 status                      # 读全部状态
  python modbus_ctrl.py --port COM16 set --linear 0.5 --angular 0   # 直行 0.5 m/s
  python modbus_ctrl.py --port COM16 set --linear 0 --angular 1.0   # 原地左转 1.0 rad/s
  python modbus_ctrl.py --port COM16 set --linear -0.3            # 后退 0.3 m/s
  python modbus_ctrl.py --port COM16 stop                        # 急停
  python modbus_ctrl.py --port COM16 get 0x0005                  # 读单个寄存器

寄存器映射 (速度类单位 = 实际值 x100, 分辨率 0.01):
  0x0000  目标线速度 x100 (m/s)        R/W
  0x0001  目标角速度 x100 (rad/s)      R/W
  0x0002  控制命令 (1=应用, 2=急停)     W
  0x0003  实际线速度 x100 (m/s)        R
  0x0004  实际角速度 x100 (rad/s)      R
  0x0005  左电机状态字 (CiA402)        R
  0x0006  右电机状态字 (CiA402)        R
  0x0007  抱闸测试 (0=合闸,1=松闸,2=自动)  R/W  (仅大研固件, 硬件验证用)

从机地址 0x01, 波特率 115200 8N1.

命令	作用	示例
status / s	读全部状态	status
set <线速度> [角速度]	设目标速度，角速度默认 0	set 0.5 0、set -0.3、set 0 1.0
stop	急停	stop
brake <动作>	抱闸测试: release=松闸 / lock=合闸 / auto=恢复自动	brake release、brake lock、brake auto
get <addr>	读单个寄存器（支持 0x 前缀）	get 0x0005
help / h / ?	显示帮助	help
quit / q / exit	退出	q（或 Ctrl+C / Ctrl+Z）
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.stderr.write("[!] 缺少依赖: pip install pyserial\n")
    sys.exit(1)

DEFAULT_PORT = "COM16"
DEFAULT_BAUD = 115200
DEFAULT_SLAVE = 0x01
TIMEOUT = 0.3  # 秒, 等待应答


# ======================== Modbus RTU 底层 ========================
def calc_crc16(data: bytes) -> bytes:
    """Modbus RTU CRC16 (低字节在前)"""
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def build_frame(slave: int, pdu: bytes) -> bytes:
    """从机地址 + PDU + CRC"""
    payload = bytes([slave]) + pdu
    return payload + calc_crc16(payload)


def u16_to_bytes(v: int) -> bytes:
    return bytes([(v >> 8) & 0xFF, v & 0xFF])


def bytes_to_u16(b: bytes) -> int:
    return (b[0] << 8) | b[1]


def u16_to_i16(v: int) -> int:
    """uint16 解释为有符号 int16"""
    return v if v < 0x8000 else v - 0x10000


# ======================== 串口收发 ========================
class ModbusClient:
    def __init__(self, port, baud, slave):
        self.slave = slave
        self.ser = serial.Serial(port, baud, timeout=TIMEOUT, write_timeout=1)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def _transact(self, pdu: bytes, expect_resp_len: int) -> bytes:
        """发送一帧并读取应答, 返回去掉地址/功能码/CRC 的数据段; 异常抛 RuntimeError"""
        frame = build_frame(self.slave, pdu)
        self.ser.reset_input_buffer()
        self.ser.write(frame)
        self.ser.flush()

        # 读应答: 先读 3 字节 (addr + func + 首字节) 判断异常, 再读剩余
        head = self.ser.read(3)
        if len(head) < 3:
            raise RuntimeError(f"无应答 (超时 {TIMEOUT}s), 发送帧={frame.hex(' ').upper()}")
        if head[0] != self.slave:
            raise RuntimeError(f"应答地址不匹配: 期望 0x{self.slave:02X}, 实际 0x{head[0]:02X}")
        func = head[1]
        if func & 0x80:
            # 异常应答
            exc = head[2]
            raise RuntimeError(f"Modbus 异常应答: 功能码 0x{func & 0x7F:02X}, 异常码 0x{exc:02X} ({exc_name(exc)})")
        # 读剩余字节
        rest = self.ser.read(expect_resp_len - 3)
        resp = head + rest
        if len(resp) < expect_resp_len:
            raise RuntimeError(f"应答长度不足: 期望 {expect_resp_len}, 实际 {len(resp)}: {resp.hex(' ').upper()}")
        # 校验 CRC
        crc_calc = calc_crc16(resp[:-2])
        if resp[-2:] != crc_calc:
            raise RuntimeError(f"应答 CRC 错误: 帧={resp.hex(' ').upper()}")
        return resp[2:-2]  # 去掉 addr + func + crc

    # ---- 0x03 读保持寄存器 ----
    def read_holding(self, addr: int, qty: int = 1) -> list:
        pdu = bytes([0x03]) + u16_to_bytes(addr) + u16_to_bytes(qty)
        expect = 5 + qty * 2  # addr+func+bc+data+crc
        data = self._transact(pdu, expect)
        bc = data[0]
        vals = []
        for i in range(qty):
            vals.append(bytes_to_u16(data[1 + i * 2: 3 + i * 2]))
        return vals

    # ---- 0x06 写单个寄存器 ----
    def write_single(self, addr: int, value: int) -> None:
        pdu = bytes([0x06]) + u16_to_bytes(addr) + u16_to_bytes(value & 0xFFFF)
        data = self._transact(pdu, 8)  # 应答回显 8 字节
        echo_addr = bytes_to_u16(data[0:2])
        echo_val = bytes_to_u16(data[2:4])
        if echo_addr != addr or echo_val != (value & 0xFFFF):
            raise RuntimeError(f"写回显不匹配: 期望 addr=0x{addr:04X} val=0x{value & 0xFFFF:04X}, "
                               f"实际 addr=0x{echo_addr:04X} val=0x{echo_val:04X}")

    # ---- 0x10 写多个寄存器 ----
    def write_multiple(self, addr: int, values: list) -> None:
        qty = len(values)
        data_bytes = b"".join(u16_to_bytes(v & 0xFFFF) for v in values)
        pdu = bytes([0x10]) + u16_to_bytes(addr) + u16_to_bytes(qty) + bytes([qty * 2]) + data_bytes
        expect = 8  # addr+func+start+qty+crc
        data = self._transact(pdu, expect)
        echo_addr = bytes_to_u16(data[0:2])
        echo_qty = bytes_to_u16(data[2:4])
        if echo_addr != addr or echo_qty != qty:
            raise RuntimeError(f"多写回显不匹配: 期望 addr=0x{addr:04X} qty={qty}, "
                               f"实际 addr=0x{echo_addr:04X} qty={echo_qty}")


def exc_name(code: int) -> str:
    return {1: "非法功能码", 2: "非法数据地址", 3: "非法数据值", 4: "从机设备故障"}.get(code, "未知")


# ======================== 寄存器常量 ========================
REG_TARGET_LINEAR = 0x0000
REG_TARGET_ANGULAR = 0x0001
REG_CONTROL_CMD = 0x0002
REG_ACTUAL_LINEAR = 0x0003
REG_ACTUAL_ANGULAR = 0x0004
REG_LEFT_STATUSWORD = 0x0005
REG_RIGHT_STATUSWORD = 0x0006
REG_BRAKE_CMD = 0x0007       # 抱闸测试 (仅大研固件): 0=合闸 1=松闸 2=恢复自动

CTRL_STOP = 2
BRAKE_LOCK = 0
BRAKE_RELEASE = 1
BRAKE_AUTO = 2


# ======================== 命令实现 ========================
def cmd_status(c):
    vals = c.read_holding(0x0000, 7)
    print("\n========== 底盘状态 (Modbus) ==========")
    print(f"  目标线速度 : {u16_to_i16(vals[0]) / 100:+.3f} m/s   (reg 0x{REG_TARGET_LINEAR:04X}={vals[0]})")
    print(f"  目标角速度 : {u16_to_i16(vals[1]) / 100:+.3f} rad/s (reg 0x{REG_TARGET_ANGULAR:04X}={vals[1]})")
    print(f"  实际线速度 : {u16_to_i16(vals[3]) / 100:+.3f} m/s   (reg 0x{REG_ACTUAL_LINEAR:04X}={vals[3]})")
    print(f"  实际角速度 : {u16_to_i16(vals[4]) / 100:+.3f} rad/s (reg 0x{REG_ACTUAL_ANGULAR:04X}={vals[4]})")
    print(f"  左电机状态字: 0x{vals[5]:04X}  (bit2=Operation Enabled)")
    print(f"  右电机状态字: 0x{vals[6]:04X}")
    # 抱闸状态 (仅大研固件有 0x0007, Kinco 读此寄存器会异常 -> 跳过)
    try:
        bv = c.read_holding(REG_BRAKE_CMD, 1)[0]
        bname = {BRAKE_LOCK: "LOCK 合闸(手动)", BRAKE_RELEASE: "RELEASE 松闸(手动)",
                 BRAKE_AUTO: "AUTO 自动管理"}.get(bv, f"0x{bv:04X}")
        print(f"  抱闸       : {bname}  (reg 0x{REG_BRAKE_CMD:04X}={bv})")
    except RuntimeError:
        pass
    print("========================================\n")


def cmd_set(c, linear, angular):
    # 用 0x10 一次性原子写入线速度+角速度 (避免分两次写中间态)
    lin_val = int(round(linear * 100)) & 0xFFFF
    ang_val = int(round(angular * 100)) & 0xFFFF
    c.write_multiple(0x0000, [lin_val, ang_val])
    time.sleep(0.05)
    # 读回确认 (闭环验证)
    vals = c.read_holding(0x0000, 2)
    print(f"[OK] 已设置: 线速度={u16_to_i16(vals[0]) / 100:+.3f} m/s, "
          f"角速度={u16_to_i16(vals[1]) / 100:+.3f} rad/s")


def cmd_stop(c):
    c.write_single(REG_CONTROL_CMD, CTRL_STOP)
    time.sleep(0.05)
    vals = c.read_holding(REG_ACTUAL_LINEAR, 1)
    print(f"[OK] 急停已下发, 当前实际线速度={u16_to_i16(vals[0]) / 100:+.3f} m/s")


def cmd_get(c, addr):
    vals = c.read_holding(addr, 1)
    v = vals[0]
    print(f"reg 0x{addr:04X} = 0x{v:04X}  (unsigned={v}, signed={u16_to_i16(v)})")


def cmd_brake(c, action):
    """抱闸测试: action = release(松闸) / lock(合闸) / auto(恢复自动管理).
    直接写 0x0007, 固件下发 CAN 抱闸帧, 用于硬件验证; 进入手动模式后控制环不再自动管理."""
    mapping = {"release": BRAKE_RELEASE, "lock": BRAKE_LOCK, "auto": BRAKE_AUTO,
               "1": BRAKE_RELEASE, "0": BRAKE_LOCK, "2": BRAKE_AUTO}
    val = mapping.get(str(action).lower())
    if val is None:
        print(f"[!] 未知抱闸动作: {action}  (可用: release / lock / auto)")
        return
    c.write_single(REG_BRAKE_CMD, val)
    time.sleep(0.05)
    echo = c.read_holding(REG_BRAKE_CMD, 1)[0]
    name = {BRAKE_LOCK: "LOCK 合闸(电机锁死)", BRAKE_RELEASE: "RELEASE 松闸(电机可转)",
            BRAKE_AUTO: "AUTO 恢复自动管理"}.get(echo, f"0x{echo:04X}")
    print(f"[OK] 抱闸指令已下发: reg 0x{REG_BRAKE_CMD:04X}={echo} -> {name}")
    if echo == BRAKE_AUTO:
        print("     已恢复控制环自动管理 (使能松闸 / 急停合闸).")
    else:
        print("     当前为手动测试模式, 控制环不再自动管理抱闸. 验证完成后发送 'brake auto' 恢复.")


# ======================== 打开串口 ========================
def open_client(port, baud, slave):
    try:
        return ModbusClient(port, baud, slave)
    except serial.SerialException as e:
        sys.stderr.write(f"[!] 打开串口 {port} 失败: {e}\n")
        sys.exit(1)


# ======================== 单次命令执行 (脚本化) ========================
def run_once(args):
    c = open_client(args.port, args.baud, args.slave)
    try:
        if args.cmd == "status":
            cmd_status(c)
        elif args.cmd == "set":
            cmd_set(c, args.linear, args.angular)
        elif args.cmd == "stop":
            cmd_stop(c)
        elif args.cmd == "get":
            cmd_get(c, args.addr)
        elif args.cmd == "brake":
            cmd_brake(c, args.action)
    except RuntimeError as e:
        sys.stderr.write(f"[!] Modbus 通信失败: {e}\n")
        sys.exit(2)
    finally:
        c.close()


# ======================== 交互模式 (REPL) ========================
HELP_TEXT = """\
交互命令:
  status / s              读取全部状态
  set <线速度> [角速度]   设置目标速度 (m/s, rad/s), 角速度默认 0
                          例: set 0.5 0    set -0.3    set 0 1.0
  stop                    急停
  brake <动作>            抱闸测试: release=松闸 / lock=合闸 / auto=恢复自动 (仅大研固件)
  get <addr>              读单个寄存器 (支持 0x 前缀), 例: get 0x0005
  help / h / ?            显示本帮助
  quit / q / exit         退出 (或 Ctrl+C / Ctrl+Z)
"""


def interactive_loop(port, baud, slave):
    c = open_client(port, baud, slave)
    print(f"[*] 已连接 {port} @ {baud} 8N1, 从机 0x{slave:02X}. 输入 help 查看命令.")
    print()
    try:
        cmd_status(c)  # 启动先读一次状态
    except RuntimeError as e:
        sys.stderr.write(f"[!] 初始状态读取失败: {e} (连接正常?)\n")

    while True:
        try:
            line = input("modbus> ").strip()
        except (EOFError, KeyboardInterrupt):
            # Ctrl+Z (Windows EOF) / Ctrl+C / 管道无输入 -> 优雅退出, 不崩溃
            print("\n[*] 退出.")
            break

        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()

        try:
            if cmd in ("quit", "q", "exit"):
                print("[*] 退出.")
                break
            elif cmd in ("help", "h", "?"):
                print(HELP_TEXT)
            elif cmd in ("status", "s"):
                cmd_status(c)
            elif cmd == "set":
                if len(parts) < 2:
                    print("用法: set <线速度> [角速度]  例: set 0.5 0")
                    continue
                try:
                    linear = float(parts[1])
                    angular = float(parts[2]) if len(parts) >= 3 else 0.0
                except ValueError:
                    print(f"[!] 速度参数不是数字: {parts[1:]}")
                    continue
                cmd_set(c, linear, angular)
            elif cmd == "stop":
                cmd_stop(c)
            elif cmd == "brake":
                if len(parts) < 2:
                    print("用法: brake <release|lock|auto>  例: brake release")
                    continue
                cmd_brake(c, parts[1])
            elif cmd == "get":
                if len(parts) < 2:
                    print("用法: get <addr>  例: get 0x0005")
                    continue
                try:
                    addr = int(parts[1], 0)
                except ValueError:
                    print(f"[!] 地址无效: {parts[1]}")
                    continue
                cmd_get(c, addr)
            else:
                print(f"[!] 未知命令: {cmd} (输入 help 查看帮助)")
        except RuntimeError as e:
            # 单次通信失败不退出循环, 提示后继续
            sys.stderr.write(f"[!] 通信失败: {e}\n")

    c.close()


# ======================== 入口 ========================
def main():
    p = argparse.ArgumentParser(
        description="Modbus RTU 底盘电机控制 (带子命令时单次执行; 不带子命令进入交互模式)",
        # 不带子命令时不要报错退出, 交给交互模式
    )
    p.add_argument("--port", default=DEFAULT_PORT, help=f"串口 (默认 {DEFAULT_PORT})")
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"波特率 (默认 {DEFAULT_BAUD})")
    p.add_argument("--slave", type=lambda x: int(x, 0), default=DEFAULT_SLAVE, help=f"从机地址 (默认 0x{DEFAULT_SLAVE:02X})")
    sub = p.add_subparsers(dest="cmd", required=False)

    sub.add_parser("status", help="读取全部状态 (单次执行)")

    sp = sub.add_parser("set", help="设置目标速度 (单次执行)")
    sp.add_argument("--linear", type=float, default=0.0, help="目标线速度 m/s (默认 0)")
    sp.add_argument("--angular", type=float, default=0.0, help="目标角速度 rad/s (默认 0)")

    sub.add_parser("stop", help="急停 (单次执行)")

    gp = sub.add_parser("get", help="读单个寄存器 (单次执行)")
    gp.add_argument("addr", type=lambda x: int(x, 0), help="寄存器地址, 如 0x0005")

    bp = sub.add_parser("brake", help="抱闸测试: release=松闸 / lock=合闸 / auto=恢复自动 (仅大研固件)")
    bp.add_argument("action", help="release | lock | auto")

    args = p.parse_args()

    if args.cmd:
        # 带子命令: 脚本化单次执行
        run_once(args)
    else:
        # 不带子命令: 进入交互模式
        interactive_loop(args.port, args.baud, args.slave)


if __name__ == "__main__":
    main()
