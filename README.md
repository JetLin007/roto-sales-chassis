# 🚀 Roto Sales Chassis (AGV 差速底盘控制系统)

基于 STM32G474 的两轮差速 AGV 控制系统，采用现代 CMake 构建体系。支持 **CANopen 伺服电机控制**、**RS485 Modbus RTU 上位机控制**、**USART1 交互调试指令**，以及基于外部 SPI Flash 的高可靠 OTA 固件升级。

## 🛠️ 硬件架构

*   **主控芯片**：STM32G474VET6 (Cortex-M4, 170MHz, 512KB Flash, 128KB RAM)
*   **通信接口**：
    *   **RS485 (USART3, PB10/PB11)**：**一路两用**——Modbus RTU 电机控制 + OTA 固件下载（协议层隔离，互不干扰）
    *   **CAN (FDCAN1, PA11/PA12 AF9)**：控制 Kinco 低压伺服驱动器（CANopen 协议，500kbps 自动检测）
    *   **USART1 (PB6/PB7)**：调试串口，115200，支持文本交互指令（经 USB_TTL / CH340 连接电脑）
*   **电机**：Kinco 低压伺服，Mode -3（立即速度模式），节点 1=左轮，节点 2=右轮
*   **存储**：板载 16MB SPI Flash (W25Q128)
*   **底盘参数**：轮半径 0.10m，轮距 1.01m，减速比 30

## 📂 工程结构

本仓库包含两个完全独立的子工程，均使用独立的 `CMakePresets.json` 进行构建：
*   `roto-sales-chassis-app`：主应用程序（运行 FreeRTOS，负责电机控制、通信及固件下载）。
*   `roto-sales-chassis-boot`：引导程序（裸机运行，负责固件搬运、跳转及防变砖回滚）。
*   `Common` / `Port` / `App`：属于两个工程共享的跨平台抽象层与业务逻辑。

### App 关键模块

| 模块 | 职责 |
|------|------|
| `app_canopen.c/h` | CANopen 协议栈：SDO / NMT / TPDO + 伺服驱动 API（使能、速度、状态字） |
| `app_chassis.c/h` | 差速运动学 + 外环 PID + 梯形加减速 + 过零死区保护 |
| `app_modbus_rtu.c/h` | Modbus RTU 从站：0x03/0x06/0x10，寄存器映射到电机控制 |
| `app_modbus.c/h` | USART3 DMA 接收 + IDLE 帧检测（OTA 与 Modbus 共用底层） |
| `app_ota.c/h` | OTA 升级管理（外部 Flash 缓存 + 标志区） |
| `app_ymodem.c/h` | YModem 协议（固件传输） |
| `app_uart_cmd.c/h` | USART1 文本指令解析（调试用） |

## 💾 OTA Flash 分区规划

### 1. 内部 Flash (STM32G474 512KB)
*   `0x08000000 - 0x0800FFFF` (64KB)：**Bootloader** 引导程序。
*   `0x08010000 - 0x080107FF` (2KB)：**OTA 标志区**（存储状态、重试计数、CRC等）。
*   `0x08010800 - 0x0807FFFF` (446KB)：**APP 运行区**（唯一固定运行地址）。

### 2. 外部 SPI Flash (W25Q128 16MB)
*   `0x000000 - 0x0FFFFF` (1MB)：**OTA 下载缓存区**（临时存放下发的固件）。
*   `0x100000 - 0x1FFFFF` (1MB)：**出厂/安全备份区**（存放上一版安全固件，用于回滚）。

## 🛡️ 安全防变砖机制 (Rollback)
1. 新固件先通过 RS485 下载并保存在**外部 SPI Flash**。
2. 接收完成且校验通过后，写入标志区，重启。
3. Bootloader 将新固件搬运到内部运行区，并在标志区记录"测试状态 (TESTING)"。
4. 新固件启动后必须进行自检，自检通过后向标志区写入"确认状态 (CONFIRMED)"。
5. 若新固件启动失败并连续复位 3 次，Bootloader 将拒绝跳转，并从外部备份区恢复旧固件（待实现）。

## 🔌 电机控制 (CANopen)

### 链路状态
- ✅ FDCAN1 自动波特率检测（默认试 500kbps，匹配驱动器默认值）
- ✅ DSP402 状态机：`FAULT_RESET → SHUTDOWN → ENABLE_OP`，最终 Operation Enabled（状态字 `0x0237`）
- ✅ Mode -3（立即速度模式）速度环跟踪误差 < 3%
- ⚠️ **重要**：Kinco 伺服的 RS232 调试口与 CANopen 控制冲突，使用 CANopen 控制时**必须断开 RS232 线**，否则驱动器报 `0x6320` 故障无法使能

### 速度换算
驱动器目标速度寄存器 (0x60FF) 单位为内部计数：
```
DEC = rpm × 512 × 10000 / 1875
```
底盘运动学：线速度 v (m/s) → 轮速 rpm = v × 60 / (2π × 0.10) / 30。

### 控制参数（可在 `app_chassis.h` 调整）
| 参数 | 默认值 | 说明 |
|------|--------|------|
| 最大线速度 | 1.0 m/s | |
| 最大角速度 | 2.0 rad/s | |
| 加减速度 | 1.0 m/s² | 梯形规划限幅 |
| 过零死区 | ±0.02 m/s | 0 附近钳位，防抖动换向 |
| 外环 PID | Kp=1.0, Ki=0.5, Kd=0.0 | 实车调试后需调整 |
| 单节点测试 | `CANOPEN_SINGLE_NODE_TEST=1` | 调试时只启用左轮，接第二台电机后改为 0 |

## 🔧 Modbus RTU 控制接口 (USART3 / RS485)

从机地址 `0x01`，波特率 **115200 8N1**。支持功能码 **0x03**（读保持寄存器）、**0x06**（写单个）、**0x10**（写多个，原子操作）。

### 寄存器映射

速度类寄存器单位 = **实际值 × 100**（分辨率 0.01）。例如写 `50` = 0.50 m/s。

| 地址 | 名称 | 类型 | 说明 |
|------|------|------|------|
| `0x0000` | 目标线速度 | int16 R/W | m/s × 100，**写入立即生效** |
| `0x0001` | 目标角速度 | int16 R/W | rad/s × 100，写入立即生效 |
| `0x0002` | 控制命令 | uint16 W | `1`=应用目标，`2`=急停 |
| `0x0003` | 实际线速度 | int16 R | m/s × 100 |
| `0x0004` | 实际角速度 | int16 R | rad/s × 100 |
| `0x0005` | 左电机状态字 | uint16 R | CiA402（bit2=Operation Enabled） |
| `0x0006` | 右电机状态字 | uint16 R | CiA402 |

> 非法功能码 / 寄存器地址会返回标准 Modbus 异常应答（异常码 01/02/03/04）。

### RS485 通信协议共存（OTA 与 Modbus 隔离）

OTA 与 Modbus RTU 共用 USART3 物理通路，通过**三重隔离**保证互不干扰：

1. **协议层**：OTA 用自定义功能码 `0x41`，Modbus 用标准 `0x03/0x06/0x10`，功能码不重叠；`0x41` 在进入 Modbus 解析前被优先拦截。
2. **任务层**：进入 OTA 后置 `g_is_ota_mode=1`，`defaultTask` 跳过整个 Modbus 轮询分支，`App_ModbusRTU_HandleFrame` 不会被调用。
3. **中断层**：OTA 期间 USART3 IDLE 回调把数据直接交给 YModem，不置位 Modbus 帧标志。

OTA 完成/超时后自动恢复 `g_is_ota_mode=0` 并重启 Modbus DMA 接收，电机控制无需复位即可恢复。

## 📟 USART1 交互调试指令

调试串口（USART1 @ 115200）支持文本指令，**以回车结尾**：

| 指令 | 作用 | 示例 |
|------|------|------|
| `v <线速度> <角速度>` | 设置目标 | `v 0.5 0` 直行；`v 0 1.0` 原地左转；`v -0.3 0` 后退 |
| `s` | 急停（立即零速） | `s` |
| `d` | 查询当前目标/实际速度 | `d` |
| `h` / `?` | 显示帮助 | `h` |

> 线速度限幅 ±1.0 m/s，角速度限幅 ±2.0 rad/s，超限自动钳位。过零死区已生效。

## 🐍 上位机工具：modbus_ctrl.py

仓库根目录的 `modbus_ctrl.py` 是纯 pyserial 的 Modbus RTU 主机，**零额外依赖**（`pip install pyserial`）。

### 交互模式（默认）

```bash
python modbus_ctrl.py --port COM16
```

进入 `modbus>` 提示符，串口复用，启动自动读一次状态：

```
modbus> set 0.5 0        # 直行 0.5 m/s
modbus> set 0 1.0        # 原地左转
modbus> status           # 读全部状态
modbus> get 0x0005       # 读左电机状态字
modbus> stop             # 急停
modbus> q                # 退出 (或 Ctrl+C / Ctrl+Z)
```

### 脚本化单次执行（带子命令）

```bash
python modbus_ctrl.py --port COM16 set --linear 0.5 --angular 0
python modbus_ctrl.py --port COM16 status
python modbus_ctrl.py --port COM16 stop
```

执行完立即退出，适合批处理/自动化。`--port` 默认 COM16，`--baud` 默认 115200，`--slave` 默认 0x01。

## 💻 开发环境搭建

### 必备工具
1.  **GCC 交叉编译链**：`arm-gnu-toolchain-15.3.rel2-mingw-w64-x86_64-arm-none-eabi` (极其严格，代码必须规范)
2.  **构建工具**：CMake (推荐 3.27+) 与 Ninja
3.  **调试器**：OpenOCD + 正点原子 DAP / ST-Link
4.  **IDE**：VS Code (配合 CMake Tools 与 Cortex-Debug 插件)
5.  **Python**：3.8+（用于 `modbus_ctrl.py` 与 OTA 脚本），需 `pip install pyserial`

### 编译方法
进入对应的工程目录（`app` 或 `boot`），打开终端：

```bash
# 1. 生成构建文件 (自动读取 CMakePresets.json 中的编译器路径)
cmake --preset gcc-arm

# 2. 编译项目
cmake --build build
```

编译结束后，终端会自动打印出极简的 Memory region 占用表。

### 烧录与调试
在 VS Code 中按下 F5，或选择左侧"运行和调试"面板中的 Debug APP 或 Debug BOOT。配置会自动调用 OpenOCD 进行烧录。

OTA 固件下发可使用仓库根目录的 `test_ota.py`（基于 YModem）。

## 🚀 开发进度记录

☑ 搭建基于 CMake + VS Code 的现代双工程编译链 (GCC 15.3)
☑ 完成内部 Flash 驱动与外部 SPI Flash (W25Q128) 的跨平台抽象层
☑ 完成 OTA 标志区的读写管理模块
☑ 实现 Bootloader 的搬运、重试计数与跳转逻辑
☑ 实现 APP 端的固件接收缓存到外部 Flash 机制
☑ 实现 RS485 (YModem) OTA 固件传输协议
☑ 打通 CANopen 链路：FDCAN 自动波特率 + DSP402 状态机 + Mode -3 速度闭环
☑ 实现差速运动学 + 外环 PID + 梯形加减速
☑ 实现过零死区保护（防 0 附近抖动换向）
☑ 实现 Modbus RTU 从站（0x03/0x06/0x10），寄存器映射到电机控制
☑ 实现 USART1 文本交互调试指令（v/s/d/h）
☑ 提供 Python 上位机 modbus_ctrl.py（交互 REPL + 脚本化双模式）
☑ OTA 与 Modbus RTU 协议隔离，共用 RS485 互不干扰
□ 联调双电机（关闭单节点测试模式，接第二台电机）
□ 联调完整 OTA 闭环与回滚测试
□ 实车 PID 参数调优
