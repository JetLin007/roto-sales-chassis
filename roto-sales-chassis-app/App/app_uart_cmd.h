#ifndef __APP_UART_CMD_H__
#define __APP_UART_CMD_H__

#include <stdint.h>

/*
 * 简易调试串口指令接口 (USART1, 115200 8N1)
 *
 * 支持的文本指令 (以回车/换行结束):
 *   v <linear> <angular>   设置目标: 线速度 m/s, 角速度 rad/s
 *                          例: v 0.5 0   (直行 0.5m/s)
 *                              v 0 1.0   (原地左转 1rad/s)
 *                              v -0.3 0  (后退 0.3m/s)
 *   s                      急停 (立即零速)
 *   d                      打印当前目标/实际速度
 *   h 或 ?                 显示帮助
 *
 * 设计: USART1 单字节 RX 中断 -> 入环形行缓冲 -> 任务轮询解析执行
 *       中断内只做内存搬运, 不调用 printf / FreeRTOS API
 */

/* 启动 USART1 单字节接收中断 (在 defaultTask 初始化阶段调用) */
void App_UartCmd_Init(void);

/* HAL RX 完成回调入口 (由 port_uart.c 的 HAL_UART_RxCpltCallback 调用)
 * 内部会重新装载 HAL_UART_Receive_IT, 保证连续接收 */
void App_UartCmd_OnRxCplt(void);

/* HAL 错误回调入口 (发生 ORE/FE 等错误后重新装载接收) */
void App_UartCmd_OnError(void);

/* 任务轮询: 解析并执行已收齐的命令行 (在 defaultTask 循环里调用) */
void App_UartCmd_Process(void);

#endif /* __APP_UART_CMD_H__ */
