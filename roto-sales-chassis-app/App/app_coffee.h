#ifndef __APP_COFFEE_H__
#define __APP_COFFEE_H__

#include <stdint.h>

/* ============================================================================
 * 咖啡机 RS232 串口协议应用层 (USART2: PD5-TX / PD6-RX, 115200 8N1)
 *
 * 角色 (编译宏切换, 二选一):
 *   COFFEE_ROLE_MACHINE = 0 : 本板扮演“点单系统”(发起方), 主动发指令、解析回复
 *   COFFEE_ROLE_MACHINE = 1 : 本板扮演“咖啡机”(应答方/模拟器), 收指令、回回复
 * ==========================================================================*/
#ifndef COFFEE_ROLE_MACHINE
#define COFFEE_ROLE_MACHINE   0
#endif

/* 本机机器号 (模拟咖啡机时上送, 5 位) */
#ifndef COFFEE_MACHINE_NUM
#define COFFEE_MACHINE_NUM    "00000"
#endif

/* 点单系统角色: 心跳间隔(ms) 与 断连判定(ms) */
#define COFFEE_HEARTBEAT_MS       5000U
#define COFFEE_HEARTBEAT_LOST_MS  15000U

/* 初始化 USART2 + 启动 DMA 空闲接收 (在调度器启动后或任务中调用) */
void App_Coffee_Init(void);
void App_Coffee_Start(void);
void App_Coffee_Stop(void);

/* 周期调用 (10ms 级): 处理接收帧、心跳、模拟制作流程 */
void App_Coffee_Process(void);

/* 由 HAL 空闲接收回调调用, size 为本次收到的字节数 */
void App_Coffee_RxEvent(uint16_t size);

/* 由 HAL 错误回调调用: 重新武装 USART2 接收 */
void App_Coffee_OnError(void);

/* ---- 调试命令行: USART1 单字节输入 (由 UART 接收回调调用) ---- */
void App_Coffee_ShellPutChar(char c);

/* ---- 点单系统角色的发送 API ---- */
void App_Coffee_SendHeartBeat(void);
void App_Coffee_SendMachineStatusQuery(void);
void App_Coffee_SendCanisterListQuery(void);
void App_Coffee_SendProductListQuery(void);
void App_Coffee_SendMake(const char *product_id, const char *order_id);
void App_Coffee_SendQueryOrder(const char *order_id);

#endif /* __APP_COFFEE_H__ */
