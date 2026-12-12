/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "app_ota_download.h"
#include "app_ymodem.h"
#include "app_modbus.h"
#include "app_modbus_rtu.h"
#include "port_uart.h"
#include "app_canopen.h"
#include "app_chassis.h"
#include "app_uart_cmd.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId chassisTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void ChassisControlTask(void const * argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 2048);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  if (defaultTaskHandle == NULL) {
      printf("[FATAL] Task creation FAILED!\r\n");
  }

  /* USER CODE BEGIN RTOS_THREADS */
  /* 底盘运动控制任务: 周期运行 PID + 速度规划 + CANopen 下发 */
  osThreadDef(chassisTask, ChassisControlTask, osPriorityAboveNormal, 0, 1024);
  chassisTaskHandle = osThreadCreate(osThread(chassisTask), NULL);
  if (chassisTaskHandle == NULL) {
      printf("[FATAL] Chassis task creation FAILED!\r\n");
  }
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */

  /* 1. 初始状态下，只开启 Modbus 的 DMA 接收，绝对不要开单字节中断 */
  App_Modbus_Start();

  /* 启动 USART1 调试串口指令接收 (独立于 Modbus/RS485) */
  App_UartCmd_Init();

  printf("[APP] Modbus DMA started.\r\n");
  osDelay(1000); 
  printf("[APP] System Ready. Modbus RTU is running.\r\n");

  uint32_t ota_timeout_cnt = 0;  // YModem 超时计数器

  for(;;)
  {
    /* 解析调试串口 (USART1) 收到的文本指令 */
    App_UartCmd_Process();

    if (g_is_ota_mode == 0)
    {
        /* ================== 默认状态：Modbus 模式 ================== */
        uint8_t modbus_rx_buf[256];
        uint16_t rx_len = 0;
        
        // 轮询 Modbus 数据
        if (App_Modbus_GetFrame(modbus_rx_buf, &rx_len)) 
        {
            printf("[DBG] MB frame len=%d:", rx_len);
            for (uint16_t i = 0; i < rx_len && i < 32; i++) {
                printf(" %02X", modbus_rx_buf[i]);
            }
            printf("\r\n");
            if (rx_len >= 2)
            {
                // 检查是否是 OTA 升级指令
                if (modbus_rx_buf[1] == 0x41) 
                {
                    printf("[APP] OTA command received, suspend Modbus, ready for YModem...\r\n");
                    
                    // 1. 彻底停止 Modbus 的 DMA 接收
                    App_Modbus_Stop();
                    
                    // 🌟 2. 强制复位 USART3 硬件，彻底清空错误标志，解决 DMA 和 IT 冲突
                    Port_UART_Reset();
                    
                    // 3. 切换为 OTA 模式 (让 IDLE 回调把整帧交给 YModem)
                    g_is_ota_mode = 1;
                    
                    // 4. 先准备接收，再发送 'C'，避免上位机首帧到达时漏收
                    App_OTA_Download_Init();
                    App_YModem_StartDMA();
                    App_YModem_Init();
                    
                    // 5. 复位超时计数
                    ota_timeout_cnt = 0;
                } 
                else 
                {
                    /* 普通 Modbus RTU 指令: 解析寄存器读写并应答 (电机控制) */
                    App_ModbusRTU_HandleFrame(modbus_rx_buf, rx_len);
                }
            }
        }

        /* 打印 USART3 (Modbus) 错误自动恢复事件 (若有). ISR 里置位, 这里读后清. */
        {
            uint32_t mb_err = 0, mb_rec = 0;
            if (Port_UART_ConsumeMbErr(&mb_err, &mb_rec)) {
                printf("[DBG] MB USART3 error recovered: err=0x%08lX recover_cnt=%lu\r\n",
                       (unsigned long)mb_err, (unsigned long)mb_rec);
            }
        }
    }
    else
    {
        /* ================== 临时状态：YModem 模式 ================== */
        App_YModem_Process();   // 任务上下文处理 YModem 协议 (发送 ACK/NAK)
        ota_timeout_cnt++;
        if (ota_timeout_cnt > 3000) // 30秒超时
        {
            printf("[APP] YModem timeout! Restore Modbus.\r\n");
            
            // 1. 彻底停车 YModem 的 DMA 接收，防止与 Modbus 缓冲冲突
            Port_UART_RS485_DeInit();
            App_Modbus_Stop();
            g_is_ota_mode = 0;
            
            // 2. 重新开启 Modbus 的 DMA
            App_Modbus_Start();
        }
    }
    
    osDelay(10); // 让出 CPU
  }
  
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/**
  * @brief  底盘运动控制任务
  *         - 初始化 CANopen (FDCAN + 伺服使能)
  *         - 周期运行底盘控制循环 (PID + 速度规划 + 速度下发)
  */
void ChassisControlTask(void const * argument)
{
    (void)argument;

    /* 等待系统稳定 */
    osDelay(200);

#if CAN_SNIFFER_MODE
    /* 嗅探模式: 只初始化 FDCAN 并循环打印总线上的所有帧, 不启动电机控制 */
    App_CANopen_Init();
    printf("[SNIFFER] chassisTask: sniffer running. Power-cycle drive / send frames.\r\n");
    for (;;) {
        App_Sniffer_PrintPending();
        osDelay(20);
    }
#else
    /* 初始化底盘 (PID 参数等) */
    App_Chassis_Init();

    /* 启动 CANopen: FDCAN + 伺服使能为速度模式 */
    if (App_CANopen_Start() != 0) {
        printf("[CHASSIS] CANopen start failed, retrying...\r\n");
    }

    printf("[CHASSIS] Control task started (period=%dms)\r\n", CHASSIS_CTRL_PERIOD_MS);

#if CANOPEN_SINGLE_NODE_TEST
    /* 单节点测试: 低速前进验证电机运行 (线速度 0.1 m/s, 角速度 0) */
    App_Chassis_SetTarget(0.1f, 0.0f);
#else
    /* 双电机: 原地不动 */
    App_Chassis_SetTarget(0.0f, 0.0f);
#endif

    for (;;)
    {
        /* 运行一次控制循环 */
        App_Chassis_ControlLoop();

        osDelay(CHASSIS_CTRL_PERIOD_MS);
    }
#endif /* CAN_SNIFFER_MODE */
}

/* USER CODE END Application */
