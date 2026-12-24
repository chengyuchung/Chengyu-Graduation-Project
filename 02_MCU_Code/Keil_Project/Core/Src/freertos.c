/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mcal_uart.h"    /* 栈溢出钩子无锁直写（handler 模式禁用含互斥量的 bsw_log） */
#include "mcal_clock.h"   /* mcal_iwdg_refresh（idle hook 喂狗） */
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

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
    (void)xTask;
    /* 栈溢出致命：关中断防进一步调度/破坏，轮询串口直写后复位（井下无人值守节点求可恢复）。
     * 钩子由 vTaskSwitchContext（PendSV，handler 模式）在 MSP 主栈上调用，不在溢出任务栈上。
     * 为什么不用 bsw_log：其内含 osMutexWait 阻塞 API，handler 模式调用违反 FreeRTOS 契约；
     * 且关中断后 tick 冻结、20ms 超时永不到期，互斥量被占用时会在 handler 内死等。
     * mcal_uart_puts 为纯轮询直写：无锁、无 tick 依赖；若 UART 正忙则发送失败，
     * 不影响随后立即复位（IWDG 为最终兜底）。 */
    taskDISABLE_INTERRUPTS();
    /* 每次发送均有有限超时；尽力输出后立即复位，日志失败不得阻断 fatal 出口。 */
    (void)mcal_uart_puts(UART_ID_DEBUG, "FATAL: stack overflow in task '");
    (void)mcal_uart_puts(UART_ID_DEBUG, (const char *)pcTaskName);
    (void)mcal_uart_puts(UART_ID_DEBUG, "'\r\n");
    NVIC_SystemReset();
}

void vApplicationIdleHook(void)
{
    /* idle 运行 = 三任务均阻塞让出 = 系统正常。在此喂狗：
     * 任何关中断死循环（HardFault/Error_Handler/configASSERT）或饿死 idle 的忙等
     * 都会使 idle 不再运行 → 停止喂狗 → IWDG ~2s 超时复位。
     * tickless 睡前本钩子已执行，单次 WFI 睡眠 ≤~10ms << 超时，不会误复位。 */
    mcal_iwdg_refresh();
}
/* USER CODE END 4 */

/* USER CODE BEGIN PREPOSTSLEEP */
__weak void PreSleepProcessing(uint32_t ulExpectedIdleTime)
{
/* place for user code */
}

__weak void PostSleepProcessing(uint32_t ulExpectedIdleTime)
{
/* place for user code */
}
/* USER CODE END PREPOSTSLEEP */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
