/* USER CODE BEGIN Header */
/**
 * @file    stm32l4xx_it.c
 * @brief   Interrupt Service Routines
 * @note    所有 HAL 句柄已下沉到 MCAL 层
 *          ISR 通过 MCAL 提供的 getter 函数获取句柄
 *
 * @attention
 * Copyright (c) 2026
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32l4xx_it.h"

/* ========== MCAL Getter 声明（替代原 extern 全局句柄） ========== */
#include "mcal_dma.h"      /* mcal_dma_get_handle_adc1 */
#include "mcal_dac.h"      /* mcal_dac_get_dma_handle    */
#include "mcal_adc.h"      /* mcal_adc_get_handle1/2   */
#include "mcal_timer.h"    /* mcal_timer_get_handle1/2 */
#include "mcal_uart.h"     /* mcal_uart_get_handle1    */

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/* ========== Cortex-M4 异常处理（保留原样） ========== */
void NMI_Handler(void)
{
    while (1) { }
}

void HardFault_Handler(void)
{
    while (1) { }
}

void MemManage_Handler(void)
{
    while (1) { }
}

void BusFault_Handler(void)
{
    while (1) { }
}

void UsageFault_Handler(void)
{
    while (1) { }
}

void DebugMon_Handler(void) { }

/* ========== 外设中断处理 ========== */

/* DMA1 channel1：ADC1 DMA */
void DMA1_Channel1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(mcal_dma_get_handle_adc1());
}

/* DAC1_CH1 波形输出 DMA（mcal_dac 内部句柄，循环搬运正弦表） */
void DMA1_Channel3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(mcal_dac_get_dma_handle());
}

/* ADC1 & ADC2 */
void ADC1_2_IRQHandler(void)
{
    HAL_ADC_IRQHandler(mcal_adc_get_handle1());
    HAL_ADC_IRQHandler(mcal_adc_get_handle2());
}

/* TIM1 输入捕获 */
void TIM1_CC_IRQHandler(void)
{
    HAL_TIM_IRQHandler(mcal_timer_get_handle1());
}

/* TIM2 */
void TIM2_IRQHandler(void)
{
    HAL_TIM_IRQHandler(mcal_timer_get_handle2());
}

/* TIM3 */
void TIM3_IRQHandler(void)
{
    HAL_TIM_IRQHandler(mcal_timer_get_handle3());
}

/* USART1 */
void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(mcal_uart_get_handle1());
}

/* TIM7：HAL 时间基。stm32l4xx_hal_timebase_tim.c 覆盖 HAL_InitTick 使用 TIM7
 * （SysTick 已让给 FreeRTOS），并使能 TIM7_IRQn。此处必须定义 ISR，
 * 否则落入启动文件默认 B . 死循环，首个 TIM7 中断即挂死、uwTick 不增。 */
extern TIM_HandleTypeDef htim7;
void TIM7_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim7);
}
