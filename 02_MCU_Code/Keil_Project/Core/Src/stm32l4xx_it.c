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
    /* Flash 双比特 ECC 错误（ECCD）硬连线到 NMI，是本工程唯一启用的 NMI 源
     * （系统时钟用 HSI、未启用 CSS）。原 while(1) 会使设备永久挂死：启动阶段
     * app_init_all 首次直读 Flash 配置页早于 mcal_iwdg_init，挂死时连看门狗
     * 复位都尚未就绪。改为按出错地址分类恢复：
     *  - 配置数据页（Bank2 末页 0x0807F800~0x0807FFFF，512KB VET6）：双比特 ECC 不阻断总线，
     *    该次数据读以垃圾值完成并触发 NMI；清标志后 return 让上层继续，
     *    magic/合理性/版本校验拒收垃圾并回退默认配置，避免"复位→再读→再 NMI"
     *    的 boot loop，设备仍正常启动并可经握手/串口重建配置。
     *  - 其他地址（代码区取指等）：return 会重新取指执行不可信指令或反复 NMI，
     *    直接系统复位；瞬时错误复位后恢复，持久代码损坏属固件级故障须重刷。 */
    uint32_t eccr = FLASH->ECCR;

    if ((eccr & FLASH_ECCR_ECCD) != 0U)
    {
        /* 出错绝对地址 = Bank 基址 + Bank 内字节偏移 ADDR_ECC[18:0] */
        uint32_t bank_base = ((eccr & FLASH_ECCR_BK_ECC) != 0U)
                             ? 0x08040000U : 0x08000000U;
        uint32_t fail_addr = bank_base + (eccr & FLASH_ECCR_ADDR_ECC);

        /* 写 1 清 ECCD（w1c）；其余位写 0 无副作用（ECCC 同 w1c，ECCIE 本就关闭） */
        FLASH->ECCR = FLASH_ECCR_ECCD;

        /* 仅配置数据页（非系统 Flash）允许 return 降级，靠上层校验拒收垃圾 */
        if (((eccr & FLASH_ECCR_SYSF_ECC) == 0U)
            && (fail_addr >= 0x0807F800U) && (fail_addr <= 0x0807FFFFU))
        {
            return;
        }

        NVIC_SystemReset();
    }

    /* 非预期 NMI 不得依赖尚未启动的 IWDG；不在异常上下文打印或操作外设。 */
    NVIC_SystemReset();
}

/* 致命 fault：启动期 IWDG 未起，死循环永久挂死；立即复位重试。
 * 不在 fault 上下文打印（栈可能已损坏，二次风险）；运行期另有 IWDG 兜底。 */
void HardFault_Handler(void)
{
    NVIC_SystemReset();
}

void MemManage_Handler(void)
{
    NVIC_SystemReset();
}

void BusFault_Handler(void)
{
    NVIC_SystemReset();
}

void UsageFault_Handler(void)
{
    NVIC_SystemReset();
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
