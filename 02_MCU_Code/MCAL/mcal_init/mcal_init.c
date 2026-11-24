/**
 * @file    mcal_init.c
 * @brief   MCAL 层初始化聚合实现
 *
 * 将原 app_main_init() 中的 MCAL 外设初始化收敛到本层，
 * 消除 APP 层对 MCAL 的跨层编排。顺序与参数必须保持原样。
 */

#include "mcal_init.h"

#include "mcal_clock.h"
#include "mcal_gpio.h"
#include "mcal_uart.h"
#include "mcal_dma.h"
#include "mcal_timer.h"
#include "mcal_adc.h"
#include "mcal_dac.h"
#include "mcal_i2c.h"

void mcal_init_all(void)
{
    mcal_clock_init();                       /* 1. 系统时钟先起来 */
    mcal_gpio_init();                        /* 2. GPIO（无依赖） */
    mcal_uart_init(UART_ID_DEBUG, 115200);   /* 3. 调试串口先就绪，方便后续日志 */

    mcal_dma_init();                         /* 4. DMA（ADC 需要） */
    mcal_timer_init();                       /* 5. TIM1/2/6（ADC 触发需要 TIM6） */
    mcal_adc_init();                         /* 6. ADC1+ADC2（依赖 DMA + TIM6） */

    (void)mcal_dac_init();                   /* 7. DAC1+TIM4+DMA（调制波形，替代 AD9833） */
    mcal_i2c_init(I2C_ID_1);                 /* 8. I2C1（BMP280） */
}

