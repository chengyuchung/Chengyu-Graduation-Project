/**
 * @file    mcal_dac.c
 * @brief   DAC 正弦波输出驱动 - MCAL 层实现
 *
 * 硬件链路：
 *   TIM4 更新事件(TRGO) → DAC1_CH1 触发 → DMA1_Channel3 请求
 *   → 循环搬运 s_sine_table[100] → DAC_DHR12R1 → PA4 模拟输出
 *
 * 资源占用（与现有外设无冲突）：
 *   - DAC1_OUT1 = PA4（空闲引脚）
 *   - TIM4（空闲；TIM1=输入捕获 / TIM2=1ms / TIM6=ADC 触发 / TIM7=HAL 时基）
 *   - DMA1_Channel3 + DMA_REQUEST_6（ADC1 占 DMA1_Channel1/REQUEST_0）
 *
 * 频率合成：输出频率 = TIM4 更新率 / 100。TIM4CLK = 80MHz。
 */

#include "mcal_dac.h"

extern void Error_Handler(void);

/* ========== 100 点正弦表（12bit 右对齐，2048 + 2047*sin(2πk/100)） ========== */
static const uint16_t s_sine_table[100] = {
    2048, 2177, 2305, 2432, 2557, 2681, 2802, 2920, 3034, 3145,
    3251, 3353, 3449, 3540, 3625, 3704, 3776, 3842, 3900, 3951,
    3995, 4031, 4059, 4079, 4091, 4095, 4091, 4079, 4059, 4031,
    3995, 3951, 3900, 3842, 3776, 3704, 3625, 3540, 3449, 3353,
    3251, 3145, 3034, 2920, 2802, 2681, 2557, 2432, 2305, 2177,
    2048, 1919, 1791, 1664, 1539, 1415, 1294, 1176, 1062,  951,
     845,  743,  647,  556,  471,  392,  320,  254,  196,  145,
     101,   65,   37,   17,    5,    1,    5,   17,   37,   65,
     101,  145,  196,  254,  320,  392,  471,  556,  647,  743,
     845,  951, 1062, 1176, 1294, 1415, 1539, 1664, 1791, 1919
};



/* ========== 内部句柄与状态 ========== */
static DAC_HandleTypeDef s_hdac;
static TIM_HandleTypeDef s_htim4;
static DMA_HandleTypeDef s_hdma_dac1;
static uint8_t s_inited  = 0;
static uint8_t s_running = 0;

/* ========== HAL DAC MSP 初始化重写（PA4 模拟 + DAC1 时钟） ========== */
void HAL_DAC_MspInit(DAC_HandleTypeDef *hdac)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if (hdac == &s_hdac) {
        __HAL_RCC_DAC1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        /* PA4 = DAC1_OUT1 */
        GPIO_InitStruct.Pin  = GPIO_PIN_4;
        GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    }
}

/* ================================================================ */
/*                           公共接口实现                              */
/* ================================================================ */
mcal_dac_ret_t mcal_dac_init(void)
{
    if (s_inited) {
        return MCAL_DAC_OK;   /* 幂等 */
    }

    TIM_MasterConfigTypeDef sMasterConfig = {0};
    DAC_ChannelConfTypeDef  sConfig       = {0};

    /* 1. DMA1_Channel3：内存 → DAC_DHR12R1，半字循环搬运 */
    __HAL_RCC_DMA1_CLK_ENABLE();
    s_hdma_dac1.Instance                 = DMA1_Channel3;
    s_hdma_dac1.Init.Request             = DMA_REQUEST_6;     /* DAC1_CH1 */
    s_hdma_dac1.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    s_hdma_dac1.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_hdma_dac1.Init.MemInc              = DMA_MINC_ENABLE;
    s_hdma_dac1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    s_hdma_dac1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    s_hdma_dac1.Init.Mode                = DMA_CIRCULAR;
    s_hdma_dac1.Init.Priority            = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&s_hdma_dac1) != HAL_OK) {
        Error_Handler();
    }
    HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);

    /* 2. DAC1 初始化（HAL_DAC_Init 内部调用 HAL_DAC_MspInit 配 PA4） */
    s_hdac.Instance = DAC1;
    if (HAL_DAC_Init(&s_hdac) != HAL_OK) {
        Error_Handler();
    }

    /* 3. DAC1_CH1：TIM4 TRGO 触发 + 输出缓冲使能 */
    sConfig.DAC_Trigger      = DAC_TRIGGER_T4_TRGO;
    sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
    if (HAL_DAC_ConfigChannel(&s_hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    /* 4. 把 DMA 句柄链接到 DAC（HAL_DAC_Start_DMA 使用 DMA_Handle1） */
    __HAL_LINKDMA(&s_hdac, DMA_Handle1, s_hdma_dac1);

    /* 5. TIM4：默认 100Hz（PSC=0，ARR=7999 → 80MHz/8000 = 10kHz 更新率 /100 = 100Hz）
     *    TRGO = UPDATE，ARR 预装载使能（运行中改频下一更新事件生效，无毛刺） */
    s_htim4.Instance               = TIM4;
    s_htim4.Init.Prescaler         = 0;
    s_htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim4.Init.Period            = 7999;
    s_htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&s_htim4) != HAL_OK) {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&s_htim4, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }

    s_inited  = 1;
    s_running = 0;   /* 初始化不启动输出 */
    return MCAL_DAC_OK;
}

mcal_dac_ret_t mcal_dac_sine_set_freq(uint32_t freq_dhz)
{
    if (!s_inited || freq_dhz == 0U) {
        return MCAL_DAC_ERR_INVALID;
    }

    /* 更新率 = SINE_POINTS * freq_dhz / 10（freq_dhz 为 0.1Hz 单位）。
     * 先试 TIM_CLK 直分频（PSC=0）：
     * ARR+1 = round(TIM_CLK/SINE_POINTS*10/freq_dhz)，超出 16bit 则改用低频预分频。
     * base*10 = 8e6，uint32 内安全。
     * 不预设协议范围，仅校验硬件可合成性（ARR 不溢出）。 */
    uint32_t base      = MCAL_DAC_TIM_CLK_HZ / MCAL_DAC_SINE_POINTS;
    uint32_t arr_plus1 = (base * MCAL_DAC_FREQ_DECI_PER_HZ + freq_dhz / 2U) / freq_dhz;
    uint32_t psc;
    if (arr_plus1 <= 65536U) {
        psc = 0U;
    } else {
        psc       = MCAL_DAC_PSC_LOW_FREQ;
        base      = MCAL_DAC_TIM_CLK_HZ / (MCAL_DAC_PSC_LOW_FREQ + 1U) / MCAL_DAC_SINE_POINTS;
        arr_plus1 = (base * MCAL_DAC_FREQ_DECI_PER_HZ + freq_dhz / 2U) / freq_dhz;
        if (arr_plus1 == 0U || arr_plus1 > 65536U) {
            return MCAL_DAC_ERR_INVALID;   /* 低于硬件可合成下限 */
        }
    }

    __HAL_TIM_SET_PRESCALER(&s_htim4, psc);
    __HAL_TIM_SET_AUTORELOAD(&s_htim4, arr_plus1 - 1U);

    if (!s_running) {
        /* 停止态：产生一次更新事件把 PSC/ARR 预装载值载入影子寄存器，
         * 保证下次启动第一个周期就是目标频率（DAC 此时未使能，TRGO 无副作用） */
        /* 本 HAL 裁剪版未提供 __HAL_TIM_GENERATE_EVENT 宏，直接写 EGR.UG 等效：
         * 置 UG 位重新初始化计数器并产生更新事件，载入 PSC/ARR 影子寄存器 */
        s_htim4.Instance->EGR = TIM_EVENTSOURCE_UPDATE;
        __HAL_TIM_CLEAR_FLAG(&s_htim4, TIM_FLAG_UPDATE);
    }
    /* 运行态：不产生事件，新值在下一个更新事件自然生效，输出无毛刺 */

    return MCAL_DAC_OK;
}

mcal_dac_ret_t mcal_dac_sine_start(void)
{
    if (!s_inited) {
        return MCAL_DAC_ERR_INVALID;
    }
    if (s_running) {
        return MCAL_DAC_OK;   /* 幂等 */
    }

    /* 先就绪 DMA + DAC，再启动 TIM4 触发源 */
    if (HAL_DAC_Start_DMA(&s_hdac, DAC_CHANNEL_1,
                          (uint32_t *)s_sine_table, MCAL_DAC_SINE_POINTS,
                          DAC_ALIGN_12B_R) != HAL_OK) {
        return MCAL_DAC_ERR_HW;
    }
    if (HAL_TIM_Base_Start(&s_htim4) != HAL_OK) {
        HAL_DAC_Stop_DMA(&s_hdac, DAC_CHANNEL_1);
        return MCAL_DAC_ERR_HW;
    }

    s_running = 1;
    return MCAL_DAC_OK;
}

mcal_dac_ret_t mcal_dac_sine_stop(void)
{
    if (!s_inited) {
        return MCAL_DAC_ERR_INVALID;
    }
    if (!s_running) {
        return MCAL_DAC_OK;   /* 幂等 */
    }

    /* 先停触发源再停 DMA，避免最后一次触发搬运到已关闭的通道 */
    HAL_TIM_Base_Stop(&s_htim4);
    HAL_DAC_Stop_DMA(&s_hdac, DAC_CHANNEL_1);
    s_running = 0;
    return MCAL_DAC_OK;
}

uint8_t mcal_dac_is_running(void)
{
    return s_running;
}

/* ========== Getter 实现 ========== */
DMA_HandleTypeDef *mcal_dac_get_dma_handle(void)
{
    return &s_hdma_dac1;
}
