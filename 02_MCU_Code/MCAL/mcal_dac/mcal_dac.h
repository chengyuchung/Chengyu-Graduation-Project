/**
 * @file    mcal_dac.h
 * @brief   DAC 正弦波输出驱动 - MCAL 层
 * @note    用 STM32L476 内置 DAC 替代外置 AD9833 DDS：
 *            DAC1_OUT1 (PA4) + TIM4 TRGO(UPDATE) 触发 + DMA1_Channel3 循环
 *            搬运 100 点正弦表 → 连续正弦波。
 *
 * 输出频率 = TIM4 更新率 / MCAL_DAC_SINE_POINTS（每周期 100 个采样点）。
 * TIM4 时钟 = MCAL_DAC_TIM_CLK_HZ（80MHz，APB1 不分频），按目标频率动态选预分频：
 *   - 更新计数 round(800000/f) <= 65536 时：PSC=0
 *   - 否则（低频段）：PSC=MCAL_DAC_PSC_LOW_FREQ（计数时钟 10MHz）
 *
 * 本驱动不预设协议频率范围：只校验硬件可合成性（freq_dhz>0 且 ARR 不溢出）。
 * 实际输出频点由 APP 层频点表 app_msg_freq 统一管理。
 *
 * 运行中改频：ARR 预装载 + PSC 天然缓冲，写寄存器后下一个更新事件生效，
 * 无毛刺、无需重启 DMA。
 *
 * @dependency  HAL_DAC, HAL_TIM, HAL_DMA
 */

#ifndef MCAL_DAC_H
#define MCAL_DAC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ========== 硬件参数（决定可合成频率范围，非协议预设） ========== */
#define MCAL_DAC_TIM_CLK_HZ    (80000000U)  /**< TIM4 计数时钟（APB1 不分频） */
#define MCAL_DAC_SINE_POINTS   (100U)       /**< 每周期正弦采样点数 */
#define MCAL_DAC_PSC_LOW_FREQ  (7U)         /**< 低频段预分频（计数时钟 = TIM_CLK/8） */

/* ========== 全系统统一频率单位：0.1Hz（deci-Hz） ========== */
#define MCAL_DAC_FREQ_DECI_PER_HZ   (10U)   /**< 全系统统一频率单位 0.1Hz（deci-Hz），频率值=Hz×10
                                             *   （2Hz=20，100Hz=1000）。MCAL 为最低公共依赖层，
                                             *   BSW/APP 均由此推导，禁止再写整数 Hz 字面量表示频率。 */

/* ========== 返回码 ========== */
typedef enum {
    MCAL_DAC_OK          =  0,
    MCAL_DAC_ERR_INVALID = -1,   /**< 参数越界 / 未初始化 */
    MCAL_DAC_ERR_HW      = -2,   /**< HAL 启动 / 停止失败 */
    MCAL_DAC_ERR_BUSY    = -3    /**< 状态冲突（保留） */
} mcal_dac_ret_t;

/* ========== 函数声明 ========== */

/**
 * @brief   初始化 DAC1_CH1 + TIM4 + DMA（不启动输出）
 * @note    默认配置 100Hz 正弦参数但保持停止；须先于 bsw_dac_wave_init 调用。
 *          失败会调用 Error_Handler()。
 */
mcal_dac_ret_t mcal_dac_init(void);

/**
 * @brief   设置正弦输出频率（运行 / 停止状态均可调用）
 * @param   freq_dhz  目标频率（0.1Hz 单位，值=Hz×10），>0 且硬件可合成；
 *                    不预设协议范围，仅校验硬件可合成性；协议频点范围由 app_msg_freq 管理
 * @retval  MCAL_DAC_OK / MCAL_DAC_ERR_INVALID
 * @note    停止状态下写入会立即装载到影子寄存器；运行状态下下一个更新事件生效。
 */
mcal_dac_ret_t mcal_dac_sine_set_freq(uint32_t freq_dhz);

/**
 * @brief   启动正弦输出（DMA 循环 + TIM4 计数）
 * @retval  MCAL_DAC_OK / MCAL_DAC_ERR_INVALID / MCAL_DAC_ERR_HW
 * @note    幂等：已在运行直接返回 OK。
 */
mcal_dac_ret_t mcal_dac_sine_start(void);

/**
 * @brief   停止正弦输出（先停 TIM4 再停 DMA）
 * @retval  MCAL_DAC_OK / MCAL_DAC_ERR_INVALID
 * @note    幂等：已停止直接返回 OK。
 */
mcal_dac_ret_t mcal_dac_sine_stop(void);

/**
 * @brief   查询当前是否正在输出
 * @retval  1=运行  0=停止
 */
uint8_t mcal_dac_is_running(void);

/* ========== Getter（给 stm32l4xx_it.c 用） ========== */
DMA_HandleTypeDef *mcal_dac_get_dma_handle(void);

#ifdef __cplusplus
}
#endif

#endif /* MCAL_DAC_H */
