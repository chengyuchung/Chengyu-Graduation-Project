/**
 * @file    bsw_dac_wave.h
 * @brief   DAC 波形发生器 - BSW 层（AD9833 兼容门面）
 *
 * @note    用 STM32L476 内置 DAC（mcal_dac）替代外置 AD9833 DDS。
 *          对上层保持与原 bsw_ad9833 一致的调用语义：
 *            - 双频率槽 REG_0 / REG_1（对应 BFSK 的 f0 / f1）
 *            - set_freq 装载频率槽，select 切换当前输出槽
 *            - sleep(true/false) 停止 / 唤醒输出
 *          因此 bsw_bfsk_mod / app_scan / app_scan_listen 的调用顺序无需改变。
 *
 * 与 AD9833 的行为差异（对上层透明）：
 *   - 频率槽未装载（0）时 select/sleep(false) 不启动硬件，返回 OK；
 *   - 运行中切频由 TIM4 预装载寄存器在下一更新事件生效，无相位毛刺。
 *
 * @dependency  mcal_dac
 *
 * @usage
 *   bsw_dac_wave_init();
 *   bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_0, 20);   // 2Hz（0.1Hz 单位）
 *   bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_1, 40);   // 4Hz（0.1Hz 单位）
 *   bsw_dac_wave_sleep(false);                 // 唤醒输出
 *   bsw_dac_wave_select(BSW_DAC_WAVE_REG_0);   // BFSK 切频
 */

#ifndef BSW_DAC_WAVE_H
#define BSW_DAC_WAVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ========== 频率槽选择（对应 BFSK f0 / f1） ========== */
typedef enum {
    BSW_DAC_WAVE_REG_0 = 0,   /* 频率槽 0（bit=0 / f0） */
    BSW_DAC_WAVE_REG_1 = 1,   /* 频率槽 1（bit=1 / f1） */
} bsw_dac_wave_reg_t;

/* ========== 返回码 ========== */
typedef enum {
    BSW_DAC_WAVE_OK        =  0,
    BSW_DAC_WAVE_ERR_PARAM = -1,   /* 参数越界 / 未初始化 */
    BSW_DAC_WAVE_ERR_HW    = -2,   /* 底层 DAC 硬件错误 */
} bsw_dac_wave_ret_t;

/* ========== 函数声明 ========== */

/**
 * @brief   初始化波形发生器（内部调用 mcal_dac_init，不启动输出）
 * @retval  BSW_DAC_WAVE_OK / BSW_DAC_WAVE_ERR_HW
 * @note    幂等；须在 mcal_init_all 之后调用。
 */
bsw_dac_wave_ret_t bsw_dac_wave_init(void);

/**
 * @brief   装载某个频率槽
 * @param   reg      BSW_DAC_WAVE_REG_0 / REG_1
 * @param   freq_dhz  目标频率（0.1Hz 单位，值=Hz×10），须在 mcal_dac 支持范围内，0 非法
 * @retval  BSW_DAC_WAVE_OK / ERR_PARAM / ERR_HW
 * @note    若当前 awake 且 reg 为活动槽，立即应用到硬件。
 */
bsw_dac_wave_ret_t bsw_dac_wave_set_freq(bsw_dac_wave_reg_t reg, uint32_t freq_dhz);

/**
 * @brief   切换当前输出使用的频率槽（BFSK 调制核心调用）
 * @param   reg  BSW_DAC_WAVE_REG_0 / REG_1
 * @retval  BSW_DAC_WAVE_OK / ERR_PARAM / ERR_HW
 * @note    awake 状态下立即切频；该槽未装载频率时不启动硬件。
 */
bsw_dac_wave_ret_t bsw_dac_wave_select(bsw_dac_wave_reg_t reg);

/**
 * @brief   停止 / 唤醒输出
 * @param   sleep  1=停止输出（低功耗）；0=唤醒（按活动槽频率输出）
 * @retval  BSW_DAC_WAVE_OK / ERR_PARAM / ERR_HW
 */
bsw_dac_wave_ret_t bsw_dac_wave_sleep(uint8_t sleep);

/**
 * @brief   自检：是否已初始化
 * @retval  1=就绪  0=未初始化
 */
uint8_t bsw_dac_wave_is_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* BSW_DAC_WAVE_H */
