/**
 * @file    bsw_dac_wave.c
 * @brief   DAC 波形发生器 - BSW 层实现（AD9833 兼容门面）
 *
 * 状态模型（与原 bsw_ad9833 语义对齐）：
 *   - s_slot[2]：两个频率槽，0 表示未装载；
 *   - s_active ：当前输出槽（select 切换）；
 *   - s_awake  ：输出使能（sleep 控制）。
 *
 * 硬件应用规则 _apply()：
 *   - 槽未装载（0）→ 不启动硬件，返回 OK；
 *   - 已装载 → 写频率；若硬件未运行则启动，运行中仅改频（TIM4 预装载，
 *     下一更新事件生效，无毛刺、不重启 DMA）。
 *
 * 调用序兼容：上层 sleep(false) → set_freq → select 的顺序与原 AD9833 一致。
 */

#include "bsw_dac_wave.h"
#include "mcal_dac.h"

/* ========== 内部状态 ========== */
static uint8_t           s_inited = 0;
static uint8_t           s_awake  = 0;
static uint32_t          s_slot[2] = {0, 0};
static bsw_dac_wave_reg_t s_active = BSW_DAC_WAVE_REG_0;

/* ========== 内部：把活动槽频率应用到硬件 ========== */
static bsw_dac_wave_ret_t _apply(bsw_dac_wave_reg_t reg)
{
    if (s_slot[reg] == 0U) {
        return BSW_DAC_WAVE_OK;   /* 该槽未装载频率，不启动硬件 */
    }

    if (mcal_dac_sine_set_freq(s_slot[reg]) != MCAL_DAC_OK) {
        return BSW_DAC_WAVE_ERR_HW;
    }

    if (!mcal_dac_is_running()) {
        if (mcal_dac_sine_start() != MCAL_DAC_OK) {
            return BSW_DAC_WAVE_ERR_HW;
        }
    }
    return BSW_DAC_WAVE_OK;
}

/* ================================================================ */
/*                           公共接口实现                              */
/* ================================================================ */
bsw_dac_wave_ret_t bsw_dac_wave_init(void)
{
    if (s_inited) {
        return BSW_DAC_WAVE_OK;   /* 幂等 */
    }

    if (mcal_dac_init() != MCAL_DAC_OK) {
        return BSW_DAC_WAVE_ERR_HW;
    }

    s_slot[0] = 0U;
    s_slot[1] = 0U;
    s_active  = BSW_DAC_WAVE_REG_0;
    s_awake   = 0;   /* 初始化不启动输出，等待上层 sleep(false) 唤醒 */
    s_inited  = 1;
    return BSW_DAC_WAVE_OK;
}

bsw_dac_wave_ret_t bsw_dac_wave_set_freq(bsw_dac_wave_reg_t reg, uint32_t freq_dhz)
{
    if (!s_inited || (reg != BSW_DAC_WAVE_REG_0 && reg != BSW_DAC_WAVE_REG_1)) {
        return BSW_DAC_WAVE_ERR_PARAM;
    }
    if (freq_dhz == 0U) {
        return BSW_DAC_WAVE_ERR_PARAM;   /* 与原 AD9833 一致：0 频率非法 */
    }

    s_slot[reg] = freq_dhz;   /* 频率槽存储 0.1Hz 单位值 */

    /* 仅当 awake 且本槽为活动槽时才立即影响输出（写非活动槽不影响当前波形） */
    if (s_awake && reg == s_active) {
        return _apply(reg);
    }
    return BSW_DAC_WAVE_OK;
}

bsw_dac_wave_ret_t bsw_dac_wave_select(bsw_dac_wave_reg_t reg)
{
    if (!s_inited || (reg != BSW_DAC_WAVE_REG_0 && reg != BSW_DAC_WAVE_REG_1)) {
        return BSW_DAC_WAVE_ERR_PARAM;
    }

    s_active = reg;
    if (s_awake) {
        return _apply(reg);
    }
    return BSW_DAC_WAVE_OK;
}

bsw_dac_wave_ret_t bsw_dac_wave_sleep(uint8_t sleep)
{
    if (!s_inited) {
        return BSW_DAC_WAVE_ERR_PARAM;
    }

    if (sleep) {
        s_awake = 0;
        if (mcal_dac_sine_stop() != MCAL_DAC_OK) {
            return BSW_DAC_WAVE_ERR_HW;
        }
        return BSW_DAC_WAVE_OK;
    }

    s_awake = 1;
    return _apply(s_active);   /* 活动槽未装载时不启动硬件 */
}

uint8_t bsw_dac_wave_is_ready(void)
{
    return s_inited;
}
