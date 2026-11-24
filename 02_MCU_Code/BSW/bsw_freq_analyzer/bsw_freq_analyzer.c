/**
 * @file    bsw_freq_analyzer.c
 * @brief   频率分析模块 - BSW 层实现
 *
 * 实现原理：
 *   使用 Goertzel 算法在时域内高效计算特定频率的能量。
 *   不需要 FFT，计算量小，适合实时嵌入式应用。
 *
 * Goertzel 算法简述：
 *   对于目标频率 f_target，计算过滤后的响应。
 *   通过二阶 IIR 滤波器和最后的功率计算，得到该频率分量的能量。
 *
 * 性能：
 *   - 时间复杂度：O(count×N)（count = 注入频点数，N = 窗口长度）
 *   - 空间复杂度：O(1)（无需存储整个频域）
 *
 * 频点表：由 APP 层经 init() 注入（0.1Hz 单位），BSW 层不内置频点表，
 *          也不 include APP 头，避免层级耦合。
 *
 * @note 修改记录 2026-10-12:
 *   1. 启用 FPU 硬件加速（Keil 项目设置添加 --fpu=FPv4-SP）
 *   2. 修正 π 精度，避免浮点累积误差
 *   3. 修复功率计算溢出问题（改用 double 中间变量）
 */

#include "bsw_freq_analyzer.h"
#include "mcal_dac.h"   /* MCAL_DAC_FREQ_DECI_PER_HZ（0.1Hz 单位换算） */
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <limits.h>

/* ========== 静态数据与初始化 ========== */

/** 高精度 π 常量（15位精度，float 可完整存储） */
#define PI_PRECISE (3.14159265358979f)

/* 注入的频点表（0.1Hz 单位，由 APP 层提供，BSW 层只读引用） */
static const uint16_t *s_freq_table = NULL;
static uint8_t s_freq_count = 0;

/* ========== 私有函数 - Goertzel 核心算法 ========== */

/**
 * @brief   Goertzel 算法：计算特定频率在信号中的能量（功率）
 * 
 * @param   samples       输入采样数组
 * @param   num_samples   采样点数
 * @param   freq_dhz      目标频率 (0.1Hz 单位)
 * @param   sample_rate_hz 采样频率 (Hz)
 *
 * @retval  该频率对应的能量值（无量纲），uint64_t 防止溢出
 *
 * 算法流程：
 *   1. 根据目标频率和采样率，计算归一化频率 k
 *   2. 初始化二阶 IIR 滤波系数
 *   3. 逐点输入采样，更新状态变量 s0, s1, s2
 *   4. 根据最终状态计算实部和虚部，得到功率 = real² + imag²
 *
 * @note 修改：使用 double 中间变量避免功率计算溢出
 */
static uint64_t _goertzel_power(const uint16_t *samples,
                                uint16_t num_samples,
                                uint16_t freq_dhz,
                                uint16_t sample_rate_hz)
{
    if (samples == NULL || num_samples == 0) {
        return 0;
    }

    /* 【步骤 1】计算归一化频率 bin（使用高精度 π）
     * 目标频率为 0.1Hz 单位，实际 Hz = freq_dhz / 10，故分母采样率乘 10 */
    float k = ((float)num_samples * (float)freq_dhz)
              / ((float)sample_rate_hz * (float)MCAL_DAC_FREQ_DECI_PER_HZ);
    float w = 2.0f * PI_PRECISE * k / (float)num_samples;

    /* 【步骤 2】计算 IIR 滤波系数 */
    float coeff = 2.0f * cosf(w);

    /* 【步骤 3】初始化状态变量 */
    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f;

    /* 【步骤 4】逐点通过二阶滤波器 */
    for (uint16_t i = 0; i < num_samples; i++) {
        float sample = (float)samples[i];
        s0 = sample + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }

    /* 【步骤 5】计算功率 (实部² + 虚部²) - 使用 double 防止溢出 */
    float cos_w = cosf(w);
    float sin_w = sinf(w);

    double real = (double)s1 - (double)s2 * cos_w;
    double imag = (double)s2 * sin_w;

    double power = real * real + imag * imag;

    /* 【步骤 6】饱和处理：超出 uint32_t 范围则钳位 */
    if (power > (double)UINT32_MAX) {
        return UINT32_MAX;
    }

    return (uint64_t)power;
}

/* ========== 公共接口实现 ========== */

bsw_freq_analyzer_ret_t bsw_freq_analyzer_init(const uint16_t *freq_table, uint8_t count)
{
    if (freq_table == NULL || count == 0) {
        return BSW_FREQ_ANALYZER_ERR_PARAM;
    }

    /* 注入频点表（0.1Hz 单位）：BSW 层只读引用，表的生命周期由 APP 层保证 */
    s_freq_table = freq_table;
    s_freq_count = count;
    return BSW_FREQ_ANALYZER_OK;
}

bsw_freq_analyzer_ret_t bsw_freq_analyzer_analyze_n(const uint16_t *snapshot,
                                                    uint16_t num_samples,
                                                    bsw_freq_analyzer_result_t *out_result)
{
    if (snapshot == NULL || out_result == NULL) {
        return BSW_FREQ_ANALYZER_ERR_PARAM;
    }
    if (num_samples == 0U || num_samples > BSW_FREQ_ANALYZER_WINDOW_LEN) {
        return BSW_FREQ_ANALYZER_ERR_PARAM;
    }
    if (s_freq_table == NULL || s_freq_count == 0) {
        return BSW_FREQ_ANALYZER_ERR_PARAM;  /* 频点表未注入 */
    }

    uint64_t max_energy = 0;
    uint16_t best_freq = s_freq_table[0];

    /* 【步骤 1】遍历注入的所有频点（0.1Hz 单位），计算各自的能量 */
    for (uint8_t i = 0; i < s_freq_count; i++) {
        uint64_t energy = _goertzel_power(snapshot,
                                          num_samples,
                                          s_freq_table[i],
                                          BSW_FREQ_ANALYZER_SAMPLE_RATE_HZ);

        /* 【步骤 2】记录能量最大的频点 */
        if (energy > max_energy) {
            max_energy = energy;
            best_freq = s_freq_table[i];
        }
    }

    /* 【步骤 3】判断是否检测到有效信号 */
    if (max_energy < BSW_FREQ_ANALYZER_ENERGY_THRESHOLD) {
        return BSW_FREQ_ANALYZER_ERR_NO_SIGNAL;
    }

    /* 【步骤 4】填充输出结果（安全转换，已经饱和处理） */
    out_result->freq_dhz = best_freq;
    out_result->energy = (uint32_t)(max_energy > UINT32_MAX ? UINT32_MAX : max_energy);
    out_result->amplitude = (uint16_t)(sqrt((double)out_result->energy) * 0.5);  // 简化幅度估计

    return BSW_FREQ_ANALYZER_OK;
}

bsw_freq_analyzer_ret_t bsw_freq_analyzer_analyze(const uint16_t *snapshot,
                                                  bsw_freq_analyzer_result_t *out_result)
{
    return bsw_freq_analyzer_analyze_n(snapshot, BSW_FREQ_ANALYZER_WINDOW_LEN, out_result);
}

uint16_t bsw_freq_analyzer_get_freq(uint8_t idx)
{
    if (s_freq_table == NULL || idx >= s_freq_count) {
        return 0;
    }
    return s_freq_table[idx];
}

uint8_t bsw_freq_analyzer_freq_to_index(uint16_t freq_dhz, uint16_t tolerance_dhz)
{
    if (s_freq_table == NULL) {
        return 0xFF;
    }
    for (uint8_t i = 0; i < s_freq_count; i++) {
        uint16_t standard_freq = s_freq_table[i];

        /* 检查是否在容差范围内（0.1Hz 单位） */
        if (freq_dhz >= standard_freq - tolerance_dhz &&
            freq_dhz <= standard_freq + tolerance_dhz) {
            return i;
        }
    }

    return 0xFF;  /* 未找到匹配的频点 */
}
