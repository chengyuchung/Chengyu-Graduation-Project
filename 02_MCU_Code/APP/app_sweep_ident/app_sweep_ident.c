/**
 * @file    app_sweep_ident.c
 * @brief   扫频识别共享算法 - APP 层实现
 *
 * @details
 * 算法与门限原样搬移自 app_scan_listen.c（_update_amp_table / _select_freq_pair），
 * 改为对参数传入的幅度表操作，供监听方与 LINKED 偷看共用。行为与搬移前逐字一致。
 */

#include "app_sweep_ident.h"

/* ============================================================================ */
/* 策略门限（单一事实源，监听方与偷看共用）                                       */
/* ============================================================================ */

/**
 * @brief 频对最小间隔（0.1Hz 单位）
 * @details 两个频点之间必须相距至少 2 步（20Hz）才能作为有效的频对。
 *          由 APP_MSG_FREQ_STEP×2 推导，随扫频范围自动缩放，
 *          且恒 ≤ 表跨度（END-START），不会导致决选恒失败。
 */
#define SWEEP_MIN_FREQ_GAP_DHZ          (APP_MSG_FREQ_STEP * 2U)

/**
 * @brief 强度门限百分比（%）
 * @details 决选算法选择幅值≥(max_amp * 70%) 的频点作为强频点
 */
#define SWEEP_AMP_STRENGTH_THRESHOLD_PERCENT (70U)

/**
 * @brief 最少有效频点数 = 频点表的一半（当前 9/2 = 4）
 * @details 必须至少检测到该数量的强频点才能进行决选，随扫频范围自动推导
 */
#define SWEEP_MIN_VALID_FREQ_CNT        (APP_MSG_FREQ_COUNT / 2U)

/* ============================================================================ */
/* 公共接口实现                                                                 */
/* ============================================================================ */

void app_sweep_ident_update(uint16_t amp_table[], uint8_t idx, uint16_t amplitude)
{
    /* 参数检查：索引范围 */
    if (idx >= APP_MSG_FREQ_COUNT)
    {
        return;
    }

    /* 为什么：只更新更大的幅值，保留最大值 */
    if (amplitude > amp_table[idx])
    {
        amp_table[idx] = amplitude;
    }
}

int32_t app_sweep_ident_select(const uint16_t amp_table[], uint16_t *p_out_f0, uint16_t *p_out_f1)
{
    /* 参数检查 */
    if (p_out_f0 == NULL || p_out_f1 == NULL)
    {
        return -1;
    }

    /* 步骤 1：找到幅值最大的频点 */
    uint16_t max_amp = 0;

    for (uint8_t i = 0; i < APP_MSG_FREQ_COUNT; ++i)
    {
        if (amp_table[i] > max_amp)
        {
            max_amp = amp_table[i];
        }
    }

    if (max_amp == 0)
    {
        return -1;  /* 无有效信号 */
    }

    /* 步骤 2：计算强度门限 = max_amp * 70% */
    uint16_t strength_threshold = (max_amp * SWEEP_AMP_STRENGTH_THRESHOLD_PERCENT) / 100u;

    /* 步骤 3：筛选超过门限的频点 */
    uint8_t strong_idx[APP_MSG_FREQ_COUNT];
    uint8_t strong_cnt = 0;

    for (uint8_t i = 0; i < APP_MSG_FREQ_COUNT; ++i)
    {
        if (amp_table[i] >= strength_threshold)
        {
            strong_idx[strong_cnt++] = i;
        }
    }

    if (strong_cnt < SWEEP_MIN_VALID_FREQ_CNT)
    {
        return -1;  /* 强度足够的频点不足 */
    }

    /* 步骤 4：在强频点中找幅值最接近的两个，且满足最小间隔 */
    uint8_t  best_f0_idx = APP_MSG_FREQ_INVALID_INDEX;
    uint8_t  best_f1_idx = APP_MSG_FREQ_INVALID_INDEX;
    uint16_t best_amp_diff = 0xFFFFU;  /* 幅值差异最小为目标 */

    for (uint8_t i = 0; i < strong_cnt; ++i)
    {
        for (uint8_t j = i + 1; j < strong_cnt; ++j)
        {
            uint8_t  idx_a = strong_idx[i];
            uint8_t  idx_b = strong_idx[j];
            uint16_t amp_a = amp_table[idx_a];
            uint16_t amp_b = amp_table[idx_b];

            /* 检查频率间隔是否满足最小要求 */
            uint8_t  gap_idx = (idx_b > idx_a) ? (idx_b - idx_a) : (idx_a - idx_b);
            uint16_t gap_dhz = (uint16_t)gap_idx * APP_MSG_FREQ_STEP;

            if (gap_dhz < SWEEP_MIN_FREQ_GAP_DHZ)
            {
                continue;  /* 间隔不足，跳过 */
            }

            /* 计算幅值差异 */
            uint16_t amp_diff = (amp_a > amp_b) ? (amp_a - amp_b) : (amp_b - amp_a);

            /* 选择差异最小的那一对 */
            if (amp_diff < best_amp_diff)
            {
                best_amp_diff = amp_diff;

                /* f0/f1 一律按频率高低命名，不得按幅值命名：
                 * bsw_bfsk_mod / bsw_bfsk_demod 约定 f0 = 低频点 = bit0，
                 * f1 = 高频点 = bit1；索引与频率单调对应，比较索引即可。
                 * 幅值仅用于决定"选哪一对"，不参与命名。 */
                best_f0_idx = (idx_a < idx_b) ? idx_a : idx_b;
                best_f1_idx = (idx_a < idx_b) ? idx_b : idx_a;
            }
        }
    }

    if (best_f0_idx == APP_MSG_FREQ_INVALID_INDEX)
    {
        return -2;  /* 找不到满足间隔要求的频点对 */
    }

    /* 输出选中的频点 */
    *p_out_f0 = (uint16_t)APP_MSG_FREQ_START + (uint16_t)best_f0_idx * APP_MSG_FREQ_STEP;
    *p_out_f1 = (uint16_t)APP_MSG_FREQ_START + (uint16_t)best_f1_idx * APP_MSG_FREQ_STEP;
    return 0;
}
