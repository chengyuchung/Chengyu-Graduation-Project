/**
 * @file    app_sweep_ident.h
 * @brief   扫频识别共享算法 - APP 层接口
 *
 * @details
 * 把"监听方找频点、识别是否在扫频"的两段纯算法抽成共享纯函数，供两处复用：
 *   - app_scan_listen（NODE_SCAN_LISTEN 建联监听）：累积幅度表，会话到期决选频对；
 *   - app_link（LINKED 态 ADC 偷看）：累积幅度表，每窗决选判断"是否在扫频"。
 * 两处共用同一套门限（强频点≥70%max、数量≥COUNT/2、频对间隔≥2×STEP），单一事实源。
 *
 * 本模块无状态、无硬件依赖：幅度表由调用方持有并以参数传入，会话计时亦由调用方负责。
 *
 * @dependency app_msg_freq（频点表常数 COUNT/STEP/START/INVALID_INDEX）
 */

#ifndef APP_SWEEP_IDENT_H
#define APP_SWEEP_IDENT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "app_msg_freq.h"   /* APP_MSG_FREQ_COUNT / STEP / START / INVALID_INDEX */

/**
 * @brief 更新幅度表（保留各频点的最大幅值，max-hold）
 * @param[out] amp_table 调用方持有的幅度表，长度 APP_MSG_FREQ_COUNT
 * @param      idx       频点索引（0~APP_MSG_FREQ_COUNT-1）
 * @param      amplitude 当前检测到的幅度值
 *
 * @details 扫频过程中同一频点会被多次检测，只保留最强信号。idx 越界时忽略。
 *          O(1)、无阻塞，可由 ISR 或任务调用（调用方负责外部同步）。
 */
void app_sweep_ident_update(uint16_t amp_table[], uint8_t idx, uint16_t amplitude);

/**
 * @brief 频对决选算法（识别是否在扫频 / 选出频对）
 * @param      amp_table 累积的幅度表，长度 APP_MSG_FREQ_COUNT
 * @param[out] p_out_f0  输出：选出的低频点（0.1Hz 单位）
 * @param[out] p_out_f1  输出：选出的高频点（0.1Hz 单位）
 * @return 0 = 成功，-1 = 有效频点不足，-2 = 找不到满足间距的频对
 *
 * @details 4 步：
 *   1. 找出幅值最大的频点 max_amp（为 0 → -1）；
 *   2. 强度门限 = max_amp × 70%；
 *   3. 筛选幅值≥门限的强频点，数量 < COUNT/2 → -1；
 *   4. 强频点中找幅值最接近、且间隔≥2×STEP（20Hz）的一对，无 → -2。
 *
 *   f0/f1 恒按频率高低命名（f0=低频=bit0，f1=高频=bit1），与调制/解调层约定一致；
 *   幅值只决定"选哪一对"，不参与命名。
 */
int32_t app_sweep_ident_select(const uint16_t amp_table[], uint16_t *p_out_f0, uint16_t *p_out_f1);

#ifdef __cplusplus
}
#endif

#endif /* APP_SWEEP_IDENT_H */
