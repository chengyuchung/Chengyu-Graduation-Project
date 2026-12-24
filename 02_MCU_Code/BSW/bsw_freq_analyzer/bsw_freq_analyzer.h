/**
 * @file    bsw_freq_analyzer.h
 * @brief   频率分析模块 - BSW 层接口
 *
 * @details
 * 基于 Goertzel 算法对 ADC 采样数据进行频率分析。
 * 
 * 功能：
 *   - 从 ADC 采样窗口中检测主导频率，窗口长度由调用方传入（analyze_n）：
 *     SCAN_LISTEN 用 400 点扫频窗（400ms @ 1000Hz，分辨率 2.5Hz < 10Hz 步进，可分辨相邻频点）；
 *     SCAN 用 200 点单比特窗（200ms，≤1 比特，检 1010 交替）。均随扫频范围推导。
 *   - 频点表由 APP 层经 init() 注入（0.1Hz 单位），BSW 层不内置频点表
 *   - 返回检测到的频率（0.1Hz 单位）和相应的能量幅度
 *
 * 使用流程：
 *   1. 上层先调用 bsw_freq_analyzer_init() 注入频点表（0.1Hz 单位）
 *   2. 上层（app_freq_detector）每比特周期调用一次 bsw_freq_analyzer_analyze_n()（按状态选窗长）
 *   3. 传入 ADC snapshot（400 或 200 点）与点数
 *   4. 返回 (频率, 幅度) 对
 *   5. 上层比较频率是否变化，变化时调用 app_node_fsm_on_sweep_detected()
 *
 * @dependency   无（纯信号处理，不依赖硬件）
 */

#ifndef BSW_FREQ_ANALYZER_H
#define BSW_FREQ_ANALYZER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "mcal_syscfg.h"   /* 采样率 / 窗口长度（扫频范围推导） */

/* ========== 常量定义 ========== */

/** ADC 采样频率 (Hz) = 最大扫频频率 × 10（当前 1000Hz） */
#define BSW_FREQ_ANALYZER_SAMPLE_RATE_HZ   (MCAL_SYS_CFG_ADC_FS_HZ)

/** 默认（扫频）分析窗口长度（点）= 采样率 × 扫频驻留（当前 400 点 = 400ms）；
 *  亦为 analyze_n() 的 num_samples 上限（单比特窗 200 点 ≤ 本值） */
#define BSW_FREQ_ANALYZER_WINDOW_LEN       (MCAL_SYS_CFG_ADC_WINDOW_LEN)

/** 噪声方差上界（ADC LSB²）：典型噪声方差 <10000（bsw_adc_ringbuf.h 自述），
 *  取 5× 裕量 = 50000，与 ringbuf 敏感门槛同值语义（RMS² 归一化均方值） */
#define BSW_FREQ_ANALYZER_NOISE_VAR_MAX    (50000U)

/** 能量阈值：Goertzel 输出未归一化 |X_k|²，白噪声单 bin 期望 N·σ²。
 *  按最大窗（400 点）×噪声方差上界推导 = 2e7：噪声（含 9-bin max ~3×均值）拒收；
 *  真实信号 |X_k|=N·A/2，A>22LSB 即通过（远低于实际扫频/1010 幅度）。
 *  幅度输出标度不变，相对幅值决选/幅度裕度消费端不受影响。 */
#define BSW_FREQ_ANALYZER_ENERGY_THRESHOLD (BSW_FREQ_ANALYZER_WINDOW_LEN * BSW_FREQ_ANALYZER_NOISE_VAR_MAX)

/* ========== 返回码 ========== */

typedef enum {
    BSW_FREQ_ANALYZER_OK           =  0,
    BSW_FREQ_ANALYZER_ERR_PARAM    = -1,    /**< 参数非法 */
    BSW_FREQ_ANALYZER_ERR_NO_SIGNAL = -2,   /**< 未检测到有效信号 */
} bsw_freq_analyzer_ret_t;

/* ========== 结果结构体 ========== */

/**
 * @struct  bsw_freq_analyzer_result_t
 * @brief   频率分析结果
 */
typedef struct {
    uint16_t freq_dhz;     /**< 检测到的频率 (0.1Hz 单位)，取值为注入频点表中的标准值 */
    uint32_t energy;       /**< 该频率的能量（无量纲相对值） */
    uint16_t amplitude;    /**< 幅度估计（仅供参考） */
} bsw_freq_analyzer_result_t;

/* ========== 公共接口 ========== */

/**
 * @brief   初始化频率分析模块（注入频点表）
 *
 * @param   freq_table  频点表（0.1Hz 单位，升序），由 APP 层提供并保证生命周期
 * @param   count       频点个数（>0）
 *
 * @note    必须调用。analyze()/get_freq()/freq_to_index() 均依赖注入的频点表，
 *          未注入时 analyze() 返回 ERR_PARAM。BSW 层只读引用，不拷贝表格。
 *
 * @retval  BSW_FREQ_ANALYZER_OK / ERR_PARAM（freq_table == NULL 或 count == 0）
 */
bsw_freq_analyzer_ret_t bsw_freq_analyzer_init(const uint16_t *freq_table, uint8_t count);

/**
 * @brief   分析指定长度的 ADC 采样窗口，检测主导频率（可变长窗口）
 * 
 * @param   snapshot     ADC 采样数据，长度至少 num_samples
 * @param   num_samples  采样点数，合法范围 [1, BSW_FREQ_ANALYZER_WINDOW_LEN]。
 *                       SCAN_LISTEN 传 400（扫频窗，分辨率 2.5Hz，分辨相邻频点）；
 *                       SCAN 传 200（单比特窗，≤1 比特，检 1010 交替）。
 * @param   out_result   接收分析结果（频率 + 能量 + 幅度）
 * 
 * @retval  BSW_FREQ_ANALYZER_OK            成功，out_result 有效
 *          BSW_FREQ_ANALYZER_ERR_PARAM     snapshot == NULL / num_samples 越界 / 频点表未注入
 *          BSW_FREQ_ANALYZER_ERR_NO_SIGNAL 未检测到有效信号（所有频点能量都太低）
 * 
 * @note    - 此函数不修改全局状态（只读注入的频点表）
 *          - 计算时间：数十 us @ STM32L4 80MHz（count 个 Goertzel × num_samples）
 *          - 栈使用：~200 字节（临时浮点变量）
 *          - 窗口分辨率 = 采样率/num_samples：400 点窗 = 2.5Hz < 10Hz 步进（分辨相邻频点）；
 *            200 点窗 = 5Hz，但 1010 两频点相差 ≥20Hz，仍可区分
 *          - Goertzel 功率随 num_samples² 缩放（信号），噪声功率亦随 N 增长（N·σ²）；
 *            绝对门限按最大窗×噪声方差上界推导，长短窗均拒噪声；
 *            幅度估计随 num_samples 缩放，SCAN_LISTEN 幅度表用相对幅值决选（缩放抵消）
 *
 * @example
 *   uint16_t snapshot[BSW_FREQ_ANALYZER_WINDOW_LEN];
 *   bsw_adc_ringbuf_snapshot_n(snapshot, len);
 *
 *   bsw_freq_analyzer_result_t result;
 *   if (bsw_freq_analyzer_analyze_n(snapshot, len, &result) == BSW_FREQ_ANALYZER_OK) {
 *       printf("Detected: %u.%u Hz, Energy: %lu\r\n",
 *              result.freq_dhz / 10U, result.freq_dhz % 10U, result.energy);
 *   }
 */
bsw_freq_analyzer_ret_t bsw_freq_analyzer_analyze_n(const uint16_t *snapshot,
                                                    uint16_t num_samples,
                                                    bsw_freq_analyzer_result_t *out_result);

/**
 * @brief   以默认扫频窗（BSW_FREQ_ANALYZER_WINDOW_LEN，400 点）分析 ADC 采样窗口
 * @note    等价于 analyze_n(snapshot, BSW_FREQ_ANALYZER_WINDOW_LEN, out_result)，详见 analyze_n()。
 */
bsw_freq_analyzer_ret_t bsw_freq_analyzer_analyze(const uint16_t *snapshot,
                                                  bsw_freq_analyzer_result_t *out_result);

/**
 * @brief   获取第 i 个注入频点值
 *
 * @param   idx  频点索引，范围 [0, count-1]
 *
 * @retval  频率值 (0.1Hz 单位)，若未注入或 idx 越界返回 0
 *
 * @example
 *   for (uint8_t i = 0; i < count; i++) {
 *       uint16_t f = bsw_freq_analyzer_get_freq(i);
 *       printf("Freq[%u] = %u.%u Hz\r\n", i, f / 10U, f % 10U);
 *   }
 */
uint16_t bsw_freq_analyzer_get_freq(uint8_t idx);

/**
 * @brief   频率值转换为频点索引
 *
 * @param   freq_dhz       频率值 (0.1Hz 单位)，须落在注入频点表容差范围内
 * @param   tolerance_dhz  容差范围（0.1Hz 单位），如 ±5Hz 传 50
 *
 * @retval  [0, count-1]  成功，返回对应的频点索引
 *          0xFF          失败，频率不匹配任何注入频点（或未注入）
 *
 * @example
 *   uint8_t idx = bsw_freq_analyzer_freq_to_index(200, 50);  // 返回 0 (20.0Hz)
 *   idx = bsw_freq_analyzer_freq_to_index(205, 50);  // 返回 0 (容差内)
 *   idx = bsw_freq_analyzer_freq_to_index(60, 50);   // 返回 0xFF (不匹配)
 */
uint8_t bsw_freq_analyzer_freq_to_index(uint16_t freq_dhz, uint16_t tolerance_dhz);

#ifdef __cplusplus
}
#endif

#endif /* BSW_FREQ_ANALYZER_H */
