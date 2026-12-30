/**
 * @file    mcal_syscfg.h
 * @brief   系统级单一真相配置 - MCAL 层（纯宏头文件，无代码）
 *
 * @details 全工程扫频范围的唯一手工入口：只改 SWEEP_START / END / STEP 三个宏，
 *          以下参数全部自动推导，无需改动任何其他文件：
 *            - 频点数量        SWEEP_COUNT = (END - START) / STEP + 1
 *            - ADC 采样率      ADC_FS_HZ = 最大频率(Hz) × 10
 *            - 比特周期        BIT_PERIOD_MS = 4 × 最小频率周期(ms)
 *            - 扫频驻留        SWEEP_DWELL_MS = DWELL_BITS × 比特周期（当前 400ms）
 *            - ADC 扫频分析窗  ADC_WINDOW_LEN = 采样率 × 扫频驻留 / 1000（当前 400 点，分辨率 2.5Hz）
 *            - ADC 单比特窗    ADC_WINDOW_1BIT_LEN = 采样率 × 比特周期 / 1000（当前 200 点，1010 检测用）
 *            - ADC 能量窗      ADC_ENERGY_WINDOW_LEN = 采样率 × 能量窗 / 1000（当前 100 点，能量/LBT/仲裁用，与比特周期解耦）
 *            - TIM1 输入捕获计数时钟 TIM1_IC_CNT_CLK_HZ = 10000 × 最小频率(Hz)
 *              （保证最低频点半周期 tick 恒为 5000、全周期 10000，
 *                远低于 16 位计数器 65536 回绕阈值，任何扫频范围都不溢出）
 *            - TIM6 计数时钟   ADC_TIM_CNT_CLK_HZ 固定 10kHz，ARR 由采样率推导
 *          APP/BSW 各模块的超时/窗口/时隙宏再由 BIT_PERIOD_MS 二次推导，
 *          见各模块头文件。本文件属 MCAL 层，BSW/APP 均可 include，
 *          禁止反向依赖 APP 头。
 *
 * @dependency mcal_dac.h（取 MCAL_DAC_FREQ_DECI_PER_HZ：全系统 0.1Hz 频率单位）
 */

#ifndef MCAL_SYSCFG_H
#define MCAL_SYSCFG_H

#include "mcal_dac.h"   /* MCAL_DAC_FREQ_DECI_PER_HZ（0.1Hz 单位换算） */

/* ========== 系统时钟 ========== */
#define MCAL_SYS_CFG_SYSCLK_HZ          (80000000U)  /**< STM32L476 主频 80MHz */

/* ========== 扫频范围（单一真相，全工程只改这里） ========== */
#define MCAL_SYS_CFG_SWEEP_START_DHZ    (20U * MCAL_DAC_FREQ_DECI_PER_HZ)  /**< 起始频率 20Hz（0.1Hz 单位） */
#define MCAL_SYS_CFG_SWEEP_END_DHZ      (100U * MCAL_DAC_FREQ_DECI_PER_HZ) /**< 终止频率 100Hz（0.1Hz 单位） */
#define MCAL_SYS_CFG_SWEEP_STEP_DHZ     (10U * MCAL_DAC_FREQ_DECI_PER_HZ)  /**< 频率步进 10Hz（0.1Hz 单位） */

/** 频点数量（由起始/终止/步进推导，当前 20,30,...,100Hz 共 9 点） */
#define MCAL_SYS_CFG_SWEEP_COUNT        (((MCAL_SYS_CFG_SWEEP_END_DHZ - MCAL_SYS_CFG_SWEEP_START_DHZ) / MCAL_SYS_CFG_SWEEP_STEP_DHZ) + 1U)

/* ========== 推导：ADC 采样率 = 最大频率 × 10（当前 100Hz × 10 = 1000Hz） ========== */
#define MCAL_SYS_CFG_ADC_FS_HZ          ((MCAL_SYS_CFG_SWEEP_END_DHZ / MCAL_DAC_FREQ_DECI_PER_HZ) * 10U)

/* ========== 推导：比特周期 = 4 × 最小频率周期（当前 4 × 50ms = 200ms） ========== */
#define MCAL_SYS_CFG_BIT_PERIOD_MS      (4U * 1000U * MCAL_DAC_FREQ_DECI_PER_HZ / MCAL_SYS_CFG_SWEEP_START_DHZ)

/* ========== 功放预热时间：PA 使能后至允许选择载波输出的等待时间（当前 60ms） ========== */
#define MCAL_SYS_CFG_PA_WARMUP_MS       (60U)

/* ========== 收发切换继电器建立时间：TR_CTL 置高(切发射)后至允许使能功放的等待 ==========
 * K1(TX2) 继电器动作≤4ms，取 10ms 裕量。确保功放使能前触点已稳定切到发射通路，
 * 避免功放输出打进仍在切换/接收侧的通路。由 bsw_power_ctrl_on(PA) 在 TR 高后等待。 */
#define MCAL_SYS_CFG_TR_SETTLE_MS       (10U)

/* ========== 推导：功放冷却时间 = 最大载波周期 + 一个调制器 run 节拍裕量（当前 50 + 10 = 60ms） ==========
 * 最大载波周期 = 最小频率周期 = BIT_PERIOD_MS / 4（当前 200/4 = 50ms）。
 * 解调窗口锚点滞后一个载波周期，整帧末 bit 需帧结束后再延续一个完整周期才能 push；
 * 冷却期 DAC 保持末位频率，故冷却须 ≥ 最大载波周期，保证接收端凑出该周期，
 * 避免低频段尾帧滞留到下一帧。+10ms 为 Fsm 任务 run() 节拍裕量（调制器按 10ms
 * 粒度关 PA），确保末 bit 所需完整周期的结束边沿必然落在 PA 关闭之前。
 * 改扫频范围（SWEEP_START）即自动传播，无需改动 bsw_bfsk_mod。 */
#define MCAL_SYS_CFG_PA_COOLDOWN_MS     (MCAL_SYS_CFG_BIT_PERIOD_MS / 4U + 10U)

/* ========== 扫频驻留：每个频点发送时长 = DWELL_BITS × 比特周期（当前 2×200 = 400ms） ==========
 * 驻留取 2 个比特周期，使扫频分析窗口（窗口时长 = 驻留）的频率分辨率 = 1/驻留时长
 * = 2.5Hz < 步进 10Hz，相邻频点不再混叠（见 ADC_WINDOW_LEN）。改 DWELL_BITS 即可调节分辨率。 */
#define MCAL_SYS_CFG_SWEEP_DWELL_BITS   (2U)
#define MCAL_SYS_CFG_SWEEP_DWELL_MS     (MCAL_SYS_CFG_SWEEP_DWELL_BITS * MCAL_SYS_CFG_BIT_PERIOD_MS)

/* ========== 推导：ADC 扫频分析窗口（点）= 采样率 × 扫频驻留（当前 1000 × 0.4s = 400 点） ==========
 * 窗口时长 = 驻留 = 400ms → 频率分辨率 = 1000/400 = 2.5Hz < 步进 10Hz，可分辨相邻频点。
 * 用于 SCAN_LISTEN 累积幅度表（决选频对需要分辨相邻频点）。 */
#define MCAL_SYS_CFG_ADC_WINDOW_LEN     (MCAL_SYS_CFG_ADC_FS_HZ * MCAL_SYS_CFG_SWEEP_DWELL_MS / 1000U)

/* ========== 推导：ADC 单比特窗口（点）= 采样率 × 比特周期（当前 1000 × 0.2s = 200 点） ==========
 * 窗口时长 = 1 比特 = 200ms。用于 SCAN 检测 1010 交替波形：窗口必须 ≤ 1 比特，
 * 否则一个窗口同时含 f0+f1 两个码元会抹平交替，无法计数切换。 */
#define MCAL_SYS_CFG_ADC_WINDOW_1BIT_LEN (MCAL_SYS_CFG_ADC_FS_HZ * MCAL_SYS_CFG_BIT_PERIOD_MS / 1000U)

/* ========== 能量/LBT/仲裁窗（与比特周期解耦） ==========
 * 窗长 = 1/扫频步进频率 = 整个频点表的公共周期（当前 1/10Hz = 100ms）。
 * 对 20~100Hz 所有频点恰为整数周期（周期数 = f/10），去 DC 精确、相位无关、测得稳。
 * 前提：START 为 STEP 整数倍（下方编译期守卫保证）。
 * 供 calc_rms_sq 能量判据 / 发前监听 / QUIET_OBSERVE 仲裁使用，
 * 与单比特窗（ADC_WINDOW_1BIT_LEN，1010 交替检测用）相互独立。 */
#define MCAL_SYS_CFG_ENERGY_WINDOW_MS \
    (1000U * MCAL_DAC_FREQ_DECI_PER_HZ / MCAL_SYS_CFG_SWEEP_STEP_DHZ)   /* 当前 100ms */

#define MCAL_SYS_CFG_ADC_ENERGY_WINDOW_LEN \
    (MCAL_SYS_CFG_ADC_FS_HZ * MCAL_SYS_CFG_ENERGY_WINDOW_MS / 1000U)    /* 当前 100 点 */

/* ========== 推导：定时器计数时钟 ========== */

/** TIM6（ADC 触发）计数时钟固定 10kHz：PSC = SYSCLK/10kHz - 1，ARR = 10kHz/采样率 - 1 */
#define MCAL_SYS_CFG_ADC_TIM_CNT_CLK_HZ (10000U)

/** TIM1（输入捕获测频）计数时钟 = 10000 × 最小频率(Hz)（当前 200kHz，tick = 5μs）
 *  最低频点半周期 tick = 时钟/2/f_min = 5000（与扫频范围无关的常数），不溢出 16 位计数器 */
#define MCAL_SYS_CFG_TIM1_IC_CNT_CLK_HZ (10000U * MCAL_SYS_CFG_SWEEP_START_DHZ / MCAL_DAC_FREQ_DECI_PER_HZ)

/* ========== 工具宏：向上取整到 2 的幂（环形缓冲容量用，覆盖 1~8192） ========== */
#define MCAL_SYS_CFG_POW2_CEIL(n) \
    ((n) <= 1U    ? 1U    : \
     (n) <= 2U    ? 2U    : \
     (n) <= 4U    ? 4U    : \
     (n) <= 8U    ? 8U    : \
     (n) <= 16U   ? 16U   : \
     (n) <= 32U   ? 32U   : \
     (n) <= 64U   ? 64U   : \
     (n) <= 128U  ? 128U  : \
     (n) <= 256U  ? 256U  : \
     (n) <= 512U  ? 512U  : \
     (n) <= 1024U ? 1024U : \
     (n) <= 2048U ? 2048U : \
     (n) <= 4096U ? 4096U : 8192U)

/* ========== 编译期守卫（范围配置非法时直接报错，而非上线后异常） ========== */

#if (MCAL_SYS_CFG_SWEEP_STEP_DHZ == 0U)
#error "MCAL_SYSCFG: SWEEP_STEP_DHZ must be > 0"
#endif

#if (MCAL_SYS_CFG_SWEEP_END_DHZ < MCAL_SYS_CFG_SWEEP_START_DHZ)
#error "MCAL_SYSCFG: SWEEP_END_DHZ must be >= SWEEP_START_DHZ"
#endif

#if (((MCAL_SYS_CFG_SWEEP_END_DHZ - MCAL_SYS_CFG_SWEEP_START_DHZ) % MCAL_SYS_CFG_SWEEP_STEP_DHZ) != 0U)
#error "MCAL_SYSCFG: (END - START) must be an integer multiple of STEP"
#endif

#if (MCAL_SYS_CFG_ADC_FS_HZ > MCAL_SYS_CFG_ADC_TIM_CNT_CLK_HZ)
#error "MCAL_SYSCFG: ADC_FS_HZ exceeds TIM6 count clock (10kHz), lower the sweep END frequency"
#endif

#if ((MCAL_SYS_CFG_ADC_TIM_CNT_CLK_HZ % MCAL_SYS_CFG_ADC_FS_HZ) != 0U)
#error "MCAL_SYSCFG: 10kHz must be divisible by ADC_FS_HZ (TIM6 ARR must be integer)"
#endif

#if ((MCAL_SYS_CFG_SYSCLK_HZ % MCAL_SYS_CFG_ADC_TIM_CNT_CLK_HZ) != 0U)
#error "MCAL_SYSCFG: SYSCLK must be divisible by ADC_TIM_CNT_CLK_HZ"
#endif

#if ((MCAL_SYS_CFG_SYSCLK_HZ % MCAL_SYS_CFG_TIM1_IC_CNT_CLK_HZ) != 0U)
#error "MCAL_SYSCFG: SYSCLK must be divisible by TIM1_IC_CNT_CLK_HZ"
#endif

#if (MCAL_SYS_CFG_BIT_PERIOD_MS == 0U)
#error "MCAL_SYSCFG: BIT_PERIOD_MS derived to 0, sweep START frequency too high"
#endif

#if (MCAL_SYS_CFG_ADC_WINDOW_1BIT_LEN > MCAL_SYS_CFG_ADC_WINDOW_LEN)
#error "MCAL_SYSCFG: ADC_WINDOW_1BIT_LEN must not exceed ADC_WINDOW_LEN (SWEEP_DWELL_BITS must be >= 1)"
#endif

#if (MCAL_SYS_CFG_ADC_WINDOW_LEN > 8192U)
#error "MCAL_SYSCFG: ADC_WINDOW_LEN exceeds POW2_CEIL range (8192)"
#endif

#if ((MCAL_SYS_CFG_SWEEP_START_DHZ % MCAL_SYS_CFG_SWEEP_STEP_DHZ) != 0U)
#error "MCAL_SYSCFG: START must be a multiple of STEP for integer-cycle energy window"
#endif

#if (MCAL_SYS_CFG_ADC_ENERGY_WINDOW_LEN == 0U)
#error "MCAL_SYSCFG: ENERGY_WINDOW_LEN derived to 0"
#endif

#if (MCAL_SYS_CFG_ADC_ENERGY_WINDOW_LEN > MCAL_SYS_CFG_ADC_WINDOW_LEN)
#error "MCAL_SYSCFG: ENERGY_WINDOW_LEN must not exceed ADC_WINDOW_LEN"
#endif

#endif /* MCAL_SYSCFG_H */
