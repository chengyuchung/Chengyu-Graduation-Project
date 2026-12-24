/**
 * @file    bsw_adc_ringbuf.h
 * @brief   ADC1 环形缓冲区 - BSW 层
 *
 * @details 该模块接管 ADC1 的 DMA 通道，把一片 2 的幂次方大小的环形 buffer
 *          持续填满。对外暴露以下原语：
 *            - snapshot()  ：按时间顺序把"最新 BSW_ADC_RINGBUF_WINDOW_LEN（400）个采样点"
 *                            （400 ms × 1000 Hz，随扫频范围推导）拷贝到调用方数组，默认扫频分析窗。
 *            - snapshot_n()：拷贝最新 len 个采样点（len ≤ 容量），供上层按状态选窗
 *                            （SCAN_LISTEN 用 400 点扫频窗，SCAN 用 200 点单比特窗检 1010）。
 *            - read()      ：按"倒数 N 个点"的索引读单个样本，用于噪声估计、
 *                            调试等需要任意位置取样的场景。
 *
 * @note    容量选择：POW2_CEIL(窗口) = 512 = 2^9（mcal_syscfg 推导）。
 *          扫频分析窗口是 400 点（400 ms），512 点对应 512 ms，
 *          留有 28% 余量可吸收晶振容差与切频时序抖动。
 *          同时 2 的幂使 wrap-around 用位掩码一条指令即可，避开取模运算。
 *          snapshot_n() 对任意 len ≤ 容量均成立（窗口至多跨一次回绕边界，两段 memcpy 足够）。
 *
 * @dependency  mcal_adc (HAL_ADC + DMA)
 *
 * @usage
 *   // 1. 上电流程：mcal_clock/gpio/dma/timer/adc 初始化之后
 *   bsw_adc_ringbuf_init();
 *
 *   // 2. 在任务上下文中每比特周期调一次（按状态选窗口长度）
 *   uint16_t window[BSW_ADC_RINGBUF_WINDOW_LEN];
 *   if (bsw_adc_ringbuf_snapshot_n(window, len) == BSW_ADC_RINGBUF_OK) {
 *       // window[0] = 最旧一点, window[len-1] = 最新一点
 *       feed_to_freq_analyzer(window, len);
 *   }
 */

#ifndef BSW_ADC_RINGBUF_H
#define BSW_ADC_RINGBUF_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "mcal_syscfg.h"   /* 采样率 / 比特周期 / 窗口长度（扫频范围推导） */

/* ========== 容量与窗口常量（全部由 mcal_syscfg 推导） ==========
 *
 * CAPACITY 必须是 2 的幂次方（POW2_CEIL 保证）。snapshot_n() 对任意
 * len ≤ CAPACITY 均成立（窗口至多跨一次回绕，两段 memcpy 足够）；
 * 默认窗口 WINDOW_LEN ≤ CAPACITY 由 .c 编译期断言守卫。
 */
#define BSW_ADC_RINGBUF_WINDOW_LEN     (MCAL_SYS_CFG_ADC_WINDOW_LEN)   /**< 默认（扫频）分析窗口长度（点）= 采样率 × 扫频驻留，当前 400 点 = 400 ms */
#define BSW_ADC_RINGBUF_CAPACITY       (MCAL_SYS_CFG_POW2_CEIL(BSW_ADC_RINGBUF_WINDOW_LEN))   /**< 环形缓冲区总长（点），当前 512 = 512 ms 余量 */
#define BSW_ADC_RINGBUF_CAPACITY_MASK  ((uint16_t)(BSW_ADC_RINGBUF_CAPACITY - 1u))   /**< 位掩码 wrap-around */

/** 总线"安静"门槛（敏感级）：最近一个能量窗口（100 ms）去 DC 后均方值超过此值即视为总线忙
 *  用于发前监听（LBT）与 LINKED 阶段 TX guard：噪声与调制波形都算忙。
 *  RMS^2(50000) ~ 224 -> 等效正弦波峰峰约 316 ADC 单位
 *  噪声方差典型 < 10000，远低于门槛；调试时按现场信噪比调高/调低 */
#define BSW_ADC_RINGBUF_SIGNAL_THRESHOLD   (50000u)

/** 握手仲裁"强信号"门槛（迟钝级）：只认 1010 应答这类持续强波形，免疫噪声
 *  用于 QUIET_OBSERVE 判断"是否有他人在应答"，须配合持续时长判定
 *  （app_scan_listen 的 LISTEN_REPLY_CONFIRM_MS），瞬时噪声不会误判。
 *  初值取安静门槛 4 倍（等效峰峰约 632 ADC 单位），需按现场信噪比标定 */
#define BSW_ADC_RINGBUF_STRONG_SIGNAL_THRESHOLD   (200000u)

/* ========== 返回码 ========== */
typedef enum {
    BSW_ADC_RINGBUF_OK         =  0,
    BSW_ADC_RINGBUF_ERR_PARAM  = -1,     /**< 参数非法（NULL 指针 / 越界） */
    BSW_ADC_RINGBUF_ERR_STATE  = -2,     /**< 状态非法（未初始化 / 未运行 / MCAL 拒接） */
    BSW_ADC_RINGBUF_ERR_NOT_READY = -3,  /**< 首轮采样点数尚不足以覆盖请求窗口 */
} bsw_adc_ringbuf_ret_t;

/* ========== 公共 API ========== */

/**
 * @brief   初始化环形缓冲区，接管 ADC1 DMA 循环写入自带 buffer。
 *
 * @note    前置依赖（按顺序）：mcal_clock_init → mcal_gpio_init →
 *          mcal_dma_init → mcal_timer_init → mcal_adc_init。
 *          内部会注册 ADC1 DMA 半传输 / 全传输回调。
 *          Idempotent：重复调用幂等。
 *          **本函数不启动 TIM6 / DMA**，硬件通电由 enable() 按状态机控制。
 *
 * @retval  BSW_ADC_RINGBUF_OK
 *          BSW_ADC_RINGBUF_ERR_STATE
 */
bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_init(void);

/**
 * @brief   反初始化：停 ADC1 DMA、注销回调、清状态。
 * @note    上层需要切到 DAC 发射等场景时可调，调完后 buffer 不可再读。
 */
bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_deinit(void);

/**
 * @brief   启动 ADC 采样：清空 buffer → 启动 DMA → 启动 TIM6。
 * @note    由节点状态机在进入 SCAN_LISTEN/SCAN/LINKED 态时调用，
 *          对应协议 §6.2 "开启连续采样"（采样率随扫频范围推导，当前 1000 Hz）。
 *          幂等：已在运行状态返回 OK。
 *          静默原语：内部不打印日志（成功/失败均仅返回错误码），
 *          可在关中断临界区内调用；失败可观测性由调用方承担。
 */
bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_enable(void);

/**
 * @brief   停止 ADC 采样：停 TIM6 → 停 DMA。
 * @note    由节点状态机在进入 SLEEP/FAULT/TX 态时调用，
 *          对应协议 §6.2 "关闭连续采样，切入间歇巡检"。
 *          幂等：已停止状态返回 OK。
 *          静默原语：内部不打印日志，可在关中断临界区内调用。
 */
bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_disable(void);

/**
 * @brief   抓取当前最新 len 个采样点快照，按时间正序填到 out（可变长窗口）。
 *
 * @param   out  调用方提供的 uint16_t 数组，长度至少 len。
 * @param   len  抓取点数，合法范围 [1, BSW_ADC_RINGBUF_CAPACITY]。
 *               SCAN_LISTEN 传 BSW_ADC_RINGBUF_WINDOW_LEN（400，扫频窗，分辨相邻频点）；
 *               SCAN 传 MCAL_SYS_CFG_ADC_WINDOW_1BIT_LEN（200，单比特窗，检 1010 交替）。
 * @retval  BSW_ADC_RINGBUF_OK
 *          BSW_ADC_RINGBUF_ERR_PARAM (out == NULL / len == 0 / len > 容量)
 *          BSW_ADC_RINGBUF_ERR_STATE (未初始化或采样未运行)
 *          BSW_ADC_RINGBUF_ERR_NOT_READY (首轮真实采样点数 < len，out 不保证有效)
 *
 * @note    out[0] 是最旧一点，out[len-1] 是最新一点。
 *          只有已运行且窗口内全部为本轮真实采样时才拷贝，禁止把 enable() 清零的
 *          未采满区域当成 ADC 数据。首轮通过 DMA CNDTR 判定采满；首次整圈完成后
 *          s_data_ready 置位，之后环形缓冲内任意 len 窗口均已覆盖真实样本。
 *          内部关中断（约 5–10 μs @ 80 MHz）保护拷贝，避免被 DMA 写入污染。
 *          对 1000 Hz 采样（1 ms 一点）影响忽略不计。
 */
bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_snapshot_n(uint16_t *out, uint16_t len);

/**
 * @brief   抓取当前最新 BSW_ADC_RINGBUF_WINDOW_LEN（400）个采样点快照（默认扫频窗）。
 * @note    等价于 snapshot_n(out, BSW_ADC_RINGBUF_WINDOW_LEN)，详见 snapshot_n()。
 */
bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_snapshot(uint16_t *out);

/**
 * @brief   读环形缓冲内某个历史位置的样本（用于噪声估计等）。
 *
 * @param   index_back  从最新一点往回数多少点。0 = 最新点，1 = 倒数第二新点。
 *                      合法范围：[0, BSW_ADC_RINGBUF_CAPACITY-1]。
 * @param   out         接收样本值。
 * @retval  同上
 */
bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_read(uint32_t index_back, uint16_t *out);

/**
 * @brief   计算最近一个能量窗（MCAL_SYS_CFG_ADC_ENERGY_WINDOW_LEN，100 点 = 100ms）样本去 DC 后的均方值（RMS²）
 *
 * @details 总线能量通用判据，门槛由调用方按语义选择：
 *          - 发前监听 / TX guard：与 SIGNAL_THRESHOLD 比（敏感，噪声也算忙）
 *          - 握手仲裁（QUIET_OBSERVE）：与 STRONG_SIGNAL_THRESHOLD 比
 *            （迟钝，只认 1010 应答这类持续强信号，且要求持续时长）
 *
 * @note    算法：先估 DC（窗口均值），再算 sum((x-mean)²) / N
 *          不开平方，调用方按语义选门槛比较（见上方两档门槛宏）
 *          栈使用 ~200 字节（100 × uint16_t snapshot 缓冲）
 *          能量/LBT 用能量窗（100 点），与比特周期、扫频频率分析窗（400 点）均解耦；
 *          RMS² 为归一化均方值（除以 N），门槛与窗长无关
 *
 * @retval  去 DC 后均方值（uint32）；未 init 返回 0
 */
uint32_t bsw_adc_ringbuf_calc_rms_sq(void);

#ifdef __cplusplus
}
#endif

#endif /* BSW_ADC_RINGBUF_H */
