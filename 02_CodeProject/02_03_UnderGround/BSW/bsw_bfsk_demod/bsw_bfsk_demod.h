/**
 * @file    bsw_bfsk_demod.h
 * @brief   BFSK 解调器 - BSW 层
 *
 * @note    与 bsw_ad9833（信号发生）配对，构成井下节点的双向通信：
 *              bsw_ad9833      ── 上行回发 / 自载波回显
 *              bsw_bfsk_demod  ── 下行 ACK 接收 / 后续上行数据帧
 *
 * 解调链路（重构后）：
 *   1. TIM1 输入捕获（mcal_timer_ic_*）记录信号相邻跳变时刻
 *   2. 跳变间隔 Δt → 频率 → BFSK bit（Δt≈1/f0 → 0；Δt≈1/f1 → 1）
 *   3. bit 流累积到缓冲区（物理层职责结束）
 *   4. bit 流交给 bsw_proto 解析成帧（协议层职责）
 *   5. 帧对象交给 app_frame_handler 处理业务（应用层职责）
 *
 * 频率对来源：
 *   - 从 s_ctx.cur_freq (app_node_fsm) 注入 f0_hz / f1_hz
 *   - 与 bsw_ad9833 已写入的 FREQ0 / FREQ1 对称
 *
 * @dependency  mcal_timer    (TIM1 输入捕获硬件抽象)
 *              bsw_proto     (bit 流 → 帧对象)
 *              app_node_fsm  (注入 cur_freq + 消费解调结果)
 *
 * @usage
 *   bsw_bfsk_demod_init();
 *   // ...需要收帧时启动（任一频对未锁定传 0 禁用该侧）：
 *   bsw_bfsk_demod_start(uf0, uf1, df0, df1, bit_period_ms, timeout_ms, local_addr, now);
 *   // 主循环中周期驱动，并流式取走各流水线新增 bit 喂给协议层：
 *   bsw_bfsk_demod_run(now);
 *   uint8_t bits[BSW_BFSK_DEMOD_BIT_BUF_SIZE];
 *   uint16_t n = 0;
 *   bsw_bfsk_demod_drain_bits(0, bits, sizeof(bits), &n);
 *   if (n) proto_rx_feed_bits(0, bits, n);   // 帧收齐由 proto 用 TAIL 判定
 */

#ifndef BSW_BFSK_DEMOD_H
#define BSW_BFSK_DEMOD_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ========== 解调器状态机 ========== */
typedef enum {
    BSW_BFSK_DEMOD_IDLE          = 0,   /* 未启动 / 已停止 */
    BSW_BFSK_DEMOD_RUNNING       = 1,   /* 监听中，累积 bit 流 */
    BSW_BFSK_DEMOD_DONE_OK       = 2,   /* 载波静默，采集结束（是否成帧由 proto 判） */
    BSW_BFSK_DEMOD_DONE_TIMEOUT  = 3,   /* 超时未收到完整帧 */
    BSW_BFSK_DEMOD_DONE_ERR      = 4,   /* CRC 错 / 帧格式错 */
    BSW_BFSK_DEMOD_OFF           = 5,   /* 静默关闭后的冷却态，到期自动重开 */
} bsw_bfsk_demod_state_t;

/* ========== 返回码 ========== */
typedef enum {
    BSW_BFSK_DEMOD_OK        =  0,
    BSW_BFSK_DEMOD_ERR_PARAM = -1,   /* 频率参数非法 / 状态不允许 */
    BSW_BFSK_DEMOD_ERR_STATE = -2,   /* 未初始化就调用 / 重复 start */
    BSW_BFSK_DEMOD_ERR_HW    = -3,   /* mcal_timer_ic 启动失败（占位） */
} bsw_bfsk_demod_ret_t;

/* ========== bit 流缓冲容量 ========== */
#define BSW_BFSK_DEMOD_BIT_BUF_SIZE  256u  /* bit 缓冲容量（256 bit），流式 drain 时上层用作缓冲 */

/* ========== 解调器开关配置 ========== */
/*
 * DEMOD_ALWAYS_ON : 解调器是否常开
 *   =1 常开：不进行载波静默检测、无超时兜底；仅在应用层离开 demod 子状态时
 *            由 app 调用 bsw_bfsk_demod_stop() 关闭。
 *   =0 静默检测：连续 DEMOD_SILENCE_TIMEOUT_MS 无载波判定采集结束，关闭解调器，
 *            冷却 DEMOD_OFF_RETRY_MS 后自动重开；同时保留超时兜底。
 */
#define DEMOD_ALWAYS_ON           1

#define DEMOD_SILENCE_TIMEOUT_MS  5000u   /* 无载波静默判定阈值（ms） */
#define DEMOD_OFF_RETRY_MS        3000u   /* 静默关闭后的冷却重开间隔（ms） */

/* ========== 函数声明 ========== */

/**
 * @brief   初始化 BFSK 解调器
 * @note    1) 注册 TIM1 IC 跳变回调到 mcal_timer
 *          2) 内部状态机置 IDLE
 *          3) 不启动硬件采样
 * @retval  BSW_BFSK_DEMOD_OK
 */
bsw_bfsk_demod_ret_t bsw_bfsk_demod_init(void);

/**
 * @brief   启动一次 BFSK 解调监听（上行/下行两套频对并行解调）
 * @param   f0_a_hz        频对 A 低频点（Hz，bit=0），未锁定传 0 表示禁用该侧
 * @param   f1_a_hz        频对 A 高频点（Hz，bit=1）
 * @param   f0_b_hz        频对 B 低频点（Hz，bit=0），未锁定传 0 表示禁用该侧
 * @param   f1_b_hz        频对 B 高频点（Hz，bit=1）
 * @param   bit_period_ms 每个 bit 持续时间（ms），协议层统一配置
 * @param   timeout_ms    监听超时（ms，协议 §4.2.3 给出上限）
 * @param   local_addr    本机地址（用于 ADDR 域早期过滤，物理层不使用）
 * @param   now_tick      当前系统时刻（ms），来自 xTaskGetTickCount()
 * @retval  BSW_BFSK_DEMOD_OK / ERR_PARAM / ERR_STATE
 *
 * @note    1) 启用 TIM1 IC（mcal_timer_ic_start）
 *          2) 清空内部 bit 缓冲
 *          3) 启动超时计时器
 *          4) 状态置 RUNNING
 *          5) 两套频对各自独立分类/窗口化/攒 bit，谁先成帧由上层仲裁
 * 
 * @details FreeRTOS 兼容性：
 *          接收外部传入的 now_tick 参数，避免内部调用 HAL_GetTick()
 *          调用方示例：bsw_bfsk_demod_start(uf0, uf1, df0, df1, 40, 500,
 *                          addr, xTaskGetTickCount());
 *          任一频对未锁定（f0/f1 == 0）即禁用该侧流水线，至少一侧锁定才有效。
 */
bsw_bfsk_demod_ret_t bsw_bfsk_demod_start(uint16_t f0_a_hz,
                                         uint16_t f1_a_hz,
                                         uint16_t f0_b_hz,
                                         uint16_t f1_b_hz,
                                         uint32_t bit_period_ms,
                                         uint32_t timeout_ms,
                                         uint8_t local_addr,
                                         uint32_t now_tick);

/**
 * @brief   主动停止解调（状态机切走 / 复位 / 调试时用）
 * @note    1) 关闭 TIM1 IC
 *          2) 清空缓冲
 *          3) 状态置 IDLE
 */
bsw_bfsk_demod_ret_t bsw_bfsk_demod_stop(void);

/**
 * @brief   主循环钩子：检查超时 / 处理异步事件
 * @param   now_tick    系统时刻（ms），来自 xTaskGetTickCount() 在任务中
 *                      或 xTaskGetTickCountFromISR() 在 ISR 中
 * @note    需在 app_task 10ms 节拍器里调用
 * 
 * @details FreeRTOS 兼容性：
 *          使用 FreeRTOS 提供的时间戳而非 HAL_GetTick()，避免 SysTick 冲突
 *          示例：bsw_bfsk_demod_run(xTaskGetTickCount());
 */
void bsw_bfsk_demod_run(uint32_t now_tick);

/**
 * @brief   查询解调器状态
 */
bsw_bfsk_demod_state_t bsw_bfsk_demod_get_state(void);

/**
 * @brief   流式取走指定流水线已解调的新增 bit（自上次调用以来的增量，逐 bit 交付）
 * @param   pipe_idx      流水线号（0 = 频对 A，1 = 频对 B，见 DEMOD_PIPE_COUNT）
 * @param[out] bit_buf       输出缓冲（每元素存 0/1）
 * @param      buf_bits      输出缓冲容量（bit 数）
 * @param[out] out_bit_count 实际输出 bit 数（0 ≤ n ≤ buf_bits，逐 bit 增量）
 * @retval  BSW_BFSK_DEMOD_OK           成功（无新增时 out_bit_count == 0）
 *          BSW_BFSK_DEMOD_ERR_PARAM    入参 NULL / pipe_idx 越界
 *
 * @note    物理层只负责累加 bit 流；帧是否收齐由协议层 proto_rx_feed_bits 用
 *          HEAD/TAIL 判定。上层在解调 RUNNING 期间周期性 drain 并喂给 proto；
 *          DONE_OK 仅表示“载波静默、采集结束”，不表示帧完整。
 */
bsw_bfsk_demod_ret_t bsw_bfsk_demod_drain_bits(uint8_t pipe_idx,
                                               uint8_t *bit_buf,
                                               uint16_t buf_bits,
                                               uint16_t *out_bit_count);

/* ========== 内部回调（mcal_timer 调用，不要在应用层直接调） ========== */

/**
 * @brief   TIM1 IC 中断回调：每次信号跳变触发
 * @param   tick_us    跳变发生的时刻（μs，由 TIM1 CCR 换算）
 * @note    由 mcal_timer_ic_register_callback() 注册
 *          本函数决定 Δt → bit → 帧累积
 */
void bsw_bfsk_demod_on_ic_edge(uint32_t tick_us);

#ifdef __cplusplus
}
#endif

#endif /* BSW_BFSK_DEMOD_H */
