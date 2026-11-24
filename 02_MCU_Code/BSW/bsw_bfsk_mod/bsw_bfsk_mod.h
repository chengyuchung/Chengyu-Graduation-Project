/**
 * @file    bsw_bfsk_mod.h
 * @brief   BFSK 调制器 - BSW 层
 *
 * @note    与 bsw_bfsk_demod（解调接收）配对，构成井下节点的双向通信：
 *              bsw_bfsk_mod    ── 上行发送帧（回复查询 / 主动告警）
 *              bsw_bfsk_demod  ── 下行接收帧（查询 / 控制）
 *
 * 调制链路：
 *   1. 接收字节流（已打包的帧：bsw_proto.c::proto_frame_pack 输出）
 *   2. 字节 → bit 流（MSB first，协议层定义）
 *   3. bit 流 → 频率切换序列（bit=0 → f0，bit=1 → f1）
 *   4. 通过 bsw_dac_wave 切换 FREQ0/FREQ1 输出
 *   5. 每个 bit 持续 bit_period_ms（协议层统一配置）
 *
 * 功放硬件时序：
 *   - 发送前：开启功放 → 等待 10ms 预热 → 开始发送 bit 流
 *   - 发送中：逐 bit 切换频率（每个 bit 一个比特周期，随扫频推导，当前 200ms）
 *   - 发送后：等待 10ms 冷却 → 关闭功放 → 回到空闲
 *   时序图：
 *     PA_OFF → [10ms] → SENDING (N×比特周期) → [10ms] → PA_OFF
 *             PA_ON                        PA_OFF
 *
 * 频率对来源：
 *   - 从 app_node_fsm 的 s_ctx.cur_freq 注入 f0_dhz / f1_dhz（0.1Hz 单位）
 *   - 与 bsw_bfsk_demod 使用相同的频率对
 *
 * @dependency  bsw_dac_wave     (频率输出硬件抽象)
 *              bsw_power_ctrl (功放电源控制)
 *              mcal_timer     (定时器，控制 bit 持续时间)
 *
 * @usage
 *   bsw_bfsk_mod_init();
 *   // 设置当前频率对（FSM 锁频后）
 *   bsw_bfsk_mod_set_freq(f0_dhz, f1_dhz, bit_period_ms);
 *   // 发送一帧
 *   bsw_bfsk_mod_send(tx_buf, tx_len);
 *   // 主循环中查询状态
 *   if (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE) {
 *       // 发送完成（功放已关闭），可以发下一帧
 *   }
 */

#ifndef BSW_BFSK_MOD_H
#define BSW_BFSK_MOD_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "mcal_syscfg.h"   /* 比特周期（发前监听上限推导基准） */

#include "bsw_proto.h"   /* 依赖协议帧上限做发送缓冲大小的编译期约束 */

/* ========== 调制器状态机 ========== */
typedef enum
{
    BSW_BFSK_MOD_IDLE        = 0,   /**< 空闲，可以发送（功放已关闭）*/
    BSW_BFSK_MOD_LISTEN      = 6,   /**< 发前监听（ADC 采总线能量：安静则发，忙则等待，上限后强制）*/
    BSW_BFSK_MOD_WARMUP      = 1,   /**< 预热中（功放开启，等待 10ms 功放输出稳定）*/
    BSW_BFSK_MOD_SENDING     = 2,   /**< 正在发送 bit 流（功放开启，逐 bit 切频率，每 bit 一个比特周期）*/
    BSW_BFSK_MOD_COOLDOWN    = 3,   /**< 冷却中（所有 bit 已发完，等待 10ms 频率稳定后关闭功放）*/
    BSW_BFSK_MOD_DONE_OK     = 4,   /**< 发送完成（已过期，现在直接回到 IDLE）*/
    BSW_BFSK_MOD_DONE_ERR    = 5,   /**< 发送失败（硬件错误）*/
} bsw_bfsk_mod_state_t;

/* ========== 返回码 ========== */
typedef enum {
    BSW_BFSK_MOD_OK        =  0,
    BSW_BFSK_MOD_ERR_PARAM = -1,   /**< 参数非法（NULL / 长度溢出）*/
    BSW_BFSK_MOD_ERR_STATE = -2,   /**< 状态不允许（正在发送时重复调用）*/
    BSW_BFSK_MOD_ERR_HW    = -3,   /**< 硬件错误（DAC 故障）*/
} bsw_bfsk_mod_ret_t;

/* ========== 发送缓冲区大小 ========== */
#define BSW_BFSK_MOD_MAX_BYTES  64u   /**< 发送缓冲上限（须 >= PROTO_FRAME_MAX）*/

/* 编译期约束：协议层整帧上限不得超过发送缓冲容量。
 * 本头已 include bsw_proto.h，两个宏同处一文件可做预处理比较；
 * 若将来 PROTO_PAYLOAD_MAX / PROTO_FRAME_MAX 增大超过 64，
 * 将在编译期报错，而非上线后发送被 bsw_bfsk_mod_send 以 ERR_PARAM 拒绝。 */
#if PROTO_FRAME_MAX > BSW_BFSK_MOD_MAX_BYTES
#error "PROTO_FRAME_MAX must not exceed BSW_BFSK_MOD_MAX_BYTES (64)"
#endif

/**
 * @brief   发前监听上限（ms）= 13×比特周期（当前 2600ms）：总线仍忙则强制发送
 * @details 避免无限退让导致 ACK 等应答帧被一直扣住，
 *          与对端的等待形成互相锁死。随扫频范围自动推导。
 * @note    公开给上层（app_link）用于链路超时计算：
 *          任一帧发送前的最坏等待即为此值。
 */
#define BSW_BFSK_MOD_LISTEN_MAX_MS   (13U * MCAL_SYS_CFG_BIT_PERIOD_MS)

/* ========== 函数声明 ========== */

/**
 * @brief   初始化 BFSK 调制器
 * @note    1) 初始化内部状态机为 IDLE
 *          2) 注册定时器回调（用于 bit 定时）
 *          3) 不启动硬件
 * @retval  BSW_BFSK_MOD_OK
 */
bsw_bfsk_mod_ret_t bsw_bfsk_mod_init(void);

/**
 * @brief   设置调制频率对和 bit 周期
 * @param   f0_dhz        低频点（0.1Hz 单位，值=Hz×10），对应 bit=0
 * @param   f1_dhz        高频点（0.1Hz 单位，值=Hz×10），对应 bit=1
 * @param   bit_period_ms 每个 bit 持续时间（ms）
 * @retval  BSW_BFSK_MOD_OK / ERR_PARAM
 * @note    必须在 send 之前调用
 *          频率对应与 bsw_dac_wave 的 FREQ0/FREQ1 寄存器
 */
bsw_bfsk_mod_ret_t bsw_bfsk_mod_set_freq(uint16_t f0_dhz,
                                         uint16_t f1_dhz,
                                         uint32_t bit_period_ms);

/**
 * @brief   发送一帧（异步，非阻塞）
 * @param   data     帧字节流（已打包，含转义）
 * @param   len      字节数（1 ~ BSW_BFSK_MOD_MAX_BYTES）
 * @retval  BSW_BFSK_MOD_OK           启动发送（状态进入 LISTEN）
 *          BSW_BFSK_MOD_ERR_PARAM    data=NULL / len=0 / len>MAX
 *          BSW_BFSK_MOD_ERR_STATE    上一帧还在处理中（未回到 IDLE）
 * 
 * @note    1) 拷贝数据到内部缓冲区
 *          2) 状态置 LISTEN（发前监听：总线安静才开功放，忙则等待，上限后强制）
 *          3) bsw_bfsk_mod_run() 会自动推进：LISTEN → WARMUP → SENDING → COOLDOWN → IDLE
 *          4) 应用层通过 bsw_bfsk_mod_get_state() 查询何时完全回到 IDLE
 */
bsw_bfsk_mod_ret_t bsw_bfsk_mod_send(const uint8_t *data, uint16_t len);

/**
 * @brief   主循环钩子：定时器任务 + 状态机推进
 * @param   now_tick    系统时刻（ms），来自 xTaskGetTickCount() 在任务中或 xTaskGetTickCountFromISR() 在 ISR 中
 * @note    需在 app_task 中周期调用（建议 1~10ms）
 * 
 * @details FreeRTOS 兼容性：
 *          使用 FreeRTOS 提供的时间戳而非 HAL_GetTick()，避免 SysTick 冲突
 *          示例：bsw_bfsk_mod_run(xTaskGetTickCount());
 */
void bsw_bfsk_mod_run(uint32_t now_tick);

/**
 * @brief   查询调制器状态
 */
bsw_bfsk_mod_state_t bsw_bfsk_mod_get_state(void);

/**
 * @brief   主动停止发送（异常恢复 / FSM 状态切换时用）
 * @note    1) 立即关闭功放（无论当前处于哪个阶段）
 *          2) 关闭定时器
 *          3) 清空缓冲
 *          4) 状态置 IDLE
 */
bsw_bfsk_mod_ret_t bsw_bfsk_mod_stop(void);

/**
 * @brief   使能/关闭发前监听机制
 * @param   enabled  true = 发送前先监听总线（默认）；
 *                   false = 直接发送（扫频/握手等时序精密阶段用）
 * @note    由状态 entry 切换：app_scan_enter / app_scan_listen_enter 关闭，
 *          app_link_enter 恢复开启
 */
void bsw_bfsk_mod_enable_listen(bool enabled);

/**
 * @brief   查询发前监听机制当前是否使能
 * @return  true = 使能；false = 关闭
 * @note    供调用方做"临时关闭 → 发送 → 恢复"的保存/恢复模式
 */
bool bsw_bfsk_mod_listen_enabled(void);

/* ========== 内部回调（定时器调用，不要在应用层直接调）========== */

/**
 * @brief   定时器回调：每个 bit_period_ms 触发一次
 * @param   now_tick ISR 中获取的当前时刻（来自 xTaskGetTickCountFromISR() 或等效值）
 * @note    由 mcal_timer ISR 注册
 *          本函数负责：取下一个 bit → 切换 DAC 频率 → 推进状态机
 * 
 * @details FreeRTOS 兼容性：
 *          调用者需从 FreeRTOS API 获取时间，避免在 ISR 中调用 HAL_GetTick()
 *          示例：bsw_bfsk_mod_on_bit_timer(xTaskGetTickCountFromISR());
 */
void bsw_bfsk_mod_on_bit_timer(uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* BSW_BFSK_MOD_H */
