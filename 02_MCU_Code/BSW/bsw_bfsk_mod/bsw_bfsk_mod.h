/**
 * @file    bsw_bfsk_mod.h
 * @brief   BFSK 调制器 - BSW 层（纯波形引擎）
 *
 * @note    与 bsw_bfsk_demod（解调接收）配对，构成井下节点的双向通信：
 *              bsw_bfsk_mod    ── 上行发送帧（回复查询 / 主动告警）
 *              bsw_bfsk_demod  ── 下行接收帧（查询 / 控制）
 *
 * 半双工约定：节点任一时刻要么解调、要么调制，二者互斥。
 *   本模块只负责"把已打包的帧调制成波形输出"，不触碰 ADC、不做发前监听。
 *   发前监听（LBT）与"先停解调再发送"的互锁由应用层（app_msg_send /
 *   app_link）统一编排；调制器仅在 IDLE 时接受 send()。
 *
 * 调制链路：
 *   1. 接收字节流（已打包的帧：bsw_proto.c::proto_frame_pack 输出）
 *   2. 字节 → bit 流（MSB first，协议层定义）
 *   3. bit 流 → 频率切换序列（bit=0 → f0，bit=1 → f1）
 *   4. 通过 bsw_dac_wave 切换 FREQ0/FREQ1 输出
 *   5. 每个 bit 持续 bit_period_ms（协议层统一配置）
 *
 * 功放硬件时序：
 *   - 发送前：开启功放 → 等待 60ms 预热 → 开始发送 bit 流
 *   - 发送中：逐 bit 切换频率（每个 bit 一个比特周期，随扫频推导，当前 200ms）
 *   - 发送后：等待冷却载波（随扫频推导，当前 60ms）→ 关闭功放 → 回到空闲
 *   时序图：
 *     PA_OFF → [60ms预热] → SENDING (N×比特周期) → [冷却载波] → PA_OFF
 *             PA_ON                              PA_OFF
 *
 * 频率对来源：
 *   - 从 app_node_fsm 的 s_ctx.cur_freq 注入 f0_dhz / f1_dhz（0.1Hz 单位）
 *   - 与 bsw_bfsk_demod 使用相同的频率对
 *
 * @dependency  bsw_dac_wave     (频率输出硬件抽象)
 *              bsw_power_ctrl (功放电源控制)
 *
 * @usage
 *   bsw_bfsk_mod_init();
 *   // 设置当前频率对（FSM 锁频后）
 *   bsw_bfsk_mod_set_freq(f0_dhz, f1_dhz, bit_period_ms);
 *   // 发送一帧（应用层须先停解调）
 *   bsw_bfsk_mod_send(tx_buf, tx_len);
 *   // 主循环中推进状态机并查询何时发完
 *   bsw_bfsk_mod_run(now);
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
#include "mcal_syscfg.h"   /* 系统配置（比特周期等） */

#include "bsw_proto.h"   /* 依赖协议帧上限做发送缓冲大小的编译期约束 */

/* ========== 调制器状态机（4 态纯波形引擎）========== */
typedef enum
{
    BSW_BFSK_MOD_IDLE        = 0,   /**< 空闲，可以发送（功放已关闭）*/
    BSW_BFSK_MOD_WARMUP      = 1,   /**< 预热中（功放开启，等待 60ms 功放输出稳定）*/
    BSW_BFSK_MOD_SENDING     = 2,   /**< 正在发送 bit 流（功放开启，逐 bit 切频率，每 bit 一个比特周期）*/
    BSW_BFSK_MOD_COOLDOWN    = 3,   /**< 冷却中（所有 bit 已发完，保持末位载波供接收端解调末 bit，随后关闭功放）*/
} bsw_bfsk_mod_state_t;

/* ========== 返回码 ========== */
typedef enum {
    BSW_BFSK_MOD_OK        =  0,
    BSW_BFSK_MOD_ERR_PARAM = -1,   /**< 参数非法（NULL / 长度溢出）*/
    BSW_BFSK_MOD_ERR_STATE = -2,   /**< 状态不允许（正在发送时重复调用）*/
    BSW_BFSK_MOD_ERR_HW    = -3,   /**< 硬件错误（DAC 唤醒失败 / 功放开启失败）*/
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

/* ========== 函数声明 ========== */

/**
 * @brief   初始化 BFSK 调制器
 * @note    1) 初始化内部状态机为 IDLE
 *          2) 不启动硬件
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
 * @retval  BSW_BFSK_MOD_OK           启动发送（状态进入 WARMUP）
 *          BSW_BFSK_MOD_ERR_PARAM    data=NULL / len=0 / len>MAX
 *          BSW_BFSK_MOD_ERR_STATE    上一帧还在处理中（未回到 IDLE）
 *          BSW_BFSK_MOD_ERR_HW       DAC 唤醒失败 / 功放开启失败（未进入 WARMUP，
 *                                    状态保持 IDLE，调用方应保留帧重试）
 *
 * @note    1) 拷贝数据到内部缓冲区
 *          2) 唤醒 DAC、开启功放成功才置 WARMUP；任一失败返回 ERR_HW 且保持 IDLE
 *          3) bsw_bfsk_mod_run() 自动推进：WARMUP → SENDING → COOLDOWN → IDLE
 *          4) 应用层通过 bsw_bfsk_mod_get_state() 查询何时完全回到 IDLE
 *          5) 半双工互锁由调用方保证：发送前须先停解调（app_msg_receive_stop）
 */
bsw_bfsk_mod_ret_t bsw_bfsk_mod_send(const uint8_t *data, uint16_t len);

/**
 * @brief   主循环钩子：状态机推进
 * @param   now_tick    系统时刻（ms），来自 xTaskGetTickCount()
 * @note    需在 Fsm 任务中周期调用（建议 1~10ms）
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
 *          2) 清空缓冲
 *          3) 状态置 IDLE
 */
bsw_bfsk_mod_ret_t bsw_bfsk_mod_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* BSW_BFSK_MOD_H */
