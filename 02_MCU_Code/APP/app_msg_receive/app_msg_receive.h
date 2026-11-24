/**
 * @file    app_msg_receive.h
 * @brief   消息接收模块 - 管理解调驱动、协议喂帧与取帧
 *
 * 职责描述：
 *   - 驱动 BFSK 解调器（run），流式取 bit 喂给协议层
 *   - 收敛「启动/停止/重启」三段式解调会话管理
 *   - 以事件方式上报接收结果（收齐 / 解析出错 / 会话结束）
 *   - 提供取帧与错误码查询接口
 *
 * 分层关系（与 app_msg_send 对称）：
 *   app_link / app_scan_listen / app_scan（各状态机）
 *       ↓ 调用
 *   app_msg_receive（本模块）← 解调驱动 + 协议喂帧 + 取帧
 *       ↓ 调用 bsw_bfsk_demod_run / drain_bits
 *   bsw_bfsk_demod（解调物理层）
 *       ↓ 调用 proto_rx_feed_bits / take_frame / get_last_error
 *   bsw_proto（协议层收帧：bit 流 → 帧对象）
 *
 * 设计约定（与发送侧对齐：先取帧、stop 外置）：
 *   - 本模块不做任何「收完这一帧之后该干什么」的业务判断；
 *   - run() 只驱动解调 + 喂协议层 + 上报结果事件，不自动停解调、不缓存帧；
 *   - 取帧由调用方在收到 FRAME 事件后显式调 take_frame()（透传 proto 取帧）；
 *   - 停止是调用方的显式动作：离开接收 / 发射前必须调 stop()；
 *   - 频点/码元周期/本机地址均由调用方传入；deadline、事件上报、
 *     dispatch 时机与转发方向切换全部留在调用方。
 *
 * @dependency  bsw_proto.h        (proto_frame_t / proto_err_t)
 *              bsw_bfsk_demod.h   (解调器状态机)
 */

#ifndef APP_MSG_RECEIVE_H
#define APP_MSG_RECEIVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "bsw_proto.h"

/* ========== 接收事件定义 ========== */

/**
 * @brief 消息接收模块运行结果事件
 */
typedef enum
{
    MSG_RECEIVE_EVENT_NONE         = 0,   /* 继续接收中，本 tick 无结果 */
    MSG_RECEIVE_EVENT_FRAME        = 1,   /* 整帧收齐，可调用 take_frame 取走 */
    MSG_RECEIVE_EVENT_ERROR        = 2,   /* 协议层解析出错（CRC 等），半帧已丢弃 */
    MSG_RECEIVE_EVENT_SESSION_END  = 3,   /* 解调异常终止（bit 缓冲满），未凑齐整帧 */
} msg_receive_event_t;

/* ========== 公共 API ========== */

/**
 * @brief 启动一次接收会话（内部统一执行双通道 proto_rx_init + demod_stop + demod_start）
 * @param f0_a_dhz      频对 A 低频点（0.1Hz 单位，bit=0），未锁定传 0 表示禁用该侧
 * @param f1_a_dhz      频对 A 高频点（0.1Hz 单位，bit=1）
 * @param f0_b_dhz      频对 B 低频点（0.1Hz 单位，bit=0），未锁定传 0 表示禁用该侧
 * @param f1_b_dhz      频对 B 高频点（0.1Hz 单位，bit=1）
 * @param bit_period_ms 每 bit 持续时间（ms）
 * @param local_addr    本机地址（ADDR 域早期过滤用）
 * @param now_tick      当前时刻（ms）
 *
 * @note 从任意状态（含上一会话残留）都能安全重启：内部先 stop 再 start。
 * @note 频点来源差异由调用方消化（app_link 传 uplink/downlink 两套频对，
 *       app_scan_listen 传握手频对、app_scan 传 downlink，均只启一侧），
 *       本模块只认裸 f0/f1。
 * @note 频点是否锁定由调用方自行判定：未锁定的一侧传 0，由解调器禁用该流水线。
 */
void app_msg_receive_start(uint16_t f0_a_dhz, uint16_t f1_a_dhz,
                           uint16_t f0_b_dhz, uint16_t f1_b_dhz,
                           uint32_t bit_period_ms,
                           uint8_t local_addr, uint32_t now_tick);

/**
 * @brief 主动停止接收（状态机切走 / 发射前 / 复位时用）
 * @note  半双工共享同一根线的约束：任何 mod_send（发射）之前必须先停解调，
 *        否则发射波形会被解调器采到（自采）。本函数即该约束的显式执行点。
 */
void app_msg_receive_stop(void);

/**
 * @brief 周期驱动：喂 bit 给协议层并上报结果（不自动停、不缓存帧）
 * @param now_tick  当前时刻（ms）
 * @return msg_receive_event_t 本 tick 的接收结果
 *
 * @details 内部顺序（镜像三处既有流水线，双通道并行 + 仲裁）：
 *   - bsw_bfsk_demod_run(now)
 *   - 对每个通道 bsw_bfsk_demod_drain_bits(ch) → proto_rx_feed_bits(ch)
 *   - 任一通道 proto_rx_get_state() == PROTO_RX_DONE
 *         → 置胜出通道，返回 MSG_RECEIVE_EVENT_FRAME（不停解调、不取帧）
 *   - 任一通道 proto_rx_get_state() == PROTO_RX_ERROR
 *         → 置出错通道，返回 MSG_RECEIVE_EVENT_ERROR
 *   - 解调异常终止（DONE_ERR）
 *         → 返回 MSG_RECEIVE_EVENT_SESSION_END
 *   - 其余 → MSG_RECEIVE_EVENT_NONE
 *
 * @note 收到 FRAME 后调用方须先 take_frame 再 stop()/start()；本函数是唯一
 *       喂帧入口，两次 FRAME 之间不会有新 bit 污染协议层。
 */
msg_receive_event_t app_msg_receive_run(uint32_t now_tick);

/**
 * @brief 取走当前已收齐的帧（仅在 run() 返回 MSG_RECEIVE_EVENT_FRAME 时有效）
 * @param out  输出帧
 * @return proto_err_t - PROTO_ERR_OK 成功；否则错误
 * @note  直接透传 proto_rx_take_frame()，本模块不缓存帧。
 */
proto_err_t app_msg_receive_take_frame(proto_frame_t *out);

/**
 * @brief 取 CRC 失败帧的来源地址（仅在 run() 上报 MSG_RECEIVE_EVENT_ERROR 时有效）
 * @param p_src  输出：失败帧的 SRC 地址（尽力而为，可能被噪声打坏）
 * @return proto_err_t - PROTO_ERR_OK 成功
 * @note  直接透传 proto_rx_take_failed_src()
 */
proto_err_t app_msg_receive_take_failed_src(uint8_t *p_src);

/**
 * @brief 取最近一次协议层解析错误码（仅在 run() 返回 MSG_RECEIVE_EVENT_ERROR 时有效）
 * @return proto_err_t 错误码
 * @note  直接透传 proto_rx_get_last_error()。
 */
proto_err_t app_msg_receive_last_error(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MSG_RECEIVE_H */
