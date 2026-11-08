/**
 * @file    app_msg_receive.c
 * @brief   消息接收模块实现 - 解调驱动、协议喂帧与取帧
 *
 * 实现说明（与 app_msg_send 对称的接收侧原语）：
 *   - start()  复位协议层 + 停解调 + 启动解调，从任意状态安全重启
 *   - run()    驱动解调器、流式喂 bit，仅上报事件（不停机、不缓存帧）
 *   - stop()   主动停解调，是「发射前必须停收」这一半双工约束的执行点
 *   - take_frame / last_error 透传协议层接口
 *
 * 本模块无内部缓冲状态（发送侧 app_msg_send 因含发送缓冲所以有 init，本模块
 * 因此不需要），纯编排 bsw_bfsk_demod 与 bsw_proto，不带任何业务判断。
 */

#include "app_msg_receive.h"

#include <stddef.h>            /* NULL */
#include "bsw_bfsk_demod.h"   /* 解调器 + BSW_BFSK_DEMOD_BIT_BUF_SIZE */

/* ========== 公共 API 实现 ========== */

void app_msg_receive_start(uint16_t f0_hz, uint16_t f1_hz,
                           uint32_t bit_period_ms, uint32_t timeout_ms,
                           uint8_t local_addr, uint32_t now_tick)
{
    /* ① 复位协议层：丢弃残留半帧（proto_rx_init 会清内部接收状态） */
    (void)proto_rx_init(local_addr);

    /* ② 无条件停解调回 IDLE（兼容 DONE/RUNNING 各态），再启动 */
    (void)bsw_bfsk_demod_stop();
    (void)bsw_bfsk_demod_start(f0_hz, f1_hz,
                               bit_period_ms, timeout_ms,
                               local_addr, now_tick);
}

void app_msg_receive_stop(void)
{
    (void)bsw_bfsk_demod_stop();
}

msg_receive_event_t app_msg_receive_run(uint32_t now_tick)
{
    /* 驱动解调器：推进载波静默采集结束(DONE_OK)/超时(DONE_TIMEOUT)判定 */
    bsw_bfsk_demod_run(now_tick);

    /* 流式取走新增 bit 喂给协议层；帧收齐由 proto 用 HEAD/TAIL 判定 */
    uint8_t bits[BSW_BFSK_DEMOD_BIT_BUF_SIZE];
    uint16_t n_bits = 0;
    if ((bsw_bfsk_demod_drain_bits(bits, sizeof(bits), &n_bits) == BSW_BFSK_DEMOD_OK)
        && (n_bits > 0u))
    {
        (void)proto_rx_feed_bits(bits, n_bits);
    }

    /* 整帧收齐 → 上报 FRAME。不停解调、不取帧，交给调用方 take + stop */
    if (proto_rx_get_state() == PROTO_RX_DONE)
    {
        return MSG_RECEIVE_EVENT_FRAME;
    }

    /* 协议层解析出错（CRC 等）→ 上报 ERROR */
    if (proto_rx_get_state() == PROTO_RX_ERROR)
    {
        return MSG_RECEIVE_EVENT_ERROR;
    }

    /* 解调会话已结束（静默/超时/错误），但帧仍未凑齐 → 上报 SESSION_END */
    bsw_bfsk_demod_state_t demod_state = bsw_bfsk_demod_get_state();
    if ((demod_state == BSW_BFSK_DEMOD_DONE_OK)
        || (demod_state == BSW_BFSK_DEMOD_DONE_TIMEOUT)
        || (demod_state == BSW_BFSK_DEMOD_DONE_ERR))
    {
        return MSG_RECEIVE_EVENT_SESSION_END;
    }

    /* 其余情况：继续接收 */
    return MSG_RECEIVE_EVENT_NONE;
}

proto_err_t app_msg_receive_take_frame(proto_frame_t *out)
{
    if (out == NULL)
    {
        return PROTO_ERR_BUF_TOO_SMALL;  /* 入参 NULL */
    }
    return proto_rx_take_frame(out);
}

proto_err_t app_msg_receive_last_error(void)
{
    return proto_rx_get_last_error();
}

proto_err_t app_msg_receive_take_failed_src(uint8_t *p_src)
{
    return proto_rx_take_failed_src(p_src);
}

