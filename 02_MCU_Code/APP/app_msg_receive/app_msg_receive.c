/**
 * @file    app_msg_receive.c
 * @brief   消息接收模块实现 - 解调驱动、协议喂帧与取帧
 *
 * 实现说明（与 app_msg_send 对称的接收侧原语）：
 *   - start()  复位双通道协议层 + 停解调 + 启动双频对解调，从任意状态安全重启
 *   - run()    驱动解调器、按流水线流式喂 bit、仲裁双通道结果，仅上报事件
 *   - stop()   主动停解调，是「发射前必须停收」这一半双工约束的执行点
 *   - take_frame / last_error / take_failed_src 透传仲裁胜出通道的协议层接口
 *
 * 本模块仅维护一个静态「胜出通道」标记（s_active_channel）供 take/last_error
 * 定位，不缓存帧、不做业务判断，纯编排 bsw_bfsk_demod 与 bsw_proto。
 */

#include "app_msg_receive.h"

#include <stddef.h>            /* NULL */
#include "bsw_bfsk_demod.h"   /* 解调器 + BSW_BFSK_DEMOD_BIT_BUF_SIZE */
#include "bsw_bfsk_mod.h"     /* 半双工互锁守卫：调制器忙时拒绝启动解调 */
#include "bsw_log.h"          /* 诊断日志 */

/* 仲裁胜出通道：run() 里据双通道状态置位，take_frame/last_error 据此定位 */
static uint8_t s_active_channel = 0u;

/* 本机地址缓存：run() 里某通道物理复位/溢出时复位对应协议层通道用 */
static uint8_t s_local_addr = 0u;

/* 半双工守卫拒启日志限频间隔（ms）：坏帧密集重启解调时防刷屏 */
#define APP_MSG_RX_GUARD_LOG_INTERVAL_MS  (1000U)

/* 上次守卫拒启日志时刻（ms）：限频用 */
static uint32_t s_guard_log_tick = 0u;

/* ========== 公共 API 实现 ========== */

void app_msg_receive_start(uint16_t f0_a_dhz, uint16_t f1_a_dhz,
                           uint16_t f0_b_dhz, uint16_t f1_b_dhz,
                           uint32_t bit_period_ms,
                           uint8_t local_addr, uint32_t now_tick)
{
    /* 半双工互锁守卫：调制器非 IDLE（预热/发送/冷却）时拒绝启动解调，
     * 防止边发边收自采。唯一发送点 try_start 已先停解调，此为双向防御。 */
    if (bsw_bfsk_mod_get_state() != BSW_BFSK_MOD_IDLE) {
        if ((now_tick - s_guard_log_tick) >= APP_MSG_RX_GUARD_LOG_INTERVAL_MS)
        {
            s_guard_log_tick = now_tick;
            bsw_log("[MSG_RX] start reject: mod busy\r\n");
        }
        return;
    }

    s_local_addr = local_addr;   /* 缓存供 run() 物理复位/溢出时复位对应通道协议层 */

    /* ① 复位双通道协议层：丢弃残留半帧（proto_rx_init 会清各自接收状态） */
    (void)proto_rx_init(0u, local_addr);
    (void)proto_rx_init(1u, local_addr);

    /* ② 无条件停解调回 IDLE（兼容 DONE/RUNNING 各态），再以双频对启动 */
    (void)bsw_bfsk_demod_stop();
    (void)bsw_bfsk_demod_start(f0_a_dhz, f1_a_dhz,
                               f0_b_dhz, f1_b_dhz,
                               bit_period_ms,
                               local_addr, now_tick);
}

void app_msg_receive_stop(void)
{
    (void)bsw_bfsk_demod_stop();
}

msg_receive_event_t app_msg_receive_run(uint32_t now_tick)
{
    /* 驱动解调器：持续监听（无自动关闭，仅 stop() 可关） */
    bsw_bfsk_demod_run(now_tick);

    /* 双流水线并行泵：各自 drain 新增 bit 喂给对应协议层通道 */
    uint8_t bits[BSW_BFSK_DEMOD_BIT_BUF_SIZE];
    for (uint8_t ch = 0u; ch < PROTO_RX_CHANNEL_COUNT; ++ch)
    {
        uint16_t n_bits = 0;
        bool session_reset = false;
        if (bsw_bfsk_demod_drain_bits(ch, bits, sizeof(bits), &n_bits, &session_reset)
            == BSW_BFSK_DEMOD_OK)
        {
            if (session_reset)
            {
                /* UNKNOWN/长间隙/溢出只复位对应通道的非终态半帧。
                 * DONE/ERROR 是待上层取走的完整结果，不能被另一路或后续物理复位吞掉。 */
                proto_rx_state_t state = proto_rx_get_state(ch);
                if ((state != PROTO_RX_DONE) && (state != PROTO_RX_ERROR))
                {
                    (void)proto_rx_init(ch, s_local_addr);
                }
            }
            if (n_bits > 0u)
            {
                (void)proto_rx_feed_bits(ch, bits, n_bits);
            }
        }
    }

    /* 仲裁：任一通道收齐整帧 → FRAME；两通道都收齐（频对相同）优先取通道 0 */
    if (proto_rx_get_state(0u) == PROTO_RX_DONE)
    {
        s_active_channel = 0u;
        return MSG_RECEIVE_EVENT_FRAME;
    }
    if (proto_rx_get_state(1u) == PROTO_RX_DONE)
    {
        s_active_channel = 1u;
        return MSG_RECEIVE_EVENT_FRAME;
    }

    /* 协议层解析出错（CRC 等）→ ERROR，记录出错通道供 last_error 定位 */
    if (proto_rx_get_state(0u) == PROTO_RX_ERROR)
    {
        s_active_channel = 0u;
        return MSG_RECEIVE_EVENT_ERROR;
    }
    if (proto_rx_get_state(1u) == PROTO_RX_ERROR)
    {
        s_active_channel = 1u;
        return MSG_RECEIVE_EVENT_ERROR;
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
    return proto_rx_take_frame(s_active_channel, out);
}

proto_err_t app_msg_receive_last_error(void)
{
    return proto_rx_get_last_error(s_active_channel);
}

proto_err_t app_msg_receive_take_failed_src(uint8_t *p_src)
{
    return proto_rx_take_failed_src(s_active_channel, p_src);
}
