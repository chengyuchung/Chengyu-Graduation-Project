/**
 * @file    app_link.c
 * @brief   应用层链路管理模块实现（LINKED 状态）
 *
 * @details
 * 负责 LINKED 状态的生命周期管理：
 * - 进入函数（由 app_node_fsm 的状态进入函数表直接调用）
 * - 运行函数 app_link_run()（由状态机周期调用，持有接收流水线与上行断链检测）
 */

#include "app_link.h"
#include <stdbool.h>
#include "app_node_fsm.h"     /* 节点上下文、hard_id、APP_BFSK_BIT_PERIOD_MS */
#include "app_msg_freq.h"     /* 频点唯一权威源 */
#include "app_frame_handler.h" /* 帧业务处理（LINKED 接收流水线） */
#include "bsw_node_id.h"
#include "bsw_adc_ringbuf.h"
#include "mcal_timer.h"
#include "bsw_proto.h"
#include "bsw_bfsk_demod.h"
#include "bsw_led.h"

/* ============================================================================ */
/* 宏定义                                                                        */
/* ============================================================================ */

/** LINKED 状态下 BFSK 解调超时（ms），与迁移前 app_node_fsm.c 中取值一致 */
#define APP_LINK_DEMOD_TIMEOUT_MS   (5000U)

/**
 * @brief 上行链路静默超时（ms）
 * @details 四个事务标志长时间全为 0 时，判定与上级通信断裂并转 SCAN_LISTEN。
 *          需结合上级心跳/查询周期整定。
 */
#define APP_LINK_UPLINK_LOST_TIMEOUT_MS  (30000U)

/* ============================================================================ */
/* 模块内部状态                                                                   */
/* ============================================================================ */

/** 四标志全静默的起始时刻（QUIET_NOT_STARTED 表示尚未开始计时） */
static uint32_t s_no_activity_since = QUIET_NOT_STARTED;

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

void app_link_enter(uint32_t now_tick)
{
    const app_node_ctx_t *p_ctx = app_node_fsm_get_ctx();

    s_no_activity_since = QUIET_NOT_STARTED;  /* 进入 LINKED 重置静默计时 */

    bsw_adc_ringbuf_disable();
    mcal_timer_ic_start(MCAL_TIMER_TIM1);

    proto_rx_init(p_ctx->hard_id);

    /* 选择活动链路频点：直接取 app_msg_freq 权威源，不再经状态机副本 */
    /* 解调用收侧频对（中继可与发侧不同） */
    const app_freq_pair_t *p_rx_freq = app_msg_freq_rx_pair();

    /* 频点有效性校验 */
    if (!app_msg_freq_is_locked(p_rx_freq))
    {
        bool uplink_valid = app_msg_freq_is_locked(app_msg_freq_uplink());

        /* 收侧频对整体作废（按接收方向选择对应的 clear 接口） */
        if (app_msg_freq_get_rx_dir() == APP_FREQ_DIR_DOWNLINK)
        {
            app_msg_freq_clear_downlink();
        }
        else
        {
            app_msg_freq_clear_uplink();
        }

        if (!app_node_fsm_has_uplink())
        {
            /* 井上节点：保持 LINKED，等待上位机命令 */
            return;
        }
        else
        {
            if (!uplink_valid)
            {
                app_node_fsm_request_state_transition(NODE_SCAN_LISTEN, now_tick);
            }
            return;
        }
    }

    /* 启动 BFSK 解调器（收侧频对） */
    bsw_bfsk_demod_start(p_rx_freq->f0_hz,
                         p_rx_freq->f1_hz,
                         APP_BFSK_BIT_PERIOD_MS,
                         APP_LINK_DEMOD_TIMEOUT_MS,
                         p_ctx->hard_id,
                         now_tick);  /* 传入系统时刻 */
    bsw_led_set_state(LED_STATE_LINKED);
}

void app_link_init(void)
{
    /* 预留：后续可添加链路初始化逻辑 */
}

/* ============================================================================ */
/* LINKED 状态运行逻辑                                                            */
/* ============================================================================ */

/**
 * @brief 处理解调器接收到的 bit 流
 * @param now_tick 当前系统时刻（ms），用于生成时间戳
 * 
 * @details
 *  调用链：demod → proto → frame_handler
 *  1. 取 demod 结果（bit 流）
 *  2. 喂给 proto 状态机（bit → 字节 → 帧）
 *  3. 解析成功后分发给 app_frame_handler
 *  4. 设置标志位
 */
static void _handle_demod_result(uint32_t now_tick)
{
    bsw_bfsk_demod_state_t demod_state = bsw_bfsk_demod_get_state();

    if (demod_state == BSW_BFSK_DEMOD_DONE_OK)
    {
        bsw_bfsk_demod_result_t demod_result;
        if (bsw_bfsk_demod_take_result(&demod_result, now_tick) == BSW_BFSK_DEMOD_OK)
        {
            /* 步骤 1: 初始化协议接收器（首次） */
            static bool s_proto_rx_initialized = false;
            if (!s_proto_rx_initialized)
            {
                proto_rx_init(bsw_node_id_get());
                s_proto_rx_initialized = true;
            }

            /* 步骤 2: 把 bit 流喂给协议层 */
            proto_err_t proto_err = proto_rx_feed_bits(demod_result.bit_buf,
                                                       demod_result.bit_count);
            (void)proto_err;

            /* 步骤 3: 检查协议层是否有解析好的帧 */
            if (proto_rx_get_state() == PROTO_RX_DONE)
            {
                proto_frame_t frame;
                if (proto_rx_take_frame(&frame) == PROTO_ERR_OK)
                {
                    /* 步骤 4: 分发给业务层处理（透传系统时刻） */
                    app_frame_handler_dispatch(&frame, now_tick);

                    /* 步骤 5: 设置标志位（链路活跃） */
                    app_node_fsm_flag_set_rx_up();
                }
            }

            /* 协议层错误处理 */
            if (proto_rx_get_state() == PROTO_RX_ERROR)
            {
                proto_err_t err = proto_rx_get_last_error();
                (void)err;  /* TODO: 错误统计 */
            }
        }
    }
    else if (demod_state == BSW_BFSK_DEMOD_DONE_TIMEOUT)
    {
        bsw_bfsk_demod_stop();
    }
    else if (demod_state == BSW_BFSK_DEMOD_DONE_ERR)
    {
        bsw_bfsk_demod_stop();
    }
}

/**
 * @brief LINKED 状态下的上行断链检测
 * @param now_tick 当前时刻（ms）
 * @return 链路事件（LINK_EVENT_NEED_LISTEN = 需转 SCAN_LISTEN）
 * 
 * @details
 *  【中心化扫频控制】节点不主动进入 SCAN（扫频），但可主动进入 SCAN_LISTEN：
 *  - 场景 A：四个事务标志长时间全为 0（既未收到命令/数据，也未发生转发）
 *             → 与上级通信疑似断裂，转 SCAN_LISTEN 等待上级重新扫频
 *  - 场景 B：其余标志全为 1、仅向上转发失败
 *             → 下级通信正常但无法上达上级，与上级链路断裂，转 SCAN_LISTEN
 */
static LinkEvent_t _detect_link_failure(uint32_t now_tick)
{
    const node_xact_flags_t *f = &app_node_fsm_get_ctx()->flags;

    bool all_clear = (f->flag_rx_up_ok  == 0)
                  && (f->flag_fwd_dn_ok == 0)
                  && (f->flag_rx_dn_ok  == 0)
                  && (f->flag_fwd_up_ok == 0);

    /* 场景 A：全静默，计时超时则判定上行断裂 */
    if (all_clear)
    {
        if (s_no_activity_since == QUIET_NOT_STARTED)
        {
            s_no_activity_since = now_tick;
        }
        else if ((uint32_t)(now_tick - s_no_activity_since) >= APP_LINK_UPLINK_LOST_TIMEOUT_MS)
        {
            return LINK_EVENT_NEED_LISTEN;
        }
        return LINK_EVENT_NONE;
    }

    /* 有活动则重置静默计时 */
    s_no_activity_since = QUIET_NOT_STARTED;

    /* 场景 B：仅向上转发失败（此时其余三项均为 1），仅对存在上级的节点有效 */
    if ((f->flag_rx_up_ok  == FLAG_SET)
        && (f->flag_fwd_dn_ok == FLAG_SET)
        && (f->flag_rx_dn_ok  == FLAG_SET)
        && (f->flag_fwd_up_ok == FLAG_CLEARED)
        && app_node_fsm_has_uplink())
    {
        return LINK_EVENT_NEED_LISTEN;
    }

    return LINK_EVENT_NONE;
}

LinkEvent_t app_link_run(uint32_t now_tick)
{
    /* 步骤 1: 处理解调结果（bit 流 → 帧 → 业务） */
    _handle_demod_result(now_tick);

    /* 步骤 2: 上行断链检测（可能触发转 SCAN_LISTEN） */
    return _detect_link_failure(now_tick);
}
