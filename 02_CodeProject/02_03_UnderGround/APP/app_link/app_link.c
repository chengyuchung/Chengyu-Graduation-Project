/**
 * @file    app_link.c
 * @brief   应用层链路管理模块实现（LINKED 状态）
 *
 * @details
 * 负责 LINKED 状态的生命周期管理，并把一帧数据的完整处理拆成三阶段子状态机：
 * - LINK_PHASE_DEMOD   ：解调，接收 BFSK 帧并还原成协议帧
 * - LINK_PHASE_PROCESS ：处理，识别帧类型、业务逻辑处理（含转发/回复）
 * - LINK_PHASE_MOD     ：调制，等发射机发完回复/转发帧后，重启解调
 *
 * 子阶段推进全部在本模块内部完成，对外只上报 LinkEvent_t（主状态转移）。
 */

#include "app_link.h"
#include <stdbool.h>
#include "app_node_fsm.h"       /* 节点上下文、hard_id、APP_BFSK_BIT_PERIOD_MS */
#include "app_msg_freq.h"       /* 频点唯一权威源 */
#include "app_frame_handler.h"  /* 帧业务处理（LINKED 接收流水线） */
#include "bsw_adc_ringbuf.h"
#include "mcal_timer.h"
#include "bsw_proto.h"
#include "bsw_bfsk_demod.h"
#include "bsw_bfsk_mod.h"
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

/**
 * @brief 调制阶段"发射机发完回复/转发帧"的最大等待（ms）
 * @details 最坏一帧 80 字节 × 8 bit × 40ms = 25600ms，再加预热/冷却各 10ms，
 *          取整 26000ms。
 *          为什么需要兜底：调制器状态机靠 bsw_bfsk_mod_run() 推进，若周期任务
 *          尚未接线，get_state() 永远不会回到 IDLE，没兜底就会把 LINKED 卡死。
 */
#define LINK_MOD_TX_DONE_MAX_MS    (26000U)

/* ============================================================================ */
/* 模块内部状态                                                                   */
/* ============================================================================ */

/** LINKED 子状态机上下文 */
typedef struct {
    link_phase_t phase;              /* 当前子阶段（解调/处理/调制） */
    uint32_t     phase_enter_tick;   /* 进入当前子阶段的时刻（ms） */

    uint16_t     rx_f0_hz;           /* 接收（解调）低频点缓存 */
    uint16_t     rx_f1_hz;           /* 接收（解调）高频点缓存 */
    uint8_t      hard_id;            /* 本机地址缓存 */

    proto_frame_t pending_frame;        /* 解调还原出的待处理帧 */
    bool          pending_frame_valid;  /* 待处理帧是否有效 */

    uint32_t     no_activity_since;  /* 四标志全静默起始时刻（QUIET_NOT_STARTED=0 表示未开始） */
    uint32_t     mod_wait_deadline;  /* 调制阶段等待发射机回 IDLE 的兜底 deadline */
} link_ctx_t;

static link_ctx_t s_ctx;

/* ============================================================================ */
/* 子阶段推进辅助                                                                 */
/* ============================================================================ */

/**
 * @brief 切换子阶段并记录进入时刻
 * @param phase 目标子阶段
 * @param now_tick 当前时刻（ms）
 *
 * @details 进入 LINK_PHASE_MOD 时设置调制等待 deadline：
 *          LINKED 解调会立即操作 AD9833，若功放还在发帧，两边抢同一颗 DDS，
 *          下一帧必然损坏，故必须等发射机发完回到 IDLE。
 */
static void _set_phase(link_phase_t phase, uint32_t now_tick)
{
    s_ctx.phase            = phase;
    s_ctx.phase_enter_tick = now_tick;

    if (phase == LINK_PHASE_MOD)
    {
        s_ctx.mod_wait_deadline = now_tick + LINK_MOD_TX_DONE_MAX_MS;
    }
}

/**
 * @brief 用缓存的频对与本机地址重启一次解调监听
 * @param now_tick 当前时刻（ms）
 *
 * @note 同时复位协议层（丢弃残留半帧）与解调器（stop 无条件回 IDLE，
 *       兼容 DONE/RUNNING 各态），保证从任意状态都能安全重启。
 */
static void _restart_demod(uint32_t now_tick)
{
    proto_rx_init(s_ctx.hard_id);
    (void)bsw_bfsk_demod_stop();

    (void)bsw_bfsk_demod_start(s_ctx.rx_f0_hz,
                               s_ctx.rx_f1_hz,
                               APP_BFSK_BIT_PERIOD_MS,
                               APP_LINK_DEMOD_TIMEOUT_MS,
                               s_ctx.hard_id,
                               now_tick);
}

/* ============================================================================ */
/* 子阶段运行逻辑                                                                 */
/* ============================================================================ */

/**
 * @brief DEMOD 子阶段：流式取 bit 喂协议层 → 协议层判帧收齐 → 转 PROCESS
 * @param now_tick 当前时刻（ms）
 */
static void _run_demod(uint32_t now_tick)
{
    /* 驱动解调器：推进载波静默采集结束(DONE_OK)/超时(DONE_TIMEOUT)判定 */
    bsw_bfsk_demod_run(now_tick);

    /* 流式取走新增的完整字节 bit，喂给协议层；帧收齐由 proto 用 HEAD/TAIL 判定 */
    uint8_t bits[BSW_BFSK_DEMOD_BIT_BUF_SIZE];
    uint16_t n_bits = 0;
    if ((bsw_bfsk_demod_drain_bits(bits, sizeof(bits), &n_bits) == BSW_BFSK_DEMOD_OK)
        && (n_bits > 0u))
    {
        (void)proto_rx_feed_bits(bits, n_bits);
    }

    /* 协议层帧收齐 → 停解调，取帧，转 PROCESS */
    if (proto_rx_get_state() == PROTO_RX_DONE)
    {
        (void)bsw_bfsk_demod_stop();

        proto_frame_t frame;
        if (proto_rx_take_frame(&frame) == PROTO_ERR_OK)
        {
            s_ctx.pending_frame       = frame;
            s_ctx.pending_frame_valid = true;
            _set_phase(LINK_PHASE_PROCESS, now_tick);
        }
        return;
    }

    /* 协议层解析出错（CRC 等）→ 记录错误码并重启解调等下一帧 */
    if (proto_rx_get_state() == PROTO_RX_ERROR)
    {
        (void)proto_rx_get_last_error();
        _restart_demod(now_tick);
        return;
    }

    /* 解调会话已结束（静默/超时/错误），但帧仍未凑齐 → 丢弃半帧，重启等下一帧 */
    bsw_bfsk_demod_state_t demod_state = bsw_bfsk_demod_get_state();
    if ((demod_state == BSW_BFSK_DEMOD_DONE_OK)
        || (demod_state == BSW_BFSK_DEMOD_DONE_TIMEOUT)
        || (demod_state == BSW_BFSK_DEMOD_DONE_ERR))
    {
        _restart_demod(now_tick);
        return;
    }

    /* 其余情况：继续接收 */
}

/**
 * @brief PROCESS 子阶段：帧业务处理 + 置上行接收标志 → 转 MOD
 * @param now_tick 当前时刻（ms）
 */
static void _run_process(uint32_t now_tick)
{
    if (!s_ctx.pending_frame_valid)
    {
        /* 异常路径：无待处理帧，直接回到解调 */
        _set_phase(LINK_PHASE_DEMOD, now_tick);
        return;
    }

    /* 帧业务处理：识别帧类型 → 业务逻辑 → 组装回复/转发帧 → 调制发送 */
    (void)app_frame_handler_dispatch(&s_ctx.pending_frame, now_tick);

    /* 链路活跃标记（保持原有语义） */
    app_node_fsm_flag_set_rx_up();

    s_ctx.pending_frame_valid = false;
    _set_phase(LINK_PHASE_MOD, now_tick);
}

/**
 * @brief MOD 子阶段：等发射机发完回复/转发帧 → 重启解调 → 转 DEMOD
 * @param now_tick 当前时刻（ms）
 */
static void _run_mod(uint32_t now_tick)
{
    bool tx_done = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE);
    bool expired = ((int32_t)(now_tick - s_ctx.mod_wait_deadline) >= 0);

    if (tx_done || expired)
    {
        /* 兜底到期而发射机未回 IDLE：stop() = 立即关功放 + 清缓冲 +
         * 状态强制回 IDLE，避免功放残留输出污染即将重启的解调，
         * 同时保证后续回复/转发帧的 mod_send() 不被 ERR_STATE 拒绝 */
        if (!tx_done)
        {
            (void)bsw_bfsk_mod_stop();
        }
        _restart_demod(now_tick);
        _set_phase(LINK_PHASE_DEMOD, now_tick);
    }
}

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

link_phase_t app_link_get_phase(void)
{
    return s_ctx.phase;
}

void app_link_enter(uint32_t now_tick)
{
    const app_node_ctx_t *p_ctx = app_node_fsm_get_ctx();

    /* 复位子状态机上下文：静默计时、待处理帧、本机地址，并回到解调子阶段 */
    s_ctx.no_activity_since   = QUIET_NOT_STARTED;
    s_ctx.pending_frame_valid = false;
    s_ctx.hard_id             = p_ctx->hard_id;
    _set_phase(LINK_PHASE_DEMOD, now_tick);

    bsw_adc_ringbuf_disable();
    mcal_timer_ic_start(MCAL_TIMER_TIM1);

    /* 选择活动链路频点：直接取 app_msg_freq 权威源，不再经状态机副本 */
    const app_freq_pair_t *p_rx_freq = app_msg_freq_rx_pair();

    /* 频点有效性校验：无效时不启动解调器，交由 app_link_run() 上报
     * LINK_EVENT_NEED_LISTEN，清频点与转 SCAN_LISTEN 由状态机统一执行 */
    if (!app_msg_freq_is_locked(p_rx_freq))
    {
        return;
    }

    /* 缓存接收频对并启动解调器 */
    s_ctx.rx_f0_hz = p_rx_freq->f0_hz;
    s_ctx.rx_f1_hz = p_rx_freq->f1_hz;

    _restart_demod(now_tick);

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
 *  - 场景 C：接收方向频点无效（进场未锁定 / 运行中被作废），且有上级且
 *             上行频点也无效 → 与上级断链，转 SCAN_LISTEN
 */
static LinkEvent_t _detect_link_failure(uint32_t now_tick)
{
    const node_xact_flags_t *f = &app_node_fsm_get_ctx()->flags;

    /* 场景 C：接收方向频点无效（进场未锁定 / 运行中被作废）
     * 仅对有上级且上行频点也无效的节点生效 → 与上级断链，回 SCAN_LISTEN。
     * 井上节点（无上级）保持 LINKED 等上位机命令，不在此上报。 */
    if (!app_msg_freq_is_locked(app_msg_freq_rx_pair()))
    {
        if (app_node_fsm_has_uplink()
            && !app_msg_freq_is_locked(app_msg_freq_uplink()))
        {
            return LINK_EVENT_NEED_LISTEN;
        }
    }

    bool all_clear = (f->flag_rx_up_ok  == 0)
                  && (f->flag_fwd_dn_ok == 0)
                  && (f->flag_rx_dn_ok  == 0)
                  && (f->flag_fwd_up_ok == 0);

    /* 场景 A：全静默，计时超时则判定上行断裂 */
    if (all_clear)
    {
        if (s_ctx.no_activity_since == QUIET_NOT_STARTED)
        {
            s_ctx.no_activity_since = now_tick;
        }
        else if ((uint32_t)(now_tick - s_ctx.no_activity_since) >= APP_LINK_UPLINK_LOST_TIMEOUT_MS)
        {
            return LINK_EVENT_NEED_LISTEN;
        }
        return LINK_EVENT_NONE;
    }

    /* 有活动则重置静默计时 */
    s_ctx.no_activity_since = QUIET_NOT_STARTED;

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
    /* 按子阶段分派（解调 → 处理 → 调制 流水线） */
    switch (s_ctx.phase)
    {
    case LINK_PHASE_DEMOD:
        _run_demod(now_tick);
        break;

    case LINK_PHASE_PROCESS:
        _run_process(now_tick);
        break;

    case LINK_PHASE_MOD:
        _run_mod(now_tick);
        break;

    default:
        break;
    }

    /* 跨子阶段执行上行断链检测（可能触发转 SCAN_LISTEN） */
    return _detect_link_failure(now_tick);
}
