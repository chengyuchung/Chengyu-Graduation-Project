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
#include "bsw_node_id.h"        /* 本机地址：NACK 回复寻址 */
#include "app_msg_freq.h"       /* 频点唯一权威源 */
#include "app_frame_handler.h"  /* 帧业务处理（LINKED 接收流水线） */
#include "app_msg_send.h"       /* 发送缓冲 pending 判定与 flush */
#include "bsw_adc_ringbuf.h"
#include "mcal_timer.h"
#include "bsw_proto.h"
#include "bsw_log.h"
#include "app_msg_receive.h"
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

/**
 * @brief 井上主动查询等待数据回复的超时（ms）
 * @details 覆盖 ACK 重传放弃（3×5s=15s）+ 上行数据转发余量；到点未回则解锁重发。
 *          井上是半双工总线的一端：命令发出后，在完整数据回复（QUERY带载荷/ALARM）
 *          回到井上前，禁止再发起新发送，避免干扰中继正在转发的上行回复。
 */
#define APP_LINK_QUERY_ANSWER_TIMEOUT_MS  (20000U)

/**
 * @brief 发命令前总线能量检测的采样窗口（ms）
 * @details 临时开 ADC 采样，等待超过一个完整分析窗口（400 点 × 100μs = 40ms）
 *          后测量，确保窗口内全是真实采样（enable() 会先 memset 缓冲，
 *          窗口不足会混入残留 0 拉低能量，误判为静默）。
 */
#define APP_LINK_TX_GUARD_WINDOW_MS  (50U)

/**
 * @brief 下行断链上报观察窗口（ms）
 * @details 中继拦截需向下透传但下行无效的命令后已回 ACK；本窗口用于观察上游是否
 *          因该 ACK 丢失而发 HEARTBEAT 探测，据此确认 ACK 已送达、上游事务闭环，
 *          之后才上报 ALARM_LINK_FAIL，避免 ACK 丢失时井上边等 QUERY 回应边收告警
 *          造成的重复上报与总线搅扰。取略大于发送缓冲 ACK 超时（4000ms）+ 余量。
 */
#define APP_LINK_FAIL_REPORT_HOLD_MS  (4500U)

/* ============================================================================ */
/* 模块内部状态                                                                   */
/* ============================================================================ */

/** LINKED 子状态机上下文 */
typedef struct {
    link_phase_t phase;              /* 当前子阶段（解调/处理/调制） */
    uint32_t     phase_enter_tick;   /* 进入当前子阶段的时刻（ms） */

    uint8_t      hard_id;            /* 本机地址缓存 */
    uint8_t      pending_to_uplink;  /* 本帧转发方向是否上行（1=向上/上级，0=向下/下级） */
    uint8_t      pending_forwarded;  /* 本帧是否做了跨侧透传（1=MOD 后切接收方向到对侧） */

    proto_frame_t pending_frame;        /* 解调还原出的待处理帧 */
    bool          pending_frame_valid;  /* 待处理帧是否有效 */

    uint32_t     no_activity_since;  /* 四标志全静默起始时刻（QUIET_NOT_STARTED=0 表示未开始） */
    uint32_t     mod_wait_deadline;  /* 调制阶段等待发射机回 IDLE 的兜底 deadline */

    bool          ax_query_wait;      /* 井上主动查询后置位：命令已发、数据回复未回，禁再发 */
    uint32_t      ax_answer_deadline; /* 等待数据回复的兜底 deadline */

    bool          link_fail_pending;  /* 下行断链拦截后待上报（观察窗口期内） */
    uint32_t      link_fail_deadline; /* 观察窗口截止时刻（ms） */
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
 * @brief 用上/下行两套频对与本机地址重启一次解调监听
 * @param now_tick 当前时刻（ms）
 *
 * @note 频对实时从 app_msg_freq_uplink() / downlink() 取，两侧并行解调，
 *       不再依赖收方向切换选择监听侧（步骤 3 双通道化）。
 * @note 同时复位协议层（丢弃残留半帧）与解调器（stop 无条件回 IDLE，
 *       兼容 DONE/RUNNING 各态），保证从任意状态都能安全重启。
 */
static void _restart_demod(uint32_t now_tick)
{
    /* LINKED 阶段同时解调上/下行两套频对：任一频对未锁定则该侧解调被禁用，
     * 无需再靠 rx_dir 切向选择监听方向（步骤 3 双通道化）。 */
    const app_freq_pair_t *p_up = app_msg_freq_uplink();
    const app_freq_pair_t *p_dn = app_msg_freq_downlink();
    app_msg_receive_start(p_up->f0_hz,
                          p_up->f1_hz,
                          p_dn->f0_hz,
                          p_dn->f1_hz,
                          APP_BFSK_BIT_PERIOD_MS,
                          APP_LINK_DEMOD_TIMEOUT_MS,
                          s_ctx.hard_id,
                          now_tick);
}

/**
 * @brief 设定工作态发送方向
 * @param dir 目标方向
 * @details 接收侧已双通道化（并行监听上/下行），跨侧透传完成后无需再切接收方向；
 *          这里只设定后续发送（转发/ACK）应使用的方向。
 */
static void _set_link_dir(app_freq_dir_t dir)
{
    app_msg_freq_set_tx_dir(dir);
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
    /* 下行断链观察窗口到期：期间未收到上游 HEARTBEAT（即拦截帧的上行 ACK 已
     * 送达、上游事务已闭环），此时安全上报 ALARM_LINK_FAIL。停解调释放 DDS →
     * 可靠暂存告警 → 转 MOD 等发送完成后再重启解调。 */
    if (s_ctx.link_fail_pending
        && ((int32_t)(now_tick - s_ctx.link_fail_deadline) >= 0))
    {
        s_ctx.link_fail_pending = false;
        app_msg_receive_stop();

        msg_send_ret_t r = app_msg_send_report_downlink_fail(bsw_node_id_get_downstream());
        if (r == MSG_SEND_OK)
        {
            _set_phase(LINK_PHASE_MOD, now_tick);   /* 等告警发出后由 _run_mod 重启解调 */
        }
        else
        {
            /* 无上报路由/发送缓冲忙：放弃上报，直接重启解调继续监听 */
            _restart_demod(now_tick);
        }
        return;
    }

    msg_receive_event_t ev = app_msg_receive_run(now_tick);

    /* 整帧收齐 → 取帧、停解调、转 PROCESS（对齐"先取帧"，取后再停） */
    if (ev == MSG_RECEIVE_EVENT_FRAME)
    {
        proto_frame_t frame;
        const proto_err_t take_err = app_msg_receive_take_frame(&frame);

        /* 离开接收：进入 PROCESS 可能触发调制发射，半双工共享线必须先停收 */
        app_msg_receive_stop();

        if (take_err == PROTO_ERR_OK)
        {
            s_ctx.pending_frame       = frame;
            s_ctx.pending_frame_valid = true;
            _set_phase(LINK_PHASE_PROCESS, now_tick);
        }
        else
        {
            /* 理论不可达（proto 已 DONE）；兜底重启继续监听 */
            _restart_demod(now_tick);
        }
        return;
    }

    /* 协议层解析出错：仅 CRC 失败回 NACK（帧到达但被噪声打坏，供发送方快速重传）；
     * 其余错误（转义/长度等）按噪声帧处理，静默重启解调等下一帧 */
    if (ev == MSG_RECEIVE_EVENT_ERROR)
    {
        if (app_msg_receive_last_error() == PROTO_ERR_BAD_CRC)
        {
            uint8_t bad_src = 0;
            if (app_msg_receive_take_failed_src(&bad_src) == PROTO_ERR_OK)
            {
                proto_frame_t nack;
                nack.addr.dst = bad_src;   /* 尽力而为：SRC 本身也可能被噪声打坏 */
                nack.addr.src = bsw_node_id_get();
                nack.type_info.type = PROTO_TYPE_ASK;
                nack.type_info.msg_num = PROTO_ASK_NACK;
                nack.payload_len = 0;

                /* 沿帧来源方向回复（地址越小越靠井上） */
                app_msg_freq_set_tx_dir((bad_src < bsw_node_id_get())
                                        ? APP_FREQ_DIR_UPLINK : APP_FREQ_DIR_DOWNLINK);
                (void)app_msg_send_ack(&nack);
            }
        }

        _restart_demod(now_tick);
        return;
    }

    /* 解调会话已结束（静默/超时/错误），但帧仍未凑齐 → 丢弃半帧，重启等下一帧 */
    if (ev == MSG_RECEIVE_EVENT_SESSION_END)
    {
        _restart_demod(now_tick);
    }
}

/**
 * @brief PROCESS 子阶段：帧业务处理 + 置标志（接收/转发） → 转 MOD
 * @param now_tick 当前时刻（ms）
 *
 * @details 标志位语义（工作态）：
 *  - 业务帧：按来源方向置 rx_up / rx_dn（“收到并回 ACK”即置）
 *  - ACK 帧：按来源方向置 fwd_up / fwd_dn（“转发后收到对端 ACK”即置），不置接收位
 *  - fwd_up 置位且四标志全 1 → 立即 clear_all（事务闭环）
 */
static void _run_process(uint32_t now_tick)
{
    if (!s_ctx.pending_frame_valid)
    {
        /* 异常路径：无待处理帧，直接回到解调 */
        _set_phase(LINK_PHASE_DEMOD, now_tick);
        return;
    }

    /* 判定本帧类别（工作态三类活动）：
     * - 业务帧(QUERY/CONTROL/ALARM)：置接收标志 rx_up/rx_dn
     * - ACK：置转发成功标志 fwd_up/fwd_dn
     * - 其他(NACK/握手帧)：不置事务标志，交给发送缓冲的重传/超时结算 */
    uint8_t type = s_ctx.pending_frame.type_info.type;
    bool is_business = (type == PROTO_TYPE_QUERY)
                    || (type == PROTO_TYPE_CONTROL)
                    || (type == PROTO_TYPE_ALARM);
    bool is_ack = (type == PROTO_TYPE_ASK)
               && (s_ctx.pending_frame.type_info.msg_num == PROTO_ASK_ACK);

    /* 帧业务处理：中继业务帧在此“回 ACK + 跨侧透传”，ACK 帧在此结算发送缓冲；
     * 同时上报路由信息（from_uplink / to_uplink / forwarded）供本模块切方向与置标志 */
    frame_handler_route_t route = { 0U, 0U, 0U, 0U };
    (void)app_frame_handler_dispatch(&s_ctx.pending_frame, now_tick, &route);

    /* 观察期内收到上游 HEARTBEAT：说明拦截帧的上行 ACK 未送达、上游在探测并会
     * 重发命令重新触发拦截，取消本轮上报（避免与重发后的新一轮上报重复）。 */
    if (s_ctx.link_fail_pending
        && (type == PROTO_TYPE_ASK)
        && (s_ctx.pending_frame.type_info.msg_num == PROTO_ASK_HEARTBEAT)
        && route.from_uplink)
    {
        s_ctx.link_fail_pending = false;
    }

    /* 下行断链拦截：dispatch 已先回上行 ACK 且未转发（route.link_fail_down），
     * 本帧业务到此结束，进入观察窗口；观察到期后由 DEMOD 阶段上报 ALARM_LINK_FAIL */
    if (route.link_fail_down)
    {
        /* 本帧未转发：清除转发方向残留，避免 MOD 阶段据此误切收发方向 */
        s_ctx.pending_to_uplink   = 0U;
        s_ctx.pending_forwarded   = 0U;
        s_ctx.link_fail_pending  = true;
        s_ctx.link_fail_deadline = now_tick + APP_LINK_FAIL_REPORT_HOLD_MS;
        s_ctx.pending_frame_valid = false;
        _set_phase(LINK_PHASE_DEMOD, now_tick);
        return;
    }

    /* 记录转发去向与是否转发，供 MOD 阶段据此切换接收方向 */
    s_ctx.pending_to_uplink = route.to_uplink;
    s_ctx.pending_forwarded = route.forwarded;

    /* 井上端点消费到业务回复（QUERY带载荷 / ALARM）：解除“命令在途”，允许再次发起 */
    if ((app_node_fsm_get_role() == NODE_ROLE_SURFACE)
        && (((type == PROTO_TYPE_QUERY) && (s_ctx.pending_frame.payload_len > 0U))
            || (type == PROTO_TYPE_ALARM)))
    {
        s_ctx.ax_query_wait = false;
    }

    if (is_ack)
    {
        /* 收到对端 ACK：仅置转发成功标志（fwd_up/fwd_dn），不置接收标志 */
        if (app_node_fsm_is_relay())
        {
            if (route.from_uplink)
            {
                app_node_fsm_flag_set_fwd_up();
            }
            else
            {
                app_node_fsm_flag_set_fwd_dn();
            }

            /* 事务闭环：fwd_up 置位且四标志全 1 → 一次性清 0 全部，回空闲上行监听 */
            const node_xact_flags_t *f = &app_node_fsm_get_ctx()->flags;
            if ((f->flag_rx_up_ok  == FLAG_SET)
             && (f->flag_tx_dn_ok == FLAG_SET)
             && (f->flag_rx_dn_ok  == FLAG_SET)
             && (f->flag_tx_up_ok == FLAG_SET))
            {
                app_node_fsm_flag_clear_all();
            }
        }
    }
    else if (is_business)
    {
        /* 业务帧：按来源方向置接收标志（rx_up / rx_dn） */
        if (route.from_uplink)
        {
            app_node_fsm_flag_set_rx_up();
        }
        else
        {
            app_node_fsm_flag_set_rx_dn();
        }
    }
    /* 其他（NACK/握手帧）：不置任何事务标志，交给发送缓冲重传/超时结算 */

    s_ctx.pending_frame_valid = false;
    _set_phase(LINK_PHASE_MOD, now_tick);
}

/**
 * @brief MOD 子阶段：等发射机发完回复/转发帧 → 转发完成后切接收方向 → 重启解调
 * @param now_tick 当前时刻（ms）
 *
 * @details 方向切换由“转发动作”驱动，而非 fwd 标志推导（旧公式在 ACK 确认
 *          下存在时序死锁：要置 fwd_dn 得先收下级 ACK，收 ACK 又得先切 rx 到下行）：
 *  - 本帧做了跨侧透传（pending_forwarded）→ 发射机发完后把 rx 切到对侧，等对端 ACK
 *  - 本帧是 ACK / 端点的数据回包 → 不切方向，停在当前侧继续听
 */
static void _run_mod(uint32_t now_tick)
{
    bool mod_idle = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE);
    bool tx_done = mod_idle && !app_msg_send_has_pending();
    bool expired = ((int32_t)(now_tick - s_ctx.mod_wait_deadline) >= 0);

    if (tx_done || expired)
    {
        /* 兜底到期而发射机未回 IDLE：stop() = 立即关功放 + 清缓冲 +
         * 状态强制回 IDLE，避免功放残留输出污染即将重启的解调，
         * 同时保证后续回复/转发帧的 mod_send() 不被 ERR_STATE 拒绝 */
        if (!mod_idle)
        {
            (void)bsw_bfsk_mod_stop();
        }

        /* 兜底到期仍有暂存帧未发出（频点未锁定 / 调制器卡死）：丢弃残留，
         * 避免被 pump 在重启解调后误发到错误方向 */
        if (app_msg_send_has_pending())
        {
            app_msg_send_flush();
        }

        /* 仅中继且本帧做了跨侧透传时才切接收方向；端点节点恒单侧（井上=下行、
         * 井下=上行）不切方向，ACK 帧（无转发）也不切方向 */
        if (app_node_fsm_is_relay() && (s_ctx.pending_forwarded != 0U))
        {
            _set_link_dir(s_ctx.pending_to_uplink ? APP_FREQ_DIR_UPLINK
                                                  : APP_FREQ_DIR_DOWNLINK);
        }

        _restart_demod(now_tick);
        _set_phase(LINK_PHASE_DEMOD, now_tick);
    }
}

static void _run_tx_guard(uint32_t now_tick)
{
    /* 等待能量检测采样窗口采满（APP_LINK_TX_GUARD_WINDOW_MS > 40ms 一个完整窗口） */
    if ((uint32_t)(now_tick - s_ctx.phase_enter_tick) < APP_LINK_TX_GUARD_WINDOW_MS)
    {
        return;
    }

    /* 窗口已满：关闭 ADC 采样（数据定格），再读取总线能量 */
    bsw_adc_ringbuf_disable();

    uint32_t rms_sq = bsw_adc_ringbuf_calc_rms_sq();
    if (rms_sq > BSW_ADC_RINGBUF_SIGNAL_THRESHOLD)
    {
        /* 总线忙（他人在应答 / 中继正在转发）：放弃本次发送，丢弃暂存帧，
         * 重启解调回到空闲接收，命令作废 */
        bsw_log("[LINK] TX guard: bus busy (rms_sq=%lu), query dropped\r\n",
                (unsigned long)rms_sq);
        app_msg_send_flush();
        s_ctx.ax_query_wait = false;
        _restart_demod(now_tick);
        _set_phase(LINK_PHASE_DEMOD, now_tick);
        return;
    }

    /* 总线静默：固定下行发送方向，切到调制阶段 pump 发出 */
    app_msg_freq_set_tx_dir(APP_FREQ_DIR_DOWNLINK);
    _set_phase(LINK_PHASE_MOD, now_tick);
}

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

link_phase_t app_link_get_phase(void)
{
    return s_ctx.phase;
}

bool app_link_request_tx(const proto_frame_t *frame, uint32_t now_tick)
{
    if (frame == NULL)
    {
        return false;
    }

    /* 仅井上节点主动发起下行查询/控制（无上级、有上位机串口命令源） */
    if (app_node_fsm_get_role() != NODE_ROLE_SURFACE)
    {
        return false;
    }

    if (app_node_fsm_get_state() != NODE_LINKED)
    {
        return false;
    }

    /* 只在解调空闲子阶段接纳新下行帧；解调中/发帧中拒收（单帧串行） */
    if (s_ctx.phase != LINK_PHASE_DEMOD)
    {
        return false;
    }

    /* 上一命令的数据回复尚未回到井上：不碰总线（半双工，避免干扰中继正在
     * 转发的上行回复） */
    if (s_ctx.ax_query_wait)
    {
        return false;
    }

    /* 先暂存（仅打包，不触碰解调/调制器）：失败（busy/参数错）直接拒绝，
     * 避免“先停解调再返回”导致井上节点解调无从恢复、链路静默死锁 */
    if (app_msg_send_frame(frame) != MSG_SEND_OK)
    {
        return false;
    }

    /* 暂存成功后才停解调释放 DDS，为发前能量检测与后续发送做准备 */
    app_msg_receive_stop();

    /* 临时开 ADC 采样：进入发前能量检测子阶段（确认总线静默才发送） */
    if (bsw_adc_ringbuf_enable() != BSW_ADC_RINGBUF_OK)
    {
        /* ADC 不可用（异常）：保守放弃本次发送，丢弃暂存帧并恢复接收 */
        app_msg_send_flush();
        _restart_demod(now_tick);
        _set_phase(LINK_PHASE_DEMOD, now_tick);
        return false;
    }

    /* 记录命令在途：数据回复回到井上前禁止再发起新发送 */
    s_ctx.ax_query_wait      = true;
    s_ctx.ax_answer_deadline = now_tick + APP_LINK_QUERY_ANSWER_TIMEOUT_MS;

    /* 进入发前检测：窗口采满后测能量，静默则切 MOD 发出 */
    _set_phase(LINK_PHASE_TX_GUARD, now_tick);
    return true;
}

void app_link_enter(uint32_t now_tick)
{
    const app_node_ctx_t *p_ctx = app_node_fsm_get_ctx();

    /* 为什么：回到 LINKED 时解除 SCAN 期设置的发送冻结，
     * 保留帧可在新链路上断点续传（与 app_scan_enter 的 hold 配对） */
    app_msg_send_permit();

    /* LINKED 常规通信态：恢复发前监听机制（避碰撞/避噪声），
     * 与扫频/握手阶段的关闭动作配对 */
    bsw_bfsk_mod_enable_listen(true);

    /* 复位子状态机上下文：静默计时、待处理帧、本机地址，并回到解调子阶段 */
    s_ctx.no_activity_since   = QUIET_NOT_STARTED;
    s_ctx.pending_frame_valid = false;
    s_ctx.pending_to_uplink   = 0U;
    s_ctx.pending_forwarded   = 0U;
    s_ctx.hard_id             = p_ctx->hard_id;
    s_ctx.ax_query_wait       = false;
    s_ctx.ax_answer_deadline  = 0U;
    s_ctx.link_fail_pending   = false;
    s_ctx.link_fail_deadline  = 0U;
    _set_phase(LINK_PHASE_DEMOD, now_tick);

    bsw_adc_ringbuf_disable();
    mcal_timer_ic_start(MCAL_TIMER_TIM1);

    /* 按角色固化初始收/发方向：端点恒单侧，中继从上行开始听 */
    switch (app_node_fsm_get_role())
    {
    case NODE_ROLE_UNDERGROUND:
        _set_link_dir(APP_FREQ_DIR_UPLINK);
        break;
    case NODE_ROLE_SURFACE:
        _set_link_dir(APP_FREQ_DIR_DOWNLINK);
        break;
    case NODE_ROLE_RELAY:
    default:
        _set_link_dir(APP_FREQ_DIR_UPLINK);
        break;
    }

    /* 频点有效性校验：上/下行两侧频点都无效时不启动解调器，交由 app_link_run()
     * 上报 LINK_EVENT_NEED_LISTEN，清频点与转 SCAN_LISTEN 由状态机统一执行 */
    if (!app_msg_freq_is_locked(app_msg_freq_uplink())
        && !app_msg_freq_is_locked(app_msg_freq_downlink()))
    {
        return;
    }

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
 *  - 场景 C：上行频点无效（进场未锁定 / 运行中被作废），且有上级
 *             → 与上级断链，转 SCAN_LISTEN
 */
static LinkEvent_t _detect_link_failure(uint32_t now_tick)
{
    const node_xact_flags_t *f = &app_node_fsm_get_ctx()->flags;

    /* 场景 C：上行链路不完整（进场未锁定 / 运行中被作废）→ 与上级断链，回 SCAN_LISTEN。
     * 「不完整」= 上行频点失效 或 上级地址未知，二者缺一即无法与上级通信。
     * 仅对有上级的节点生效；井上节点（无上级）保持 LINKED 等上位机命令，不在此上报。
     * 注：接收侧双通道化后已无「接收方向」，直接判上行频点是否仍锁定即可。 */
    if (app_node_fsm_has_uplink()
        && (!app_msg_freq_is_locked(app_msg_freq_uplink())
            || !bsw_node_id_has_upstream()))
    {
        return LINK_EVENT_NEED_LISTEN;
    }

    bool all_clear = (f->flag_rx_up_ok  == 0)
                  && (f->flag_tx_dn_ok == 0)
                  && (f->flag_rx_dn_ok  == 0)
                  && (f->flag_tx_up_ok == 0);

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
        && (f->flag_tx_dn_ok == FLAG_SET)
        && (f->flag_rx_dn_ok  == FLAG_SET)
        && (f->flag_tx_up_ok == FLAG_CLEARED)
        && app_node_fsm_has_uplink())
    {
        return LINK_EVENT_NEED_LISTEN;
    }

    return LINK_EVENT_NONE;
}

LinkEvent_t app_link_run(uint32_t now_tick)
{
    /* 井上命令在途超时兜底：数据回复迟迟未回则解锁，允许再次发起 */
    if (s_ctx.ax_query_wait
        && ((int32_t)(now_tick - s_ctx.ax_answer_deadline) >= 0))
    {
        s_ctx.ax_query_wait = false;
    }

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

    case LINK_PHASE_TX_GUARD:
        _run_tx_guard(now_tick);
        break;

    default:
        break;
    }

    /* 跨子阶段执行上行断链检测（可能触发转 SCAN_LISTEN） */
    return _detect_link_failure(now_tick);
}
