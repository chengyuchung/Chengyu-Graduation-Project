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
#include "bsw_node_id.h"        /* 本机地址：故障缓存与告警上报寻址 */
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

/**
 * @brief 上行链路静默超时（ms）= 750×BIT（当前 150000ms）
 * @details 四个事务标志长时间全为 0 时，判定与上级通信断裂并转 SCAN_LISTEN。
 *          需结合上级心跳/查询周期整定，随扫频范围自动推导。
 */
#define APP_LINK_UPLINK_LOST_TIMEOUT_MS  (750U * APP_BFSK_BIT_PERIOD_MS)

/**
 * @brief 调制阶段"发射机发完回复/转发帧"的最大等待（ms）= 650×BIT（当前 130000ms）
 * @details 最坏一帧 80 字节 × 8 bit × 200ms = 128000ms，再加预热/冷却各 10ms，
 *          取整 650bit。
 *          为什么需要兜底：调制器状态机靠 bsw_bfsk_mod_run() 推进，若周期任务
 *          尚未接线，get_state() 永远不会回到 IDLE，没兜底就会把 LINKED 卡死。
 */
#define LINK_MOD_TX_DONE_MAX_MS    (650U * APP_BFSK_BIT_PERIOD_MS)

/**
 * @brief 发命令前总线能量检测的采样窗口（ms）= 能量窗 + 10ms 余量（当前 110ms）
 * @details 临时开 ADC 采样，等待超过一个完整能量窗（100 点 × 1ms = 100ms）
 *          后测量，确保窗口内全是真实采样（enable() 会先 memset 缓冲，
 *          窗口不足会混入残留 0 拉低能量，误判为静默）。
 *          与比特周期解耦（与 calc_rms_sq 能量窗一致）。
 */
#define APP_LINK_TX_GUARD_WINDOW_MS  (MCAL_SYS_CFG_ENERGY_WINDOW_MS + 10U)

/* ========================================================================== */
/* 心跳逐跳 alive 确认：帧时预算与超时                                            */
/* ========================================================================== */

/**
 * 单个短帧最坏空中时长（ms）：
 * 心跳 / alive / 告警 / 命令帧载荷 <= 2 字节，最坏转义后线上字节
 * = HEAD(1)+DST(1)+SRC(1)+TYPE(1)+载荷(4)+CRC(4) = 12 字节（最坏为 ALARM 2 字节载荷），
 * 12 x 8 bit x 200 ms/bit = 19200 ms（BIT 随扫频范围推导；无 LEN/TAIL）。
 */
#define APP_LINK_SHORT_FRAME_AIR_MS   (12U * 8U * APP_BFSK_BIT_PERIOD_MS)

/**
 * 单个数据帧最坏空中时长（ms）：
 * 最大的回复帧 RESPOND_FREQ 载荷 9 字节，最坏转义后线上字节 = 26 字节，
 * 26 x 8 bit x 200 ms/bit = 41600 ms（温压/电池/频点查询的上行回复路径估算用；无 LEN/TAIL）。
 */
#define APP_LINK_DATA_FRAME_AIR_MS    (26U * 8U * APP_BFSK_BIT_PERIOD_MS)

/** 短帧单帧发送预算（ms）= 发前监听上限 + 空中时长 */
#define APP_LINK_SHORT_FRAME_TX_MS    (BSW_BFSK_MOD_LISTEN_MAX_MS + APP_LINK_SHORT_FRAME_AIR_MS)

/** 数据帧单帧发送预算（ms）= 发前监听上限 + 空中时长 */
#define APP_LINK_DATA_FRAME_TX_MS     (BSW_BFSK_MOD_LISTEN_MAX_MS + APP_LINK_DATA_FRAME_AIR_MS)

/** 固定基础余量（ms）= 75×BIT（当前 15000ms）：覆盖两端处理延迟与解调同步误差 */
#define APP_LINK_BASE_MARGIN_MS       (75U * APP_BFSK_BIT_PERIOD_MS)

/** 逐跳安全余量（ms）= 40×BIT（当前 8000ms）：覆盖下游接收处理与发前监听抖动 */
#define APP_LINK_HOP_SAFETY_MARGIN_MS (40U * APP_BFSK_BIT_PERIOD_MS)

/**
 * 逐跳存活超时（ms）：中继把心跳下转帧暂存发出后，等待下游 ALIVE
 * 回复（或任一上行帧）的时限。
 * = 本帧发前监听 + 空中 + 下游发前监听 + ALIVE 空中 + 安全余量。
 * 固定值，不随深度增长：每个节点只验证自己到直接下级的一跳，
 * 更深处断裂由更深节点先行判死，其 ALARM 上穿本机时取消本定时器。
 */
#define APP_LINK_HOP_ALIVE_TIMEOUT_MS (2U * APP_LINK_SHORT_FRAME_TX_MS + APP_LINK_HOP_SAFETY_MARGIN_MS)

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

    proto_frame_t  followup_frame;      /* 跟随帧：当前暂存帧发完后接着发送（心跳：先 ALIVE，后转发/告警） */
    bool           followup_valid;      /* 跟随帧是否有效（等待 MOD 阶段派发） */
    app_freq_dir_t followup_tx_dir;     /* 跟随帧发送时应使用的发送方向 */
    bool           followup_arm_alive;  /* 跟随帧暂存后武装逐跳存活定时器（仅心跳下转置位） */

    bool          downstream_alive_armed;    /* 逐跳存活定时器已武装：等待下游 ALIVE */
    uint32_t      downstream_alive_deadline; /* 逐跳存活定时器 deadline（ms） */
    bool          downstream_relinked;       /* SCAN 刚重建下行链路，作为链路恢复上报的触发源 */
    bool          scan_gave_up;              /* SCAN 小循环用尽放弃，作为链路失败上报的触发源 */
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
 *          LINKED 解调会立即操作 DAC，若功放还在发帧，两边抢同一颗 DDS，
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
    app_msg_receive_start(p_up->f0_dhz,
                          p_up->f1_dhz,
                          p_dn->f0_dhz,
                          p_dn->f1_dhz,
                          APP_BFSK_BIT_PERIOD_MS,
                          s_ctx.hard_id,
                          now_tick);
}

/**
 * @brief 设定工作态发送方向
 * @param dir 目标方向
 * @details 接收侧已双通道化（并行监听上/下行），跨侧透传完成后无需再切接收方向；
 *          这里只设定后续发送（转发/回复）应使用的方向。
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

    /* 协议层解析出错（CRC/转义/长度等）：fire-and-forget 链路层不回 NACK，
     * 一律按噪声帧处理，静默重启解调等下一帧 */
    if (ev == MSG_RECEIVE_EVENT_ERROR)
    {
        (void)app_msg_receive_last_error();
        _restart_demod(now_tick);
        return;
    }

    /* 解调异常终止（bit 缓冲满），但帧仍未凑齐 → 丢弃半帧，重启等下一帧 */
    if (ev == MSG_RECEIVE_EVENT_SESSION_END)
    {
        _restart_demod(now_tick);
    }
}

/**
 * @brief PROCESS 子阶段：帧业务处理 + 置标志（接收/转发） → 转 MOD
 * @param now_tick 当前时刻（ms）
 *
 * @details 标志位语义（fire-and-forget）：
 *  - 业务帧：按来源方向置接收标志 rx_up / rx_dn
 *  - 转发帧：按去向置转发标志 fwd_up / fwd_dn（转发 = 已暂存即算成功）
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

    /* 判定本帧类别：业务帧置接收标志（RESPOND 为上行数据回复，同样算活动） */
    uint8_t type = s_ctx.pending_frame.type_info.type;
    bool is_business = (type == PROTO_TYPE_QUERY)
                    || (type == PROTO_TYPE_CONTROL)
                    || (type == PROTO_TYPE_ALARM)
                    || (type == PROTO_TYPE_RESPOND);

    /* 帧业务处理：中继业务帧在此跨侧透传（fire-and-forget，无 ACK）；
     * 同时上报路由信息（from_uplink / to_uplink / forwarded / link_fail_down） */
    frame_handler_route_t route = { 0U, 0U, 0U, 0U };
    (void)app_frame_handler_dispatch(&s_ctx.pending_frame, now_tick, &route);

    /* 来自下级方向的任何有效帧都证明下级活着：取消心跳存活定时器；
     * 若帧直接来自曾缓存报死的下游邻居，顺带清除该故障缓存 */
    if ((!route.from_uplink) && (s_ctx.pending_frame.addr.src > s_ctx.hard_id))
    {
        s_ctx.downstream_alive_armed = false;
        app_link_fault_cache_clear_match(bsw_node_id_get(),
                                         s_ctx.pending_frame.addr.src);
    }

    /* 下行断链拦截：命令需向下转发但下行不可用（route.link_fail_down）。
     * fire-and-forget：立即向上报 ALARM_LINK_FAIL（下级地址已知时）并缓存故障 */
    if (route.link_fail_down)
    {
        /* 本帧未转发：清除转发方向残留，避免 MOD 阶段据此误切收发方向 */
        s_ctx.pending_to_uplink   = 0U;
        s_ctx.pending_forwarded   = 0U;
        s_ctx.pending_frame_valid = false;

        if (bsw_node_id_has_downstream())
        {
            uint8_t dn = bsw_node_id_get_downstream();
            app_link_fault_cache_set(bsw_node_id_get(), dn);
            if (app_msg_send_report_downlink_fail(dn) == MSG_SEND_OK)
            {
                _set_phase(LINK_PHASE_MOD, now_tick);   /* 等告警发出后重启解调 */
                return;
            }
        }

        /* 下级地址未知或发送缓冲忙：放弃上报，重启解调继续监听 */
        _restart_demod(now_tick);
        _set_phase(LINK_PHASE_DEMOD, now_tick);
        return;
    }

    /* 记录转发去向与是否转发，供 MOD 阶段据此切换接收方向 */
    s_ctx.pending_to_uplink = route.to_uplink;
    s_ctx.pending_forwarded = route.forwarded;

    /* 井上端点消费到业务回复（RESPOND / ALARM）：解除"命令在途"，允许再次发起。
     * 例外：HEARTBEAT_ALIVE 只是首跳中继的逐跳存活确认，端到端结果
     * （RESPOND_HEARTBEAT / ALARM_LINK_FAIL）尚未到达，不得解锁 */
    bool is_hop_alive = (type == PROTO_TYPE_RESPOND)
                     && (s_ctx.pending_frame.type_info.msg_num == PROTO_RESPOND_HEARTBEAT_ALIVE);

    if ((app_node_fsm_get_role() == NODE_ROLE_SURFACE)
        && !is_hop_alive
        && ((type == PROTO_TYPE_RESPOND) || (type == PROTO_TYPE_ALARM)))
    {
        s_ctx.ax_query_wait = false;
    }

    /* 业务帧：按来源方向置接收标志（rx_up / rx_dn） */
    if (is_business)
    {
        if (route.from_uplink)
        {
            app_node_fsm_flag_set_rx_up();
        }
        else
        {
            app_node_fsm_flag_set_rx_dn();
        }
    }

    /* 转发帧：按去向置转发标志（fire-and-forget：成功暂存即算转发成功） */
    if (route.forwarded)
    {
        if (route.to_uplink)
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

    s_ctx.pending_frame_valid = false;
    _set_phase(LINK_PHASE_MOD, now_tick);
}

/**
 * @brief MOD 子阶段：等发射机发完回复/转发帧 → 转发完成后切接收方向 → 重启解调
 * @param now_tick 当前时刻（ms）
 *
 * @details 方向切换由"转发动作"驱动（而非标志推导）：
 *  - 本帧做了跨侧透传（pending_forwarded）→ 发射机发完后把 rx 切到对侧继续听
 *  - 本帧是端点回包/本地帧（未转发）→ 不切方向，停在当前侧继续听
 */
static void _run_mod(uint32_t now_tick)
{
    bool mod_idle = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE);
    bool tx_done = mod_idle && !app_msg_send_has_pending();
    bool expired = ((int32_t)(now_tick - s_ctx.mod_wait_deadline) >= 0);

    if (!tx_done && !expired)
    {
        return;
    }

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

    /* 当前帧已发完（或兜底强制收尾）后派发跟随帧：
     * 心跳逐跳 alive 时序 = 先向上级发 ALIVE，再发下转心跳 / 故障告警。
     * 单帧暂存缓冲一次只容一帧，第二帧在此处接力暂存，由泵发发出。 */
    if (s_ctx.followup_valid)
    {
        proto_frame_t followup = s_ctx.followup_frame;
        app_freq_dir_t dir     = s_ctx.followup_tx_dir;
        bool arm_alive         = s_ctx.followup_arm_alive;

        s_ctx.followup_valid     = false;
        s_ctx.followup_arm_alive = false;

        _set_link_dir(dir);
        if (app_msg_send_frame(&followup) == MSG_SEND_OK)
        {
            if (arm_alive)
            {
                /* 从下转帧暂存时刻起算：时限内未收到下游任何上行帧则判下级死 */
                s_ctx.downstream_alive_armed    = true;
                s_ctx.downstream_alive_deadline = now_tick + APP_LINK_HOP_ALIVE_TIMEOUT_MS;
            }

            /* 停留在 MOD 阶段等跟随帧发完，复位兜底 deadline */
            s_ctx.mod_wait_deadline = now_tick + LINK_MOD_TX_DONE_MAX_MS;
            return;
        }
        /* 跟随帧暂存失败（异常）：放弃跟随帧，继续重启解调 */
    }

    /* 仅中继且本帧做了跨侧透传时才切接收方向；端点节点恒单侧（井上=下行、
     * 井下=上行）不切方向，本地回复帧（无转发）也不切方向 */
    if (app_node_fsm_is_relay() && (s_ctx.pending_forwarded != 0U))
    {
        _set_link_dir(s_ctx.pending_to_uplink ? APP_FREQ_DIR_UPLINK
                                              : APP_FREQ_DIR_DOWNLINK);
    }

    _restart_demod(now_tick);
    _set_phase(LINK_PHASE_DEMOD, now_tick);
}

static void _run_tx_guard(uint32_t now_tick)
{
    /* 等待能量检测采样窗口采满（APP_LINK_TX_GUARD_WINDOW_MS > 一个完整分析窗口） */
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

    /* 记录命令在途：数据回复回到井上前禁止再发起新发送。
     * 应答时限按目标深度缩放（井上地址=0，目标地址 = 跳数上界）：
     * - 心跳巡检：每个中继"ALIVE + 下转"两帧下行、一帧上行，底节一帧回复，
     *   总预算 = (3D-1) x 短帧预算 + 固定余量；
     * - 数据查询：下行逐跳短帧、上行逐跳数据帧，
     *   总预算 = D x (短帧 + 数据帧) 预算 + 固定余量；
     * - 控制帧（如 SCAN）：无端到端回复，只覆盖下行逐跳传播 */
    uint32_t depth = BSW_NODE_ADDR_UNDERGROUND;   /* 缺省按最深底节估算 */
    if (frame->payload_len >= PROTO_CMD_PAYLOAD_SIZE)
    {
        depth = frame->payload[0];
    }
    if (depth == 0U)
    {
        depth = 1U;   /* 防御：深度至少一跳，避免公式下溢 */
    }

    bool is_heartbeat = (frame->type_info.type == PROTO_TYPE_QUERY)
                     && (frame->type_info.msg_num == PROTO_QUERY_HEARTBEAT);

    uint32_t answer_timeout_ms;
    if (is_heartbeat)
    {
        answer_timeout_ms = (3U * depth - 1U) * APP_LINK_SHORT_FRAME_TX_MS
                          + APP_LINK_BASE_MARGIN_MS;

        /* 井上是首跳中继的直接上级：同步武装逐跳存活定时器，
         * 时限内收不到首跳中继的 ALIVE 即判首跳链路断裂 */
        s_ctx.downstream_alive_armed    = true;
        s_ctx.downstream_alive_deadline = now_tick + APP_LINK_HOP_ALIVE_TIMEOUT_MS;
    }
    else if (frame->type_info.type == PROTO_TYPE_CONTROL)
    {
        answer_timeout_ms = depth * APP_LINK_SHORT_FRAME_TX_MS
                          + APP_LINK_BASE_MARGIN_MS;
    }
    else
    {
        answer_timeout_ms = depth * (APP_LINK_SHORT_FRAME_TX_MS + APP_LINK_DATA_FRAME_TX_MS)
                          + APP_LINK_BASE_MARGIN_MS;
    }

    s_ctx.ax_query_wait      = true;
    s_ctx.ax_answer_deadline = now_tick + answer_timeout_ms;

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
    s_ctx.ax_query_wait             = false;
    s_ctx.ax_answer_deadline        = 0U;
    s_ctx.followup_valid            = false;
    s_ctx.followup_arm_alive        = false;
    s_ctx.downstream_alive_armed    = false;
    s_ctx.downstream_alive_deadline = 0U;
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

    /* SCAN 刚建链成功：每次扫频成功都向上报 ALARM_LINK_RESTORE[本机][下级]
     * （上游中继转发时同步清除各自故障缓存）；若该下游曾被本机报死，顺带清缓存 */
    if (s_ctx.downstream_relinked)
    {
        s_ctx.downstream_relinked = false;

        if (app_node_fsm_is_relay() && bsw_node_id_has_downstream())
        {
            uint8_t dn = bsw_node_id_get_downstream();
            uint8_t fn = 0U;
            uint8_t fd = 0U;

            if (app_link_fault_cache_get(&fn, &fd)
                && (fn == bsw_node_id_get()) && (fd == dn))
            {
                app_link_fault_cache_clear_match(fn, fd);
            }
            (void)app_msg_send_report_downlink_restore(dn);
        }
    }

    /* SCAN 小循环用尽放弃：向上报 ALARM_LINK_FAIL[本机][下级]（上游中继转发时学习故障缓存） */
    if (s_ctx.scan_gave_up)
    {
        s_ctx.scan_gave_up = false;

        if (app_node_fsm_is_relay() && bsw_node_id_has_downstream())
        {
            (void)app_msg_send_report_downlink_fail(bsw_node_id_get_downstream());
        }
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
/* 下游故障缓存与心跳存活定时器                                                    */
/* ============================================================================ */

/**
 * 下游故障缓存：记录最近一次已知的断链故障对 (node, downstream)。
 * 来源：
 *  - 自检出：本机存活定时器到期 / 下行断链拦截 → (本机, 下级)
 *  - 转发学习：向上透传 ALARM_LINK_FAIL 时从载荷提取故障对
 * 用途：
 *  - QUERY_HEARTBEAT 需向下穿过断链时，直接向上重报故障，不再向下转发
 * 清除：
 *  - 与曾报死的下游重新建链（SCAN 建链成功）并上报 RESTORE 后
 *  - 向上透传 ALARM_LINK_RESTORE 时
 *  - 直接收到来自缓存死亡下游的有效帧（容错）
 */
static bool    s_fault_cache_valid = false;
static uint8_t s_fault_cache_node  = 0U;
static uint8_t s_fault_cache_down  = 0U;

void app_link_fault_cache_set(uint8_t node_addr, uint8_t down_addr)
{
    s_fault_cache_valid = true;
    s_fault_cache_node  = node_addr;
    s_fault_cache_down  = down_addr;
}

bool app_link_fault_cache_get(uint8_t *p_node_addr, uint8_t *p_down_addr)
{
    if (!s_fault_cache_valid)
    {
        return false;
    }

    if (p_node_addr != NULL)
    {
        *p_node_addr = s_fault_cache_node;
    }
    if (p_down_addr != NULL)
    {
        *p_down_addr = s_fault_cache_down;
    }
    return true;
}

bool app_link_fault_cache_blocks(uint8_t target_addr)
{
    /* 断链 (node, down) 位于本机下方：地址 >= down 的目标都不可达 */
    return s_fault_cache_valid
        && (target_addr >= s_fault_cache_down);
}

void app_link_fault_cache_clear_match(uint8_t node_addr, uint8_t down_addr)
{
    if (s_fault_cache_valid
        && (s_fault_cache_node == node_addr)
        && (s_fault_cache_down == down_addr))
    {
        s_fault_cache_valid = false;
    }
}

void app_link_queue_followup(const proto_frame_t *frame,
                             app_freq_dir_t tx_dir,
                             bool arm_alive_after)
{
    if (frame == NULL)
    {
        return;
    }

    /* 单帧处理周期内至多产生一个跟随帧：直接覆盖即可 */
    s_ctx.followup_frame     = *frame;
    s_ctx.followup_tx_dir    = tx_dir;
    s_ctx.followup_arm_alive = arm_alive_after;
    s_ctx.followup_valid     = true;
}

void app_link_notify_downstream_relinked(void)
{
    /* SCAN 状态机握手成功时调用；由 app_link_enter() 消费并触发恢复上报 */
    s_ctx.downstream_relinked = true;
}

void app_link_notify_scan_gave_up(void)
{
    /* SCAN 小循环用尽放弃时调用；由 app_link_enter() 消费并触发失败上报 */
    s_ctx.scan_gave_up = true;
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
        bsw_log("[LINK] surface query answer timeout, command unlocked\r\n");
    }

    /* 逐跳存活定时器到期：判直接下级死。
     * - 中继：缓存故障并向上报 ALARM_LINK_FAIL；
     * - 井上：首跳中继未回 ALIVE，缓存故障 + 串口提示 + 解锁在途命令。
     * 仅在 DEMOD 子阶段结算（收发路径空闲），避免与在途收发冲突。 */
    if ((s_ctx.phase == LINK_PHASE_DEMOD)
        && s_ctx.downstream_alive_armed
        && ((int32_t)(now_tick - s_ctx.downstream_alive_deadline) >= 0))
    {
        s_ctx.downstream_alive_armed = false;

        if (app_node_fsm_is_relay() && bsw_node_id_has_downstream())
        {
            uint8_t dn = bsw_node_id_get_downstream();
            app_link_fault_cache_set(bsw_node_id_get(), dn);
            app_msg_receive_stop();

            if (app_msg_send_report_downlink_fail(dn) == MSG_SEND_OK)
            {
                _set_phase(LINK_PHASE_MOD, now_tick);   /* 等告警发出后重启解调 */
                return LINK_EVENT_NONE;
            }
            _restart_demod(now_tick);
        }
        else if (app_node_fsm_get_role() == NODE_ROLE_SURFACE)
        {
            app_link_fault_cache_set(bsw_node_id_get(), BSW_NODE_ADDR_RELAY_1);
            s_ctx.ax_query_wait = false;   /* 首跳已断，继续等待端到端结果无意义 */
            bsw_log("[LINK] heartbeat: first-hop alive timeout, surface->relay1 link suspected broken\r\n");
        }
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
