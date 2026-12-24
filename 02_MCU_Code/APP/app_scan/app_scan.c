/**
 * @file    app_scan.c
 * @brief   主动扫频模块实现
 *
 * @details
 * 持有 NODE_SCAN 主状态的全部业务逻辑和硬件操作，内部按子阶段推进：
 * SWEEP（向下级逐个发送 COUNT 个扫频点）→ WAIT_1010（ADC 检测下级 1010 回应）→
 * SEND_ASK_FREQ_PAIR（发 ASK_FREQ_PAIR）→ WAIT_FREQ_PAIR（解调收下级
 * FREQ_PAIR，收到即 LINKED）。
 *
 * 超时总控（无帧级重发）：小循环 = SCAN_WAIT_1010_TIMEOUT_MS 等 1010 窗口，
 * 1010 检测到后握手段独立计时不受该窗口约束；小循环失败（等 1010 超时 /
 * 握手收包超时）重开下一个小循环，小循环用尽 → GIVEUP（回 NODE_LINKED +
 * 上报 LINK_FAIL，不自动重扫）。
 * 子阶段跳转在本模块内完成，
 * 只有需要主状态转移的结果（LINKED / GIVEUP）才上报给 app_node_fsm。
 *
 * 本文件不 include app_node_fsm.h：扫频参数与子阶段枚举均定义在 app_scan.h。
 */

#include "app_scan.h"
#include <string.h>
#include "app_msg_freq.h"
#include "bsw_adc_ringbuf.h"
#include "bsw_dac_wave.h"
#include "bsw_power_ctrl.h"
#include "app_msg_receive.h"
#include "bsw_bfsk_mod.h"
#include "bsw_led.h"
#include "bsw_node_id.h"
#include "bsw_proto.h"
#include "app_msg_send.h"
#include "app_frame_handler.h"
#include "app_link.h"
#include "mcal_timer.h"
#include "bsw_log.h"

/* ============================================================================ */
/* 宏定义                                                                       */
/* ============================================================================ */

/**
 * @brief 1010 回应检测的最小幅度
 * @details 与迁移前状态机的计算一致：有效门限 0 + REPLY_MIN_AMPLITUDE_MARGIN
 */
#define SCAN_REPLY_AMP_MIN_THRESHOLD    (0U + REPLY_MIN_AMPLITUDE_MARGIN)

/**
 * @brief 回应频对的最小间隔（0.1Hz 单位）
 * @note  取值与扫频识别共享模块 SWEEP_MIN_FREQ_GAP_DHZ 一致（2 步 = 20Hz）。
 *        不直接引用那个宏，否则 app_scan 要反向依赖 app_sweep_ident.h；
 *        两侧均由 APP_MSG_FREQ_STEP×2 推导，随扫频范围自动同步。
 */
#define SCAN_REPLY_MIN_FREQ_GAP_DHZ     (APP_MSG_FREQ_STEP * 2U)

/**
 * @brief 时刻哨兵值：表示计时尚未开始
 */
#define SCAN_TICK_NOT_STARTED           (0U)

/* ============================================================================ */
/* 内部数据结构                                                                  */
/* ============================================================================ */

/**
 * @brief SCAN 和 SCAN_WAIT_REPLY 上下文
 * @rationale 状态需要跨函数调用持久化
 */
static struct
{
    uint32_t sweep_start_tick;              /* 有效扫频会话开始时刻（首个频点实际输出时锚定，ms） */
    uint8_t  sweep_output_started;          /* 扫频输出已开始标志（PA 预热完成后置位） */
    uint8_t  scan_freq_index;               /* 当前发送的频点索引（0~COUNT-1） */
    uint32_t scan_freq_next_tick;           /* 下一次频点切换时刻（ms） */
    
    uint32_t scan_wait_reply_start_tick;    /* 等待回应的开始时刻（ms） */
    scan_phase_t scan_phase;                /* 当前子阶段（见 scan_phase_t） */
    uint8_t  small_loop_count;              /* 本次扫频会话已用的小循环次数 */

    uint16_t reply_detected_f0;             /* 检测到的低频点（0.1Hz 单位） */
    uint16_t reply_detected_f1;             /* 检测到的高频点（0.1Hz 单位） */
    uint16_t reply_last_freq;               /* 上一次检测的频率（0.1Hz 单位） */
    uint8_t  reply_toggle_count;            /* 1010 交替切换计数 */

    /* ASK 子阶段由独立标志判别，任何 deadline 都允许因 tick 回绕恰好为 0。 */
    uint8_t  ask_tx_started;                /* ASK_FREQ_PAIR 已执行一次发送暂存/启动尝试 */
    uint32_t ask_send_deadline;             /* 允许发送 ASK_FREQ_PAIR 的时刻（ms，等 1010 收尾） */
    uint32_t tx_done_deadline;              /* 等发射机回 IDLE 的兜底时刻（ms） */
    uint32_t peer_reply_deadline;           /* 等 FREQ_PAIR 的截止时刻（ms） */
    uint8_t  link_ready;                    /* 建链完成标志（frame_handler 受理 FREQ_PAIR 后置位） */

    uint8_t  is_active;                     /* 是否正在扫频 */
    uint8_t  is_initialized;                /* 初始化标志 */
} s_ctx = {0};

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

void app_scan_init(void)
{
    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.is_initialized = 1;
}

/**
 * @brief 开启一轮扫频会话的公共入口：硬件处置 + 子阶段复位 + 计时初始化
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  仅由外部进入（app_scan_enter）调用：小循环计数在此清零，开始一轮全新
 *  扫频会话。无大循环（不自动重扫），小循环用尽即 GIVEUP。
 */
static void _start_sweep_session(uint32_t now_tick)
{
    /* 为什么：转 SCAN 瞬间通常仍有在途帧/已暂存待发帧（CONTROL_SCAN 常在
     * 下行疑似断链时下发）。立即停调制器掐断在途波形。暂存帧保留但不会
     * 自动发出（异步泵已删除，物理发送只由显式 try_start() 启动）；
     * 扫频窗口内仅握手帧经 ack() 覆盖暂存 + try_start() 发出，残留业务帧
     * 被覆盖，不会占用总线。扫频/握手时序精密（会话/时隙/互发窗口均随
     * 扫频推导），握手路径跳过发前监听（LBT 仅由 app_link 业务 TX 相位编排）。 */
    (void)bsw_bfsk_mod_stop();

    /* 关闭 ADC，停止解调（发射模式不需要接收；显式 stop 归 IDLE 并关比较器，
     * 避免扫频发射期间解调器仍停留在 RUNNING 状态） */
    bsw_adc_ringbuf_disable();
    app_msg_receive_stop();
    
    /* 子阶段复位：每轮扫频会话都从逐点发送开始 */
    s_ctx.scan_phase = SCAN_PHASE_SWEEP;
    s_ctx.link_ready = 0;

    /* 计时总控：清零小循环计数，开始一轮全新扫频会话 */
    s_ctx.small_loop_count = 0;

    /* PA 预热期间不选择输出；会话计时从首个频点实际输出时开始 */
    s_ctx.sweep_start_tick     = SCAN_TICK_NOT_STARTED;
    s_ctx.sweep_output_started = 0U;
    s_ctx.scan_freq_index      = 0U;
    s_ctx.scan_freq_next_tick  = now_tick + MCAL_SYS_CFG_PA_WARMUP_MS;
    
    /* 预热期间保持 DAC 休眠，仅装载频点；sleep(false) 会立即应用活动槽，
     * 不能在预热阶段提前调用，否则旧载波会先输出到总线。 */
    (void)bsw_dac_wave_sleep(true);

    /* 功放上电：扫频点经 DAC 输出后必须经功放放大上总线，否则下级检不到扫频信号。
     * 失败仅日志诊断、不改流程：会话超时/小循环重试即诚实出口。
     * PA 上电后先预热 MCAL_SYS_CFG_PA_WARMUP_MS，再由 _run_sweep() 选择首个频点输出。 */
    if (bsw_power_ctrl_on(POWER_CH_PA) != POWER_CTRL_OK)
    {
        bsw_log("[SCAN] PA on fail, sweep may not reach peer\r\n");
    }

    /* 保持 DAC 休眠并装载第一个频点，预热完成前无任何载波输出 */
    uint16_t first_freq = APP_MSG_FREQ_START;
    (void)bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_0, first_freq);
    
    s_ctx.is_active = 1;
    bsw_led_set_state(LED_STATE_SCAN);
}

void app_scan_enter(uint32_t now_tick)
{
    /* 外部入口（fsm 转 NODE_SCAN）：一次全新的扫频会话。
     * _start_sweep_session() 清零小循环计数，保证每次会话都拥有完整的
     * SCAN_MAX_SMALL_LOOPS 次小循环预算。无大循环，不自动重扫。 */
    _start_sweep_session(now_tick);
}

void app_scan_stop(void)
{
    (void)bsw_dac_wave_sleep(true);
    (void)bsw_power_ctrl_off(POWER_CH_PA);
    bsw_adc_ringbuf_disable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    s_ctx.is_active = 0;
}

scan_phase_t app_scan_get_phase(void)
{
    return s_ctx.scan_phase;
}

/* ========== 子阶段内部实现 ========== */

static void _enter_wait_reply(uint32_t now_tick);
static ScanEvent_t _run_wait_reply(uint32_t now_tick);
static void _enter_send_ask_freq_pair(uint32_t now_tick);
static ScanEvent_t _run_send_ask_freq_pair(uint32_t now_tick);
static ScanEvent_t _run_wait_freq_pair(uint32_t now_tick);
static void _send_ask_freq_pair(uint32_t now_tick);
static void _arm_rx(uint32_t now_tick, bool reset_deadline);
static void _clear_reply_detect(void);
static void _abandon_scan(void);
static ScanEvent_t _small_loop_failed(uint32_t now_tick);

/**
 * @brief SCAN_PHASE_SWEEP：逐点发送扫频信号，会话到期后内部转入等待回应
 */
static ScanEvent_t _run_sweep(uint32_t now_tick)
{
    /* PA 预热届满后才选择首个频点；有效会话从实际输出时刻起算 */
    if (!s_ctx.sweep_output_started)
    {
        if ((int32_t)(now_tick - s_ctx.scan_freq_next_tick) < 0)
        {
            return SCAN_EVENT_NONE;
        }

        (void)bsw_dac_wave_select(BSW_DAC_WAVE_REG_0);
        (void)bsw_dac_wave_sleep(false);
        s_ctx.sweep_output_started = 1U;
        s_ctx.sweep_start_tick = now_tick;
        s_ctx.scan_freq_next_tick = now_tick + SCAN_FREQ_DURATION_MS;
    }

    /* 按 SCAN_FREQ_DURATION_MS 逐点切换 */
    if ((int32_t)(now_tick - s_ctx.scan_freq_next_tick) >= 0)
    {
        s_ctx.scan_freq_index++;
        
        if (s_ctx.scan_freq_index < APP_MSG_FREQ_COUNT)
        {
            uint16_t next_freq = APP_MSG_FREQ_START + (s_ctx.scan_freq_index * APP_MSG_FREQ_STEP);
            (void)bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_0, next_freq);
            (void)bsw_dac_wave_select(BSW_DAC_WAVE_REG_0);
            s_ctx.scan_freq_next_tick = now_tick + SCAN_FREQ_DURATION_MS;
        }
        else
        {
            /* COUNT 个频点全部发送完毕，停止 DAC；PA 保持到会话尾窗结束 */
            (void)bsw_dac_wave_sleep(true);
        }
    }
    
    /* 会话尾窗同时覆盖 PA 冷却，到期后转等待回应并关闭 PA */
    if ((now_tick - s_ctx.sweep_start_tick) >= SWEEP_SESSION_TIMEOUT_MS)
    {
        _enter_wait_reply(now_tick);
    }
    
    return SCAN_EVENT_NONE;
}

/**
 * @brief 进入等待下级回应子阶段（原 NODE_SCAN_WAIT_REPLY 状态入口，已降为内部函数）
 */
static void _enter_wait_reply(uint32_t now_tick)
{
    (void)bsw_dac_wave_sleep(true);
    (void)bsw_power_ctrl_off(POWER_CH_PA);  /* SWEEP→WAIT_1010 转接收，功放下电 */
    bsw_adc_ringbuf_enable();
    
    s_ctx.scan_phase                 = SCAN_PHASE_WAIT_1010;
    s_ctx.scan_wait_reply_start_tick = now_tick;
    s_ctx.reply_last_freq            = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_detected_f0          = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_detected_f1          = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_toggle_count         = 0;
    s_ctx.link_ready                 = 0;

    s_ctx.ask_tx_started             = 0U;
    s_ctx.ask_send_deadline          = SCAN_TICK_NOT_STARTED;
    s_ctx.tx_done_deadline           = SCAN_TICK_NOT_STARTED;
    s_ctx.peer_reply_deadline        = SCAN_TICK_NOT_STARTED;
}

/**
 * @brief 清空 1010 交替检测的累积状态
 */
static void _clear_reply_detect(void)
{
    s_ctx.reply_detected_f0  = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_detected_f1  = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_last_freq    = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_toggle_count = 0;
}

/**
 * @brief 小循环失败统一出口：等 1010 超时 / 握手收包超时都走这里
 * @param now_tick 当前时刻（ms）
 * @return SCAN_EVENT_GIVEUP（小循环用尽）/ SCAN_EVENT_NONE（继续下一小循环）
 *
 * @details
 *  1. 小循环计数 +1；未用尽 → 重开等 1010 窗口（回 WAIT_1010），
 *     等下级重发的 1010 信标重启握手；
 *  2. 小循环用尽 → _abandon_scan() + GIVEUP（回 NODE_LINKED + 上报 LINK_FAIL）。
 *     无大循环：坚持"没收到扫频命令不允许自动扫频"，不自动重扫。
 */
static ScanEvent_t _small_loop_failed(uint32_t now_tick)
{
    s_ctx.small_loop_count++;

    if (s_ctx.small_loop_count < SCAN_MAX_SMALL_LOOPS)
    {
        bsw_log("[SCAN] small loop %u/%u failed, re-wait 1010\r\n",
                (unsigned)s_ctx.small_loop_count, (unsigned)SCAN_MAX_SMALL_LOOPS);
        _enter_wait_reply(now_tick);
        return SCAN_EVENT_NONE;
    }

    _abandon_scan();
    return SCAN_EVENT_GIVEUP;
}

/**
 * @brief 放弃本轮扫频：作废下行频对、恢复默认方向、停软硬件，等待上级重新下发扫频命令
 *
 * @details
 *  两个失败出口共用（小循环全部用尽 / 握手途中频对被作废）。
 *  与监听侧 _reset_to_sweep() 对称：失败后不回滚到中间的握手阶段，
 *  而是整轮作废，由 app_node_fsm 收到 SCAN_EVENT_GIVEUP 后退回 NODE_LINKED。
 *  置起 scan_gave_up 标志，app_link_enter() 消费后向上报 ALARM_LINK_FAIL。
 */
static void _abandon_scan(void)
{
    bsw_log("[SCAN] scan abandoned: small_loops=%u, downlink invalidated\r\n",
            (unsigned)s_ctx.small_loop_count);

    /* 作废本轮学到的下行频对（未确认的握手结果不得残留） */
    app_msg_freq_clear_downlink();

    /* 恢复活动方向为本节点默认方向（有上级→UPLINK，井上无上级→DOWNLINK）。
     * 这只是业务预设；发送核心会按最终帧头 DST 重新裁决。工作态双通道接收
     * 是否可用由上/下行频对各自有效性决定，不再依赖 rx_pair() 或切接收方向。 */
    app_msg_freq_set_tx_dir(bsw_node_id_get() != BSW_NODE_ADDR_GROUND
                         ? APP_FREQ_DIR_UPLINK : APP_FREQ_DIR_DOWNLINK);

    s_ctx.link_ready = 0;
    _clear_reply_detect();

    /* 解调器必须显式回 IDLE，否则残留 RUNNING 会挡住下一次 start */
    app_msg_receive_stop();

    /* 停 DAC / ADC / 输入捕获，清活动标志 */
    app_scan_stop();

    /* 进入 SCAN 时可能保留旧业务暂存帧；失败结果必须优先于已作废事务的残留帧，
     * 否则单槽 BUSY 会让 app_link_enter() 的 LINK_FAIL 无法暂存。 */
    app_msg_send_flush();

    /* 通知 app_link：进 LINKED 时向上报 ALARM_LINK_FAIL[本机][下级] */
    app_link_notify_scan_gave_up();
}

/**
 * @brief 发送 ASK_FREQ_PAIR（广播，无载荷），请求下级回传 FREQ_PAIR 确认帧
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  该帧走握手覆盖式暂存通道 app_msg_send_ack() + 显式 try_start()：不排队、不自动重传。
 *  新握手方案不做帧级重发：收包窗口到期未收到 FREQ_PAIR 时退回最近公共
 *  检查点 WAIT_1010，等下级重发 1010 信标（下级在自己的 WAIT_ASK 超时后重发）。
 *  目的地址用广播：此时还没学到下级地址，地址由对方的 FREQ_PAIR 回复
 *  （SRC 字段）带回。
 */
static void _send_ask_freq_pair(uint32_t now_tick)
{
    proto_frame_t frame;
    memset(&frame, 0, sizeof(frame));

    frame.addr.dst          = BSW_NODE_ADDR_BROADCAST;
    frame.addr.src          = bsw_node_id_get();
    frame.type_info.type    = PROTO_TYPE_ASK;
    frame.type_info.msg_num = PROTO_ASK_FREQ_PAIR;
    frame.payload_len       = SCAN_FREQ_PAIR_PAYLOAD_SIZE;  /* 无载荷：解出合法帧即频点正确 */

    if (app_msg_send_ack(&frame) == MSG_SEND_OK)
    {
        /* 同步半双工：只有新 ASK 已成功暂存才允许启动物理发送。 */
        (void)app_msg_send_try_start();
    }
    else
    {
        /* 暂存失败不得误发旧 pending；保留原有时限，随后走收包/小循环超时。 */
        app_msg_send_flush();
        bsw_log("[SCAN] ASK stage failed, no frame transmitted\r\n");
    }

    /* 无论发送是否被接受，都进入“等发完再开解调”段；失败时由现有 deadline
     * 和 peer_reply 超时收敛，不会忙等。 */
    s_ctx.ask_tx_started = 1U;
    s_ctx.tx_done_deadline = now_tick + SCAN_TX_ASK_FREQ_PAIR_DONE_MAX_MS;
}

/**
 * @brief 启动解调器接收下级 FREQ_PAIR
 * @param now_tick       当前时刻（ms）
 * @param reset_deadline true = 重开一个收包窗口；false = 窗口截止保持不变
 *
 * @details
 *  reset_deadline=false 用于“缓冲满/CRC 错后重启解调”的路径：同一轮握手内
 *  多次重启不能无限延长等待时间，否则超时退回逻辑永远不会触发。
 */
static void _arm_rx(uint32_t now_tick, bool reset_deadline)
{
    const app_freq_pair_t *p_pair = app_msg_freq_downlink();
    uint8_t local_addr = bsw_node_id_get();

    if (!app_msg_freq_is_locked(p_pair))
    {
        /* 下行频对丢失（被外部作废）→ 解调器无从调谐，交由上层超时处理 */
        return;
    }

    /* 丢弃残留半帧后重启解调（与 app_link / app_scan_listen 一致）；
     * 扫频只收下级 downlink 一侧，另一侧传 0 禁用 */
    app_msg_receive_start(p_pair->f0_dhz,
                          p_pair->f1_dhz,
                          0u,
                          0u,
                          APP_MSG_FREQ_BIT_PERIOD_MS,
                          local_addr,
                          now_tick);

    if (reset_deadline)
    {
        s_ctx.peer_reply_deadline = now_tick + SCAN_WAITE_ASK_FREQ_PAIR_TIMEOUT_MS;
    }
}

/**
 * @brief 进入发 ASK_FREQ_PAIR 子阶段（1010 已确认、下行频对已写入）
 * @param now_tick  当前时刻（ms）
 *
 * @details
 *  先关 ADC（接下来改用 TIM1 输入捕获收帧），并统一停解调。
 *  记录一个延迟发送时刻：对端的 1010 波形及其末载波冷却通常还没结束，立即回帧
 *  会空中相撞（半双工，对方此时还没切到接收），必须等满 SCAN_1010_TAIL_MS 再发。
 */
static void _enter_send_ask_freq_pair(uint32_t now_tick)
{
    bsw_adc_ringbuf_disable();
    app_msg_receive_stop();

    s_ctx.scan_phase              = SCAN_PHASE_SEND_ASK_FREQ_PAIR;
    s_ctx.ask_send_deadline       = now_tick + SCAN_1010_TAIL_MS;
    s_ctx.tx_done_deadline        = SCAN_TICK_NOT_STARTED;
    s_ctx.peer_reply_deadline     = SCAN_TICK_NOT_STARTED;
    s_ctx.link_ready              = 0;

    _clear_reply_detect();
}

/**
 * @brief SCAN_PHASE_WAIT_1010：等 1010 回应，小循环窗口超时走失败计数
 */
static ScanEvent_t _run_wait_reply(uint32_t now_tick)
{
    /* 小循环窗口内无 1010（下级不存在 / 频点不匹配 / 波形未检出）→
     * 小循环失败：重开窗口 / GIVEUP 由 _small_loop_failed 决策 */
    if ((int32_t)(now_tick - s_ctx.scan_wait_reply_start_tick)
        >= (int32_t)SCAN_WAIT_1010_TIMEOUT_MS)
    {
        return _small_loop_failed(now_tick);
    }

    return SCAN_EVENT_NONE;
}

/**
 * @brief SCAN_PHASE_SEND_ASK_FREQ_PAIR：发 ASK_FREQ_PAIR，发完开解调收 FREQ_PAIR
 * @param now_tick 当前时刻（ms）
 * @return SCAN_EVENT_GIVEUP / SCAN_EVENT_NONE
 *
 * @details
 *  内部用独立 ask_tx_started 区分两个子阶段：
 *  1. 未启动：等 1010 波形收尾（SCAN_1010_TAIL_MS）后发送一次 ASK_FREQ_PAIR
 *  2. 已启动：等发射机回 IDLE 后再启动解调，避免自干扰；
 *     tx_done_deadline 即使因回绕为 0，也不会被误判成未启动
 */
static ScanEvent_t _run_send_ask_freq_pair(uint32_t now_tick)
{
    /* ---- 子阶段 1：1010 刚确认，等对端把这一轮回应发完 ---- */
    if (!s_ctx.ask_tx_started)
    {
        if (!app_msg_freq_is_locked(app_msg_freq_downlink()))
        {
            /* 下行频对在握手途中被作废，无法组帧，继续等待无意义 → 整轮放弃 */
            _abandon_scan();
            return SCAN_EVENT_GIVEUP;
        }

        if ((int32_t)(now_tick - s_ctx.ask_send_deadline) >= 0)
        {
            _send_ask_freq_pair(now_tick);
        }
        return SCAN_EVENT_NONE;
    }

    /* ---- 子阶段 2：ASK_FREQ_PAIR 已发出，等发射机回 IDLE 再开解调 ---- */
    if (!app_msg_freq_is_locked(app_msg_freq_downlink()))
    {
        /* 频对在等发完期间被作废：解调器无从调谐，继续等待无意义 → 整轮放弃，
         * 不能留在本段空转（tx_done 恒真后会每 tick 空跑） */
        _abandon_scan();
        return SCAN_EVENT_GIVEUP;
    }

    /* 发完 = 调制器回 IDLE 且无暂存待发帧：try_start() 失败时 ASK 仍暂存，
     * 单判 IDLE 会误判发完提前开解调（同 app_link 范式） */
    bool tx_done = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE) && !app_msg_send_has_pending();
    bool expired = ((int32_t)(now_tick - s_ctx.tx_done_deadline) >= 0);

    if (tx_done || expired)
    {
        /* A-5：兜底到期仍未发完（!tx_done 即 expired 且调制器忙或 ASK 仍暂存）：
         * 先强制停调制器（关 PA 释放总线、回 IDLE 使解调守卫放行）+ 丢弃暂存 ASK
         * （防陈旧握手帧随后续 LINKED 进场被 app_link_enter 当业务帧误发），
         * 再开解调。与 app_link._run_mod / app_scan_listen 兜底同范式。
         * 正常 tx_done 路径调制器已 IDLE 且无暂存，不进此分支、零行为变化。 */
        if (!tx_done)
        {
            (void)bsw_bfsk_mod_stop();
            app_msg_send_flush();
            bsw_log("[SCAN] ASK tx done timeout, mod forced stop + pending flushed\r\n");
        }
        _arm_rx(now_tick, true);
        s_ctx.scan_phase = SCAN_PHASE_WAIT_ASK_FREQ_PAIR;
    }
    return SCAN_EVENT_NONE;
}

/**
 * @brief SCAN_PHASE_WAIT_FREQ_PAIR：解调收下级 FREQ_PAIR
 * @param now_tick 当前时刻（ms）
 * @return SCAN_EVENT_LINKED / SCAN_EVENT_GIVEUP / SCAN_EVENT_NONE
 *
 * @details
 *  收到 FREQ_PAIR 后交给 frame_handler 分派：frame_handler 校验频对匹配后会写下级
 *  地址、落盘，并调 app_scan_on_freq_pair_accepted() 置起建链完成标志（三次握手，
 *  不再回 ACK）。本函数检测到该标志后停解调并上报 SCAN_EVENT_LINKED。
 *  收包窗口超时不做帧级重发：按小循环失败处理（回 WAIT_1010 等下级重发
 *  1010 信标 / GIVEUP，由 _small_loop_failed 决策）。
 */
static ScanEvent_t _run_wait_freq_pair(uint32_t now_tick)
{
    msg_receive_event_t ev = app_msg_receive_run(now_tick);

    if (ev == MSG_RECEIVE_EVENT_FRAME)
    {
        proto_frame_t frame;
        if (app_msg_receive_take_frame(&frame) == PROTO_ERR_OK)
        {
            /* 统一分派：frame_handler 在 NODE_SCAN + WAIT_FREQ_PAIR 收到 FREQ_PAIR
             * 时会写下级地址、落盘，并调 app_scan_on_freq_pair_accepted() 置起
             * link_ready（三次握手不再回 ACK）。 */
            frame_handler_ret_t ret = app_frame_handler_dispatch(&frame, now_tick, NULL);
            if (ret != FRAME_HANDLER_OK)
            {
                /* 失败时 link_ready 必不置起（frame_handler 任一步校验不过即丢帧、不做写入），
                 * 继续等待交 peer_reply 超时出口；此处仅补诊断日志，与 app_link 一致 */
                bsw_log("[SCAN] WARN: dispatch failed ret=%d type=%u src=%u\r\n",
                        (int)ret,
                        (unsigned)frame.type_info.type,
                        (unsigned)frame.addr.src);
            }

            /* FREQ_PAIR 已受理：停解调，直接上报 LINKED（无 ACK 需等发完） */
            if (s_ctx.link_ready)
            {
                app_msg_receive_stop();
                return SCAN_EVENT_LINKED;
            }
        }
        return SCAN_EVENT_NONE;
    }

    /* 协议层解析出错（CRC 等）→ 丢半帧重启，收包窗口截止不变 */
    if (ev == MSG_RECEIVE_EVENT_ERROR)
    {
        (void)app_msg_receive_last_error();
        _arm_rx(now_tick, false);
        return SCAN_EVENT_NONE;
    }

    /* ---- 收包窗口超时：不做帧级重发，按小循环失败处理 ----
     * 下级在自己的总控超时后会重发 1010 信标，扫频方回 WAIT_1010（重开
     * 等 1010 窗口）接住它即可重启握手；若下级已放弃（退回 SWEEP），窗口内
     * 等不到 1010 → 由 _small_loop_failed 重开窗口或 GIVEUP */
    if ((int32_t)(now_tick - s_ctx.peer_reply_deadline) >= 0)
    {
        app_msg_receive_stop();
        return _small_loop_failed(now_tick);
    }

    return SCAN_EVENT_NONE;
}

/**
 * @brief 通告：下级 FREQ_PAIR 回复已受理，建链完成
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  仅在 SCAN_PHASE_WAIT_FREQ_PAIR 阶段有意义（其余阶段收到该通告说明握手时序
 *  异常，忽略即可）。受理后置起 link_ready，_run_wait_freq_pair() 检测到该标志
 *  后停解调并上报 SCAN_EVENT_LINKED（三次握手不再回 ACK，无需等发送完成）。
 */
void app_scan_on_freq_pair_accepted(uint32_t now_tick)
{
    (void)now_tick;

    if (s_ctx.scan_phase != SCAN_PHASE_WAIT_ASK_FREQ_PAIR)
    {
        return;
    }

    s_ctx.link_ready = 1;

    /* 下行建链完成：通知 app_link，进 LINKED 时若该下游曾被报死则上报
     * ALARM_LINK_RESTORE（上游中继转发时同步清除故障缓存） */
    app_link_notify_downstream_relinked();
}

ScanEvent_t app_scan_run(uint32_t now_tick)
{
    if (!s_ctx.is_active)
    {
        return SCAN_EVENT_NONE;
    }

    switch (s_ctx.scan_phase)
    {
        case SCAN_PHASE_SWEEP:
            return _run_sweep(now_tick);

        case SCAN_PHASE_WAIT_1010:
            return _run_wait_reply(now_tick);

        case SCAN_PHASE_SEND_ASK_FREQ_PAIR:
            return _run_send_ask_freq_pair(now_tick);

        case SCAN_PHASE_WAIT_ASK_FREQ_PAIR:
            return _run_wait_freq_pair(now_tick);

        default:
            return SCAN_EVENT_NONE;
    }
}

void app_scan_on_freq_detected(uint16_t f_dhz,
                               uint16_t amplitude,
                               uint32_t now_tick)
{
    /* 子阶段门禁：只在本机静默等回应的阶段检测 1010。
     * - SWEEP 期间本机正在发射，检测结果必然是自己发出的扫频信号；
     * - WAIT_REPLY 之后已确认频对、ADC 已关，此时注入的都是关断前残留的迟到结果，
     *   若继续累积会重复触发 _enter_send_ask_freq_pair，把发送时刻反复推迟。 */
    if (s_ctx.scan_phase != SCAN_PHASE_WAIT_1010)
    {
        return;
    }

    /* 忽略幅度过低的信号（噪声） */
    if (amplitude < SCAN_REPLY_AMP_MIN_THRESHOLD)
    {
        return;
    }

    /* 第一次检测到频率：暂存为候选 f0 */
    if (s_ctx.reply_detected_f0 == APP_FREQ_NOT_LOCKED)
    {
        s_ctx.reply_detected_f0  = f_dhz;
        s_ctx.reply_last_freq    = f_dhz;
        s_ctx.reply_toggle_count = 0;
        return;
    }

    /* 第二个频率：与 f0 差得够远才认作 f1 */
    if (s_ctx.reply_detected_f1 == APP_FREQ_NOT_LOCKED)
    {
        int32_t freq_diff = (int32_t)f_dhz - (int32_t)s_ctx.reply_detected_f0;

        if ((freq_diff <= -(int32_t)REPLY_FREQ_DIFF_MIN_DHZ)
            || (freq_diff >= (int32_t)REPLY_FREQ_DIFF_MIN_DHZ))
        {
            s_ctx.reply_detected_f1  = f_dhz;
            s_ctx.reply_last_freq    = f_dhz;
            s_ctx.reply_toggle_count = 1;   /* 第一次切换 */
        }
        return;
    }

    /* 已有候选 f0/f1：把当前频率归到最近的那个，容差外视为噪声 */
    int32_t diff_to_f0 = (int32_t)f_dhz - (int32_t)s_ctx.reply_detected_f0;
    int32_t diff_to_f1 = (int32_t)f_dhz - (int32_t)s_ctx.reply_detected_f1;

    if (diff_to_f0 < 0) diff_to_f0 = -diff_to_f0;
    if (diff_to_f1 < 0) diff_to_f1 = -diff_to_f1;

    uint16_t current_freq;
    if ((diff_to_f0 < diff_to_f1) && (diff_to_f0 < (int32_t)REPLY_FREQ_TOLERANCE_DHZ))
    {
        current_freq = s_ctx.reply_detected_f0;
    }
    else if (diff_to_f1 < (int32_t)REPLY_FREQ_TOLERANCE_DHZ)
    {
        current_freq = s_ctx.reply_detected_f1;
    }
    else
    {
        /* 两个候选都对不上 → 噪声，重新累积 */
        _clear_reply_detect();
        return;
    }

    /* 未发生切换：继续等下一个半周期 */
    if (current_freq == s_ctx.reply_last_freq)
    {
        return;
    }

    s_ctx.reply_last_freq = current_freq;
    s_ctx.reply_toggle_count++;

    if (s_ctx.reply_toggle_count < REPLY_1010_MIN_TOGGLE_COUNT)
    {
        return;
    }

    /* 确认是 1010 交替波形：排序成 f0 < f1，并校验落在频点表内 + 最小间隔 */
    uint16_t f0 = s_ctx.reply_detected_f0;
    uint16_t f1 = s_ctx.reply_detected_f1;

    if (f0 > f1)
    {
        uint16_t tmp = f0;
        f0 = f1;
        f1 = tmp;
    }

    if ((!app_msg_freq_is_valid(f0))
        || (!app_msg_freq_is_valid(f1))
        || ((uint16_t)(f1 - f0) < SCAN_REPLY_MIN_FREQ_GAP_DHZ))
    {
        _clear_reply_detect();   /* 不是有效频对，继续等 */
        return;
    }

    /* 写频点权威源：扫频方建立的是下级链路，收发同侧都指向下行频对 */
    (void)app_msg_freq_set_downlink(f0, f1);
    app_msg_freq_set_tx_dir(APP_FREQ_DIR_DOWNLINK);

    /* 关 ADC，转入发 ASK_FREQ_PAIR（先等对端 1010 收尾，再发 ASK_FREQ_PAIR） */
    _enter_send_ask_freq_pair(now_tick);
}
