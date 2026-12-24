/**
 * @file    app_scan_listen.c
 * @brief   扫频监听模块 - NODE_SCAN_LISTEN 主状态的全部业务实现
 * 
 * @details
 * 功能职责（五阶段子状态机，原 NODE_PRE_LINKED 已折叠进来）：
 * - LISTEN_PHASE_SELECT_FREQ        ：监听上级扫频、累积幅度表、会话到期决选频对
 * - LISTEN_PHASE_QUIET_OBSERVE：静默观察等待自己的时隙，监测总线避让他人
 * - LISTEN_PHASE_REPLY_1010   ：在决选频对上回发 1010 波形
 * - LISTEN_PHASE_WAIT_ASK_FREQ_PAIR：等待上级 ASK_FREQ_PAIR 确认，校验频对后回复
 * - LISTEN_PHASE_SEND_ASK_FREQ_PAIR：回传 FREQ_PAIR，等发完 → LINKED（三次握手无 WAIT_ACK）
 * 
 * 架构：
 * - 子阶段推进、上行频点写入（app_msg_freq）、失败回退（clear_uplink +
 *   退回 SWEEP）全部内部完成，对外只上报 SCAN_LISTEN_EVENT_LINKED
 * - app_scan_listen_get_phase() 只读，供 app_frame_handler 帧过滤
 * 
 * 并发安全：
 * - 模块维护的所有静态数据由 Fsm 任务独占（app_node_fsm 与 app_freq_detector_task 同任务串行）
 * - 幅度表由 Fsm 任务上下文经 app_scan_listen_on_freq_detected() 注入（非 ISR）
 * - 不含锁/信号量；单任务上下文天然无竞态
 */

#include "app_scan_listen.h"
#include "app_scan.h"       /* SWEEP_SESSION_TIMEOUT_MS（收发两侧共享的扫频会话时长） */
#include "app_node_fsm.h"   /* APP_BFSK_BIT_PERIOD_MS（协议级共享码元周期） */
#include "app_msg_freq.h"   /* APP_MSG_FREQ_* 常数 */
#include "app_sweep_ident.h" /* 扫频识别共享算法（幅度表 max-hold + 频对决选），与 LINKED 偷看共用门限 */
#include "bsw_adc_ringbuf.h" /* ADC 环形缓冲操作 */
#include "mcal_timer.h"      /* 定时器控制 */
#include "bsw_led.h"         /* LED 指示 */
#include "bsw_dac_wave.h"      /* DDS 发射频率配置 */
#include "bsw_power_ctrl.h"   /* 功放电源开关（1010 上总线前必须上电） */
#include "bsw_node_id.h"     /* 应答时间槽 */
#include "app_msg_receive.h"  /* 解调接收 */
#include "bsw_bfsk_mod.h"    /* 调制器状态查询（等回复帧发完）*/
#include "app_msg_send.h"    /* 发送握手回复帧 */
#include "bsw_proto.h"       /* 协议层接口 */
#include "app_frame_handler.h" /* 握手帧统一分派（ASK_FREQ_PAIR） */
#include "bsw_log.h"          /* 诊断日志 */
#include <string.h>

/* ============================================================================ */
/* 扫频监听宏定义 - 频点和幅度表相关                                              */
/* ============================================================================ */

/* 扫频会话超时 SWEEP_SESSION_TIMEOUT_MS 直接引用 app_scan.h 的共享定义
 * （(COUNT×DWELL_BITS+1)×比特周期），收发两侧同源，随扫频范围自动推导，不再私有副本。 */

/* ============================================================================ */
/* 扫频监听宏定义 - 标志和算法参数                                               */
/* ============================================================================ */

/**
 * @brief 未启动标记
 * @details 用于初始化扫频开始时刻，表示扫频还未开始
 */
#define SWEEP_NOT_STARTED               (0U)

/* ============================================================================ */
/* 握手子状态机宏定义 - 模块内部参数                                              */
/* ============================================================================ */

/**
 * @brief 握手总线检测周期（ms）= 能量窗长（当前 100ms）
 * @details QUIET_OBSERVE 阶段每隔该周期检测一次总线信号（避让他人），
 *          与能量窗口时长一致，每次检测恰好覆盖一个完整窗口。
 *          与比特周期解耦（由 MCAL_SYS_CFG_ENERGY_WINDOW_MS 推导）。
 */
#define LISTEN_BUS_CHECK_INTERVAL_MS    (MCAL_SYS_CFG_ENERGY_WINDOW_MS)

/* 强能量需连续持续此时长（2×能量窗，当前 200ms）才认定"有人在回 1010 应答"：
 * 1010 是长时间持续波形（握手以秒计），噪声是瞬时的，
 * 用持续时长区分二者，避免噪声抖动造成误退让。
 * 与比特周期解耦（2 次确认 × 检查间隔 100ms）。 */
#define LISTEN_REPLY_CONFIRM_MS         (2U * MCAL_SYS_CFG_ENERGY_WINDOW_MS)

/* ============================================================================ */
/* 内部数据结构 - 模块上下文                                                     */
/* ============================================================================ */

/**
 * @brief 扫频监听和预链接上下文
 * 
 * @rationale:
 *   状态需要在多个函数间持久化，必须使用文件作用域静态变量
 *   避免全局污染，降低测试成本
 * 
 * @thread-safe:
 *   - 访问者：Fsm 任务独占（app_node_fsm 驱动子阶段，app_freq_detector_task 注入幅度表，同任务串行）
 *   - 同步机制：单任务上下文，无需锁；幅度表经 app_scan_listen_on_freq_detected() 注入
 *   - 幅度表更新与读取均在 Fsm 任务内串行执行（无竞态）
 *   - 握手子阶段：app_node_fsm 独占驱动（仅通过 app_scan_listen_run()，子阶段推进全部内部完成）
 */
static struct
{
    /* ===== 扫频监听相关 ===== */
    uint16_t amp_table[APP_MSG_FREQ_COUNT];  /* COUNT 个频点的幅度表，ADC ISR 更新 */
    uint32_t start_tick;                     /* 扫频会话开始时刻（ms） */
    uint8_t  is_active;                      /* 标志：正在监听（1）或已停止（0） */
    uint8_t  is_initialized;                 /* 标志：初始化完成 */
    
    /* ===== 握手子状态机相关（原 NODE_PRE_LINKED 已折叠为本状态子阶段） ===== */
    listen_phase_t listen_phase;             /* 当前子阶段（SWEEP/QUIET_OBSERVE/SELF_REPLY/WAIT_ASK_FREQ_PAIR/SEND_FREQ_PAIR） */
    uint32_t       phase_enter_tick;         /* 进入当前阶段的时刻（ms） */
    uint32_t       bus_check_last_tick;      /* 上次检查总线的时刻（ms），QUIET_OBSERVE 用 */
    uint8_t        bus_busy_streak;          /* QUIET_OBSERVE 连续检出强能量的次数（每次覆盖一个能量窗采样窗口） */
    uint16_t       hs_f0_dhz;                /* 握手频对低频点（0.1Hz 单位），SWEEP 决选成功后写入 */
    uint16_t       hs_f1_dhz;                /* 握手频对高频点（0.1Hz 单位） */
    bool           self_reply_started;         /* 标志：PA 预热完成、1010 实际输出已开始 */
    uint32_t       self_reply_wave_start_tick; /* 有效 1010 波形开始时刻（ms） */
    bool           self_reply_cur_is_f0;       /* 标志：当前发送 f0（true）还是 f1（false） */
    uint32_t       self_reply_next_bit_tick;   /* 下一个码元切换时刻（ms），SELF_REPLY 用 */
    uint8_t        resend_1010_count;        /* ② 握手总控超时后重发 1010 的重试计数 */

    /* SEND_FREQ_PAIR 回传 FREQ_PAIR 后等调制器回 IDLE 的截止时刻（ms） */
    uint32_t           send_freq_pair_tx_done_deadline;

    /* 握手总控截止时刻（ms）：1010 及冷却结束起算 SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS
     * （当前 30060ms = 4.06s 收尾同步 + 13s 收扫频方回复 + 13s 我方回复）建链总预算，
     * 跨多次解调重启累计，到期未建链 → 直接重发 1010 或放弃 */
    uint32_t           handshake_total_deadline;
} s_ctx = {0};

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

/* ============================================================================ */
/* 内部函数声明                                                                  */
/* ============================================================================ */

/* 子状态机内部函数（折叠后不再对 app_node_fsm 暴露） */
static void _enter_handshake(uint32_t now_tick);
static void _reset_to_sweep(const char *p_reason);
static void _run_sweep(uint32_t now_tick);
static void _run_quiet_observe(uint32_t now_tick);
static void _enter_reply_1010(uint32_t now_tick);
static void _run_self_reply(uint32_t now_tick);
static ScanListenEvent_t _run_wait_ask_freq_pair(uint32_t now_tick);
static ScanListenEvent_t _run_send_freq_pair(uint32_t now_tick);
static void _set_phase(listen_phase_t phase, uint32_t now_tick);
static uint32_t _phase_elapsed(uint32_t now_tick);
static bool _bus_check_due(uint32_t now_tick);
static bool _bit_toggle_due(uint32_t now_tick);
static bool _toggle_bit(uint32_t now_tick);
static bool _try_retry(void);

/* 非法地址只需在首次决选成功时提醒一次；启动日志仍保留原始 hard_id 数值。 */
static bool s_invalid_addr_logged = false;

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

void app_scan_listen_init(void)
{
    /* 清零所有字段，包括预链接子状态机数据 */
    memset(&s_ctx, 0, sizeof(s_ctx));
    
    s_invalid_addr_logged = false;

    /* 初始化完成标记 */
    s_ctx.is_initialized = 1;
}

void app_scan_listen_enter(uint32_t now_tick)
{
    (void)now_tick;  /* 暂未使用，预留给未来扩展 */

    /* 为什么：清空幅度表，准备新一轮监听 */
    memset(s_ctx.amp_table, 0, sizeof(s_ctx.amp_table));
    
    /* 重置计时器 */
    s_ctx.start_tick   = 0;
    
    /* 标记为活动状态 */
    s_ctx.is_active = 1;
    
    /* 子阶段复位：进入 NODE_SCAN_LISTEN 一律从扫频监听开始 */
    s_ctx.listen_phase = LISTEN_PHASE_SELECT_FREQ;
    
    /* 硬件配置：启用 ADC 环形缓冲（开始接收信号） */
    bsw_adc_ringbuf_enable();
    
    /* 硬件配置：停止定时器输入捕获（监听模式不需要解调） */
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    
    /* 用户反馈：LED 显示监听状态 */
    bsw_led_set_state(LED_STATE_LISTEN);
}

void app_scan_listen_stop(void)
{
    /* 标记为非活动状态 */
    s_ctx.is_active = 0;
    
    /* 硬件配置：禁用 ADC 环形缓冲 */
    bsw_adc_ringbuf_disable();
}

void app_scan_listen_on_freq_detected(uint16_t f_dhz, uint16_t amplitude, uint32_t now_tick)
{
    /* 子阶段门禁：仅 SWEEP 阶段累积幅度表。
     * 握手期间（QUIET_OBSERVE/SELF_REPLY/WAIT_ASK_FREQ_PAIR/SEND_FREQ_PAIR）
     * 总线上是本机发射或他人应答，喂进来会污染幅度表并引发重复决选 */
    if (s_ctx.listen_phase != LISTEN_PHASE_SELECT_FREQ)
    {
        return;
    }

    uint8_t idx = app_msg_freq_to_index(f_dhz);
    if (idx == APP_MSG_FREQ_INVALID_INDEX)
    {
        return;
    }

    app_sweep_ident_update(s_ctx.amp_table, idx, amplitude);

    /* 首次命中才启动会话倒计时（SWEEP_SESSION_TIMEOUT_MS），之后的命中只累积幅度 */
    if (s_ctx.start_tick == SWEEP_NOT_STARTED)
    {
        s_ctx.start_tick = now_tick;
    }
}

ScanListenEvent_t app_scan_listen_run(uint32_t now_tick)
{
    switch (s_ctx.listen_phase)
    {
    case LISTEN_PHASE_SELECT_FREQ:
        _run_sweep(now_tick);
        break;

    case LISTEN_PHASE_QUIET_OBSERVE:
        _run_quiet_observe(now_tick);
        break;

    case LISTEN_PHASE_REPLY_1010:
        _run_self_reply(now_tick);
        break;

    case LISTEN_PHASE_WAIT_ASK_FREQ_PAIR:
        return _run_wait_ask_freq_pair(now_tick);

    case LISTEN_PHASE_SEND_ASK_FREQ_PAIR:
        return _run_send_freq_pair(now_tick);

    default:
        break;
    }

    return SCAN_LISTEN_EVENT_NONE;
}

/**
 * @brief SWEEP 子阶段：会话（SWEEP_SESSION_TIMEOUT_MS）到期决选，成功则写入频对并转入握手
 * @param now_tick 当前时刻（ms）
 *
 * @details 业务内聚：决选成功 → 写上行频点与方向（原 app_node_fsm 的
 *          _state_run_scan_listen 职责）→ _enter_handshake()。
 *          决选失败只复位计时，留在 SWEEP 等下一轮上级扫频，不产生对外事件。
 */
static void _run_sweep(uint32_t now_tick)
{
    if (s_ctx.start_tick == SWEEP_NOT_STARTED)
    {
        return;
    }

    if ((uint32_t)(now_tick - s_ctx.start_tick) < SWEEP_SESSION_TIMEOUT_MS)
    {
        return;
    }

    /* 会话结束：先复位计时，无论决选成败，下一轮都要从首次命中重新计时 */
    s_ctx.start_tick   = SWEEP_NOT_STARTED;

    uint16_t f0_dhz = 0, f1_dhz = 0;
    if (app_sweep_ident_select(s_ctx.amp_table, &f0_dhz, &f1_dhz) != 0)
    {
        /* 决选失败同步清幅度表（与偷看到期清表一致）：
         * 防上轮陈旧 max-hold 污染下轮决选 */
        memset(s_ctx.amp_table, 0, sizeof(s_ctx.amp_table));
        return;  /* 留在 SWEEP 重新监听 */
    }

    /* 未配置/损坏地址只监听，不得进入任何握手发射路径。 */
    if (!bsw_node_id_is_valid())
    {
        app_msg_freq_clear_uplink();
        memset(s_ctx.amp_table, 0, sizeof(s_ctx.amp_table));
        if (!s_invalid_addr_logged)
        {
            bsw_log("[LISTEN] invalid local address, 1010 reply disabled\r\n");
            s_invalid_addr_logged = true;
        }
        return;
    }

    /* 决选出的频对来自上级扫频 → 本节点的上行频对。
     * 频点/方向写入内聚到本模块，状态机零业务写入（与原 fsm 行为一致） */
    (void)app_msg_freq_set_uplink(f0_dhz, f1_dhz);
    app_msg_freq_set_tx_dir(APP_FREQ_DIR_UPLINK);
    s_ctx.hs_f0_dhz = f0_dhz;
    s_ctx.hs_f1_dhz = f1_dhz;

    _enter_handshake(now_tick);
}

/* ============================================================================ */
/* 握手子状态机内部实现                                                        */
/* ============================================================================ */

/**
 * @brief 进入握手子状态机（SWEEP 决选成功后由 _run_sweep 调用）
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *   初始化握手阶段的硬件配置和子状态机参数：
 *   1. 启用 ADC 环形缓冲（用于 QUIET_OBSERVE 阶段监测总线）
 *   2. 停止定时器输入捕获
 *   3. 子阶段切到 LISTEN_PHASE_QUIET_OBSERVE
 *   4. 清零码元节拍与重试计数
 *   （LED 保持 LISTEN：只指示主状态，握手子阶段不切换 LED）
 * 
 * @note 握手频对 hs_f0_dhz/hs_f1_dhz 由 _run_sweep() 先行写入，本函数不复位
 */
static void _enter_handshake(uint32_t now_tick)
{
    /* 硬件配置 */
    bsw_adc_ringbuf_enable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    
    /* 为什么：初始化握手子状态机的节拍与重试计数；总控截止清零，
     * 由本轮首次 1010 及冷却结束（_run_self_reply）锚定 */
    s_ctx.bus_check_last_tick         = now_tick;
    s_ctx.self_reply_started          = false;
    s_ctx.self_reply_wave_start_tick  = 0U;
    s_ctx.self_reply_cur_is_f0        = true;
    s_ctx.self_reply_next_bit_tick    = 0U;
    s_ctx.resend_1010_count           = 0;
    s_ctx.handshake_total_deadline    = 0;
    
    /* 子阶段切到静默观察（同时记录进入时刻、清除握手收尾标志）*/
    _set_phase(LISTEN_PHASE_QUIET_OBSERVE, now_tick);
}

/**
 * @brief 放弃握手，回到 SWEEP 子阶段重新监听
 * @param p_reason 放弃原因（英文短语，供诊断日志区分出口）
 *
 * @details
 *   三个 giveup 出口共用：QUIET_OBSERVE 检测到他人应答、WAIT_ASK_FREQ_PAIR 重发次数用尽、
 *   SEND_FREQ_PAIR 发送失败/兜底超时。
 *   原 NODE_PRE_LINKED → NODE_SCAN_LISTEN 的主状态回退已折叠为本函数，
 *   对外行为与原先一致：作废上行频对 + 按 app_scan_listen_enter() 复位软硬件。
 */
static void _reset_to_sweep(const char *p_reason)
{
    bsw_log("[LISTEN] handshake give up: %s\r\n", p_reason);

    /* 静默发射机：giveup 可能发生在重发路径之后，功放若仍在输出会污染总线 */
    (void)bsw_dac_wave_sleep(true);
    (void)bsw_power_ctrl_off(POWER_CH_PA);
    
    /* 作废本轮决选出的上行频对（与 app_link 断链出口行为一致）*/
    app_msg_freq_clear_uplink();
    
    /* 清除握手中间态（重试计数与总控截止复位；
     * TX 截止时刻进入 SEND_FREQ_PAIR 时重写，总控截止下轮首次 1010 及冷却结束时锚定） */
    s_ctx.resend_1010_count        = 0;
    s_ctx.handshake_total_deadline = 0;
    
    /* 复用监听入口：清幅度表、复位会话计时、开 ADC、关 IC、LED 回 LISTEN，
     * 并把子阶段复位为 LISTEN_PHASE_SELECT_FREQ */
    app_scan_listen_enter(0U);
}

/**
 * @brief 获取当前子阶段（供 app_frame_handler 做接收帧过滤门禁）
 * @return 当前子阶段（SWEEP/QUIET_OBSERVE/SELF_REPLY/WAIT_ASK_FREQ_PAIR/SEND_FREQ_PAIR）
 */
listen_phase_t app_scan_listen_get_phase(void)
{
    return s_ctx.listen_phase;
}

/**
 * @brief 设置握手子阶段并记录进入时刻
 * @param phase 目标子阶段
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *   特殊逻辑：进入 LISTEN_PHASE_REPLY_1010 时复位预热状态，从 f0 准备起发；
 *   有效波形起点和下一个码元切换时刻在预热完成后锚定。
 */
static void _set_phase(listen_phase_t phase, uint32_t now_tick)
{
    s_ctx.listen_phase     = phase;
    s_ctx.phase_enter_tick = now_tick;
    
    /* 进入 QUIET_OBSERVE：确保 ADC 能量采样在运行，并复位强能量累计。
     * 仅首次入口 _enter_handshake 会进入本阶段（已开 ADC，此处幂等重开）；
     * 超时重发已改为直接进 REPLY_1010，不再经过静默观察 */
    if (phase == LISTEN_PHASE_QUIET_OBSERVE)
    {
        (void)bsw_adc_ringbuf_enable();
        s_ctx.bus_busy_streak = 0u;
    }

    /* 进入 SELF_REPLY：每轮都重新初始化预热状态；实际输出时再由
     * _run_self_reply() 锚定有效波形起点和码元切换时刻 */
    if (phase == LISTEN_PHASE_REPLY_1010)
    {
        s_ctx.self_reply_started         = false;
        s_ctx.self_reply_wave_start_tick = 0U;
        s_ctx.self_reply_cur_is_f0       = true;
        s_ctx.self_reply_next_bit_tick   = 0U;
    }
}

/**
 * @brief 获取当前子阶段已持续时长（ms）
 * @param now_tick 当前时刻（ms）
 * @return 经过的时间（ms）
 */
static uint32_t _phase_elapsed(uint32_t now_tick)
{
    return (uint32_t)(now_tick - s_ctx.phase_enter_tick);
}

/**
 * @brief 判断是否到达总线检测周期（到达时自动更新检测时刻）
 * @param now_tick 当前时刻（ms）
 * @return true = 本次需要检测总线，false = 检测周期未到
 * 
 * @details
 *   QUIET_OBSERVE 阶段每能量窗（LISTEN_BUS_CHECK_INTERVAL_MS）检测一次总线，判断是否有他人在应答。
 *   为什么自动更新时刻：简化调用方逻辑，避免重复检测。
 */
static bool _bus_check_due(uint32_t now_tick)
{
    if ((uint32_t)(now_tick - s_ctx.bus_check_last_tick) < LISTEN_BUS_CHECK_INTERVAL_MS)
    {
        return false;
    }
    
    /* 为什么：自动更新检测时刻 */
    s_ctx.bus_check_last_tick = now_tick;
    return true;
}

/**
 * @brief 判断是否到达下一个码元切换时刻
 * @param now_tick 当前时刻（ms）
 * @return true = 到达切换时刻，false = 还未到达
 */
static bool _bit_toggle_due(uint32_t now_tick)
{
    return ((int32_t)(now_tick - s_ctx.self_reply_next_bit_tick) >= 0);
}

/**
 * @brief 切换当前码元（f0 ⇄ f1），并更新下一码元切换时刻
 * @param now_tick 当前时刻（ms）
 * @return true = 切换后为 f0，false = 切换后为 f1
 * 
 * @details
 *   SELF_REPLY 阶段需要在 f0 和 f1 之间交替，形成 1010 波形。
 *   返回值表示切换后的频点，调用方用于控制 DAC 输出。
 */
static bool _toggle_bit(uint32_t now_tick)
{
    s_ctx.self_reply_cur_is_f0     = !s_ctx.self_reply_cur_is_f0;
    s_ctx.self_reply_next_bit_tick = now_tick + APP_BFSK_BIT_PERIOD_MS;
    return s_ctx.self_reply_cur_is_f0;
}

/**
 * @brief 尝试消耗一次 1010 重发机会
 * @return true = 还有重试机会（计数已 +1），false = 重试次数已用尽
 * 
 * @details
 *   握手总控超时后最多重发 LISTEN_RESEND_1010_MAX_RETRY 次 1010。
 *   为什么返回 bool：简化调用方的条件判断。
 */
static bool _try_retry(void)
{
    if (s_ctx.resend_1010_count >= LISTEN_RESEND_1010_MAX_RETRY)
    {
        return false;
    }
    
    s_ctx.resend_1010_count++;
    return true;
}

/* ============================================================================ */
/* 握手子阶段驱动（QUIET_OBSERVE / SELF_REPLY / WAIT_ASK_FREQ_PAIR / SEND_FREQ_PAIR）                 */
/* ============================================================================ */

/**
 * @brief LISTEN_PHASE_QUIET_OBSERVE：等待自己的时间槽，期间监测总线避让
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *   1. 每 LISTEN_BUS_CHECK_INTERVAL_MS 检测一次总线，强能量（高于强信号门槛，
 *      噪声不计）连续 LISTEN_REPLY_CONFIRM_MS 说明他人在回 1010 应答
 *      → _reset_to_sweep() 退让，本轮握手作废（不再向状态机上报事件）
 *   2. 未到时间槽 → 直接返回，继续留在本子阶段
 *   3. 时间槽到期 → 关闭 ADC、按 hs_f0_dhz/hs_f1_dhz 配置 DAC、切到 SELF_REPLY
 *
 * @note 握手频对取自 s_ctx.hs_f0_dhz/hs_f1_dhz（SWEEP 决选成功时写入），
 *       不再依赖调用方从 app_msg_freq 取参后传入
 */
static void _run_quiet_observe(uint32_t now_tick)
{
    /* 步骤 1：周期性检测总线信号。
     * 判据为"强能量 + 持续"：与强信号门槛比较（噪声不计），且要求连续
     * LISTEN_REPLY_CONFIRM_MS 检出，才认定他人在回 1010 应答 */
    if (_bus_check_due(now_tick))
    {
        uint32_t rms_sq = bsw_adc_ringbuf_calc_rms_sq();
        if (rms_sq > BSW_ADC_RINGBUF_STRONG_SIGNAL_THRESHOLD)
        {
            s_ctx.bus_busy_streak++;
            if ((uint32_t)s_ctx.bus_busy_streak * LISTEN_BUS_CHECK_INTERVAL_MS
                >= LISTEN_REPLY_CONFIRM_MS)
            {
                /* 强能量连续 200ms（LISTEN_REPLY_CONFIRM_MS）：他人在应答，本轮扫频不是发给我们的。
                 * 退让，作废上行频对并回到 SWEEP 重新监听 */
                _reset_to_sweep("other node replying");
                return;
            }
        }
        else
        {
            /* 能量回落：连续性中断，重新累计 */
            s_ctx.bus_busy_streak = 0u;
        }
    }

    /* 步骤 2：计算自己的时间槽偏移；未分配槽位时按最大观察时长兜底 */
    uint32_t my_slot_offset = bsw_node_id_get_reply_delay_ms();
    if (my_slot_offset == BSW_NODE_ID_SLOT_INVALID)
    {
        my_slot_offset = LISTEN_QUIET_OBSERVE_MAX_MS;
    }

    /* 步骤 3：检查是否到达时间槽 */
    uint32_t since_phase_enter = _phase_elapsed(now_tick);
    if (since_phase_enter < my_slot_offset
        && since_phase_enter < LISTEN_QUIET_OBSERVE_MAX_MS)
    {
        return;
    }

    /* 步骤 4：槽点到期先做发前监听：锚点抖动可能使他节点已提前开答，
     * 单窗 RMS²（最近 100ms 已采样）即时判强能量，补周期确认 200ms 延迟之不足。
     * 强能量在 bus → 退让不发射；否则配置发射机进入回发。 */
    if (bsw_adc_ringbuf_calc_rms_sq() > BSW_ADC_RINGBUF_STRONG_SIGNAL_THRESHOLD)
    {
        _reset_to_sweep("bus busy at slot start");
        return;
    }
    _enter_reply_1010(now_tick);
}

/**
 * @brief 进入 REPLY_1010 回发阶段（首次槽点到期与超时直接重发共用入口）
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *   发 1010 前统一配置发射机：
 *   1. 关 ADC 能量采样 + 停解调：发射期间不能采到自己的波形
 *   2. 保持 DDS 休眠后功放上电，避免预热期间应用旧活动槽而提前输出载波
 *      （PA 失败仅日志诊断，握手总控超时/重发/giveup 兜底）
 *   3. 按握手频对 hs_f0_dhz/hs_f1_dhz 配置 REG_0/REG_1，预热期间不选择输出
 *   4. 切到 LISTEN_PHASE_REPLY_1010（_set_phase 内重新初始化预热状态）
 *
 * @note 超时重发不再经过 QUIET_OBSERVE，直接调用本入口立即重发，
 *       1010 及冷却结束由 _run_self_reply 重新锚定 30060ms 总控截止。
 */
static void _enter_reply_1010(uint32_t now_tick)
{
    /* 发射前最后一道硬门禁：即使未来新增调用路径，非法地址也不能启动 PA/DAC。 */
    if (!bsw_node_id_is_valid())
    {
        _reset_to_sweep("invalid local address");
        return;
    }

    bsw_adc_ringbuf_disable();
    app_msg_receive_stop();

    /* 先休眠 DAC 再开 PA：sleep(false) 会立即应用活动槽，预热期间绝不能调用。 */
    (void)bsw_dac_wave_sleep(true);

    /* 功放上电：1010 经 DAC 输出后必须经功放放大上总线，否则上级检不到应答。
     * 失败仅日志诊断、不改流程：握手总控超时/重发/giveup 即诚实出口。
     * PA 上电后先预热 MCAL_SYS_CFG_PA_WARMUP_MS，预热期间只装载频率、不选择输出。 */
    if (bsw_power_ctrl_on(POWER_CH_PA) != POWER_CTRL_OK)
    {
        bsw_log("[LISTEN] PA on fail, 1010 may not reach peer\r\n");
    }

    (void)bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_0, s_ctx.hs_f0_dhz);
    (void)bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_1, s_ctx.hs_f1_dhz);

    _set_phase(LISTEN_PHASE_REPLY_1010, now_tick);
}

/**
 * @brief 以握手频对重启接收解调器（复位协议层 + 解调器）
 * @param now_tick 当前时刻（ms）
 *
 * @note SELF_REPLY 结束、以及解调出错/缓冲满未成帧后的重启都走这里，
 *       统一走 app_msg_receive_start()（内部复位协议层 + 停解调 + 启动解调）。
 */
static void _restart_rx_demod(uint32_t now_tick)
{
    /* 扫频监听只有握手频对一侧，另一侧传 0 禁用（解调器自动关该流水线） */
    app_msg_receive_start(s_ctx.hs_f0_dhz,
                          s_ctx.hs_f1_dhz,
                          0u,
                          0u,
                          APP_BFSK_BIT_PERIOD_MS,
                          app_node_fsm_get_ctx()->hard_id,
                          now_tick);
}

/**
 * @brief LISTEN_PHASE_SELF_REPLY：在 (hs_f0, hs_f1) 上交替发送 1010 波形
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *   PA 预热完成后从 f0 起发；有效回发 LISTEN_REPLY_1010_MS 后保持最后载波
 *   MCAL_SYS_CFG_PA_COOLDOWN_MS，再停止发射并用同一对频点启动解调器，
 *   等待上级 ASK_FREQ_PAIR 确认，子阶段切到 LISTEN_PHASE_WAIT_ASK_FREQ_PAIR。
 *   本子阶段不产生主状态转移，因此无返回值。
 *
 * @note hard_id 不再由调用方传参，直接读 app_node_fsm 上下文（只读访问）
 */
static void _run_self_reply(uint32_t now_tick)
{
    /* 每次首发/重发都先完成 PA 预热，再选择 f0 并锚定有效 1010 起点 */
    if (!s_ctx.self_reply_started)
    {
        if (_phase_elapsed(now_tick) < MCAL_SYS_CFG_PA_WARMUP_MS)
        {
            return;
        }

        (void)bsw_dac_wave_select(BSW_DAC_WAVE_REG_0);
        (void)bsw_dac_wave_sleep(false);
        s_ctx.self_reply_started = true;
        s_ctx.self_reply_wave_start_tick = now_tick;
        s_ctx.self_reply_next_bit_tick = now_tick + APP_BFSK_BIT_PERIOD_MS;
        return;
    }

    uint32_t wave_elapsed = (uint32_t)(now_tick - s_ctx.self_reply_wave_start_tick);

    /* 有效 1010 结束后继续保持最后载波一个冷却期，再切接收 */
    if (wave_elapsed >= (LISTEN_REPLY_1010_MS + MCAL_SYS_CFG_PA_COOLDOWN_MS))
    {
        /* 每次 1010 及冷却结束都重新锚定握手总控截止：首次与重发各给独立预算，
         * 否则重发后 deadline 已过期，重发形同虚设。本代码块随即切 WAIT_ASK，
         * 每轮只执行一次，无条件赋值安全。 */
        (void)bsw_dac_wave_sleep(true);
        (void)bsw_power_ctrl_off(POWER_CH_PA);  /* 1010 及冷却结束→WAIT_ASK 转接收 */

        _restart_rx_demod(now_tick);
        s_ctx.handshake_total_deadline = now_tick + LISTEN_HANDSHAKE_TOTAL_TIMEOUT_MS;

        _set_phase(LISTEN_PHASE_WAIT_ASK_FREQ_PAIR, now_tick);
        return;
    }

    /* 冷却期保持最后载波，不再切换频率 */
    if (wave_elapsed >= LISTEN_REPLY_1010_MS)
    {
        return;
    }
    
    /* 检查是否到达下一个码元切换时刻 */
    if (!_bit_toggle_due(now_tick))
    {
        return;
    }
    
    /* 切换频率（f0 ⇄ f1） */
    bool is_f0 = _toggle_bit(now_tick);
    (void)bsw_dac_wave_select(is_f0 ? BSW_DAC_WAVE_REG_0 : BSW_DAC_WAVE_REG_1);
    
    return;
}

/**
 * @brief LISTEN_PHASE_WAIT_ASK_FREQ_PAIR：收上级 ASK_FREQ_PAIR → 回传 FREQ_PAIR → 转 SEND_FREQ_PAIR
 * @param now_tick 当前时刻（ms）
 * @return 恒为 SCAN_LISTEN_EVENT_NONE
 *
 * @details
 *   ① 1010 及冷却结束后进入本阶段，等扫频方发回 ASK_FREQ_PAIR：
 *   1. 收 ASK_FREQ_PAIR → frame_handler 学上游地址并覆盖暂存 FREQ_PAIR 回复，
 *      本模块显式 try_start() 启动发送（内部先停解调），子阶段切 SEND_FREQ_PAIR
 *   2. 握手总控超时（1010 及冷却结束起 SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS，当前 30060ms）→
 *      直接重发 1010（跳过静默观察，_enter_reply_1010），每轮结束重新起算 30060ms；
 *      重发用尽（共 2 次尝试）→ _reset_to_sweep() 放弃
 */
static ScanListenEvent_t _run_wait_ask_freq_pair(uint32_t now_tick)
{
    msg_receive_event_t ev = app_msg_receive_run(now_tick);

    /* 协议层帧收齐 → 取帧统一分派 */
    if (ev == MSG_RECEIVE_EVENT_FRAME)
    {
        proto_frame_t frame;
        if (app_msg_receive_take_frame(&frame) == PROTO_ERR_OK)
        {
            /* 仅真正的 FREQ_PAIR 握手帧才推进建链：业务帧（QUERY/CONTROL 等）
             * dispatch 后也可能排队回复，不得仅凭 has_pending 假建链。
             * frame_handler 内部仍按 WAIT_ASK_FREQ_PAIR 子阶段过滤。*/
            bool is_freq_pair = (frame.type_info.type == PROTO_TYPE_ASK)
                             && (frame.type_info.msg_num == PROTO_ASK_FREQ_PAIR);
            frame_handler_ret_t ret = app_frame_handler_dispatch(&frame, now_tick, NULL);

            /* H1 修复：不再靠“调制器已离开 IDLE”推断回复已启动（异步泵时代
             * 的竞态：泵尚未运行则恒判未发 → 空等总控超时）。改为显式
             * try_start() 同步启动发送（内部先停解调），记录发完兜底时刻，
             * 切 SEND_FREQ_PAIR 等调制器回 IDLE。*/
            if (is_freq_pair && (ret == FRAME_HANDLER_OK) && app_msg_send_has_pending())
            {
                (void)app_msg_send_try_start();
                app_msg_receive_stop();
                s_ctx.send_freq_pair_tx_done_deadline = now_tick
                                                      + LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS;
                _set_phase(LISTEN_PHASE_SEND_ASK_FREQ_PAIR, now_tick);
            }
        }
        return SCAN_LISTEN_EVENT_NONE;
    }

    /* 协议层解析出错（CRC 等）→ 丢弃半帧并重启解调，继续等下一帧（截止不变） */
    if (ev == MSG_RECEIVE_EVENT_ERROR)
    {
        (void)app_msg_receive_last_error();
        _restart_rx_demod(now_tick);
        return SCAN_LISTEN_EVENT_NONE;
    }

    /* ② 握手总控超时（1010 及冷却结束起 SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS，跨解调重启累计）→ 重发 1010 或放弃 */
    if ((int32_t)(now_tick - s_ctx.handshake_total_deadline) >= 0)
    {
        if (_try_retry())
        {
            bsw_log("[LISTEN] ask timeout, resend 1010 (count=%u)\r\n",
                    (unsigned)s_ctx.resend_1010_count);
            /* 直接重发 1010：跳过静默观察/槽位等待，立即进 REPLY_1010
             * （内部停解调 + 关 ADC + 配置 DDS），1010 及冷却结束由 _run_self_reply
             * 重新锚定 30060ms 总控截止。与扫频方"重试不重扫"对称。 */
            _enter_reply_1010(now_tick);
            return SCAN_LISTEN_EVENT_NONE;
        }

        /* 重发次数用尽（共 2 次尝试）：停解调、放弃握手，作废上行频对并回到 SWEEP 重新监听。*/
        app_msg_receive_stop();
        _reset_to_sweep("1010 resend exhausted");
        return SCAN_LISTEN_EVENT_NONE;
    }

    return SCAN_LISTEN_EVENT_NONE;
}

/**
 * @brief LISTEN_PHASE_SEND_ASK_FREQ_PAIR：回传 FREQ_PAIR 后等调制器发完 → LINKED
 * @param now_tick 当前时刻（ms）
 * @return SCAN_LISTEN_EVENT_LINKED（真正发完）/ SCAN_LISTEN_EVENT_NONE（等待或诚实放弃）
 *
 * @details
 *   ③ 已回传 FREQ_PAIR，等调制器把回复帧发完（释放 DAC）后直接上报 LINKED。
 *   三次握手精简：不再等扫频方 ACK，建链完成由 LINKED 阶段首帧自然确认。
 *   tx_done_deadline 为兜底：try_start() 启动失败（PA/DAC 故障保留暂存）或
 *   调制器未被周期任务推进时，发完判据永远不满足。到期仍未发完 → 诚实放弃：
 *   stop 调制器 + flush 暂存 + _reset_to_sweep 退回 SWEEP 重新监听（返回 NONE，
 *   主状态留 SCAN_LISTEN），不再谎报 LINKED 造成与扫频方状态失步。
 */
static ScanListenEvent_t _run_send_freq_pair(uint32_t now_tick)
{
    /* 发完 = 调制器回 IDLE 且无暂存待发帧：try_start() 失败时回复帧仍暂存，
     * 单判 IDLE 会误判发完（与 app_link._run_mod 同范式） */
    bool tx_done = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE) && !app_msg_send_has_pending();
    bool expired = ((int32_t)(now_tick - s_ctx.send_freq_pair_tx_done_deadline) >= 0);

    /* 真正发完（调制器回 IDLE 且无暂存）→ 建链完成，上报 LINKED */
    if (tx_done)
    {
        return SCAN_LISTEN_EVENT_LINKED;
    }

    /* 兜底到期仍未发完：try_start() 启动失败（PA/DAC 故障，回复帧仍暂存）
     * 或调制器未被周期任务推进。诚实放弃本轮握手——关功放释放总线、丢弃
     * 过期暂存帧，作废上行频对退回 SWEEP 重新监听，不再谎报 LINKED。
     * enter 不停调制器/不清暂存，须显式收尾（与 app_link._run_mod 兜底同范式）。 */
    if (expired)
    {
        (void)bsw_bfsk_mod_stop();
        app_msg_send_flush();
        _reset_to_sweep("freq pair tx failed");
        return SCAN_LISTEN_EVENT_NONE;
    }

    return SCAN_LISTEN_EVENT_NONE;
}
