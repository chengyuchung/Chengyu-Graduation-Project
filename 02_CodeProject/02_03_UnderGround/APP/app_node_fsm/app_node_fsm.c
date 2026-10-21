/**
 * @file    app_node_fsm.c
 * @brief   井下节点状态机实现
 * @details
 *  - 状态机状态转换：BOOT → SCAN_LISTEN ↔ SCAN → PRE_LINKED → LINKED
 *  - 支持三种节点角色：井上、井下、中继
 *  - 双频 BFSK 通信协议实现
 */

// ============================================================================
// 状态机配置宏定义
// ============================================================================

// 扫频幅值有效阈值
#define APP_NODE_FSM_SWEEP_AMP_VALID_THRESHOLD        (0U)

// 扫频未启动标记
#define APP_NODE_FSM_SWEEP_NOT_STARTED                (0U)

// 槽点永不到达（无效值）
#define APP_NODE_FSM_SLOT_NEVER_ARRIVE                (0xFFFFFFFFU)

// ============================================================================
// 头文件包含
// ============================================================================

#include "app_node_fsm.h"
#include <string.h>
#include "main.h"
#include "bsw_adc_ringbuf.h"
#include "bsw_ad9833.h"
#include "app_frame_handler.h"
#include "app_msg_send.h"
#include "app_scan.h"
#include "app_scan_listen.h"
#include "app_msg_freq.h"
#include "bsw_node_id.h"
#include "mcal_timer.h"
#include "bsw_bfsk_demod.h"
#include "bsw_proto.h"
#include "bsw_led.h"
#include "bsw_version.h"
#include "app_frame_handler.h"
#include "app_link.h"

// ============================================================================
// 全局上下文
// ============================================================================

/**
 * @brief 状态机全局上下文
 * @rationale: 状态机需要在多个状态间持久化数据，必须是静态全局变量
 * @thread-safe: 主任务独占访问，ISR 只读状态字段
 */
static app_node_ctx_t s_ctx;

// ============================================================================
// 前向声明 - 状态转移函数
// ============================================================================

/**
 * @brief 状态转移处理
 * @param next_state 目标状态
 * @param now_tick 当前时刻（ms）
 * @details 自动调用对应状态的进入函数
 */
static void _state_transition(node_state_t next_state, uint32_t now_tick);

// ============================================================================
// 前向声明 - 状态进入函数
// ============================================================================

static void _state_entry_boot(uint32_t now_tick);
static void _state_entry_sleep(uint32_t now_tick);
static void _state_entry_fault(uint32_t now_tick);

// ============================================================================
// 前向声明 - 状态运行函数
// ============================================================================

static void _state_run_boot(uint32_t now_tick);
static void _state_run_scan_listen(uint32_t now_tick);
static void _state_run_scan(uint32_t now_tick);
static void _state_run_scan_wait_reply(uint32_t now_tick);
static void _state_run_pre_linked(uint32_t now_tick);
static void _state_run_linked(uint32_t now_tick);
static void _state_run_sleep(uint32_t now_tick);
static void _state_run_fault(uint32_t now_tick);

// ============================================================================
// 前向声明 - 预链接子状态机处理函数
// ============================================================================

static void _phase_quiet_observe(uint32_t now_tick);
static void _phase_self_reply(uint32_t now_tick);
static void _phase_wait_ack(uint32_t now_tick);

/**
 * @brief 根据频点有效性和节点角色选择初始状态
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  决策逻辑：
 *  - 井上节点（无上级）→ LINKED（串口直连上位机，永远可控）
 *  - 井下/中继节点：
 *    * 上行频点有效 → LINKED（恢复链路）
 *    * 上行频点无效 → SCAN_LISTEN（失联，被动监听上级扫频）
 */
static void _select_initial_state(uint32_t now_tick)
{
    s_ctx.state_enter_tick = now_tick;

    // 上行频点有效性：以 app_msg_freq 为全工程唯一权威源
    bool uplink_valid = app_msg_freq_is_locked(app_msg_freq_uplink());

    if (!app_node_fsm_has_uplink())
    {
        // 井上节点：无上级，串口直连上位机，活动链路指向下级
        app_msg_freq_set_dir(APP_FREQ_DIR_DOWNLINK);
        _state_transition(NODE_LINKED, now_tick);
    }
    else
    {
        // 井下/中继节点：活动链路恒指向上级，再按频点有效性决定初始状态
        app_msg_freq_set_dir(APP_FREQ_DIR_UPLINK);
        _state_transition(uplink_valid ? NODE_LINKED : NODE_SCAN_LISTEN, now_tick);
    }
}

/**
 * @brief 频对决选算法已迁移到 app_scan_listen 模块
 * @details 使用 app_scan_listen_select_freq_pair() 替代
 */

/**
 * @brief 状态转移处理
 * @param next_state 目标状态
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  使用函数表模式实现状态转移：
 *  1. 检查是否需要转移（避免重复进入）
 *  2. 更新状态和进入时刻
 *  3. 查表调用对应的状态进入函数
 */
static void _state_transition(node_state_t next_state, uint32_t now_tick)
{
    // 避免重复进入同一状态
    if (s_ctx.state == next_state)
    {
        return;
    }

    // 更新状态
    s_ctx.state = next_state;
    s_ctx.state_enter_tick = now_tick;

    // 状态进入函数表
    typedef void (*state_entry_t)(uint32_t);
    static const state_entry_t s_entry_table[] = {
        [NODE_BOOT]             = _state_entry_boot,
        [NODE_SCAN_LISTEN]      = (state_entry_t)app_scan_listen_start,
        [NODE_SCAN]             = (state_entry_t)app_scan_start,
        [NODE_SCAN_WAIT_REPLY]  = (state_entry_t)app_scan_enter_wait_reply,
        [NODE_PRE_LINKED]       = app_scan_listen_enter_pre_linked,
        [NODE_LINKED]           = app_link_enter,
        [NODE_SLEEP]            = _state_entry_sleep,
        [NODE_FAULT]            = _state_entry_fault,
    };

    // 调用对应的进入函数
    if (next_state < sizeof(s_entry_table) / sizeof(s_entry_table[0]))
    {
        state_entry_t entry_fn = s_entry_table[next_state];
        if (entry_fn != NULL)
        {
            entry_fn(now_tick);
        }
    }
}

// ============================================================================
// 状态进入函数实现
// ============================================================================

/**
 * @brief BOOT 状态进入函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  启动状态：关闭所有外设，等待初始化完成
 *  - 禁用 ADC 环形缓冲
 *  - 停止定时器输入捕获
 *  - 关闭所有 LED 指示灯
 */
static void _state_entry_boot(uint32_t now_tick)
{
    (void)now_tick;
    bsw_adc_ringbuf_disable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    bsw_led_set_state(LED_STATE_ALL_OFF);
}

/**
 * @brief SLEEP 状态进入函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  休眠状态：总线长时间无活动
 *  - 禁用所有外设
 *  - 关闭 LED
 */
static void _state_entry_sleep(uint32_t now_tick)
{
    (void)now_tick;
    bsw_adc_ringbuf_disable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    bsw_led_set_state(LED_STATE_ALL_OFF);
}

/**
 * @brief FAULT 状态进入函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  故障状态：系统异常
 *  - 禁用所有外设
 *  - LED 显示故障状态
 */
static void _state_entry_fault(uint32_t now_tick)
{
    (void)now_tick;
    bsw_adc_ringbuf_disable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    bsw_led_set_state(LED_STATE_FAULT);
}

/* ============================================================================ */
/* 状态运行函数实现                                                               */
/* ============================================================================ */

/**
 * @brief 预链接子状态处理函数表
 * @details 使用函数表模式，避免 switch 语句
 */
typedef void (*phase_handler_t)(uint32_t now_tick);

static void _phase_quiet_observe(uint32_t now_tick);
static void _phase_self_reply(uint32_t now_tick);
static void _phase_wait_ack(uint32_t now_tick);

static const phase_handler_t s_phase_handlers[] = {
    [PRE_QUIET_OBSERVE] = _phase_quiet_observe,
    [PRE_SELF_REPLY]    = _phase_self_reply,
    [PRE_WAIT_ACK]      = _phase_wait_ack,
};

/**
 * @brief PHASE1：等待自己的时间槽，期间监测总线避让
 * @param now_tick 当前时刻（ms）
 * 
 * @details 纯事件驱动型，所有逻辑由 app_scan_listen_pre_run_quiet_observe() 完成
 */
static void _phase_quiet_observe(uint32_t now_tick)
{
    const app_freq_pair_t *p_up = app_msg_freq_uplink();
    PreLinkedEvent_t event = app_scan_listen_pre_run_quiet_observe(now_tick,
                                                                  p_up->f0_hz,
                                                                  p_up->f1_hz);

    /* 状态机只负责状态转移 */
    if (event == PRE_EVENT_DETECTED_OTHERS)
    {
        app_msg_freq_clear_uplink();
        _state_transition(NODE_SCAN_LISTEN, now_tick);
    }
}

/**
 * @brief PHASE2：在 (f0, f1) 上交替发送
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  发送、发送完成后的解调器启动、切到 WAIT_ACK 全部由监听模块完成。
 *  该阶段不产生状态机层面的跳转，因此忽略返回事件。
 */
static void _phase_self_reply(uint32_t now_tick)
{
    const app_freq_pair_t *p_up = app_msg_freq_uplink();
    (void)app_scan_listen_pre_run_self_reply(now_tick,
                                             p_up->f0_hz,
                                             p_up->f1_hz,
                                             s_ctx.hard_id);
}

/**
 * @brief PHASE3：等待井上节点的 ACK 确认
 * @param now_tick 当前时刻（ms）
 * 
 * @details 纯事件驱动型，所有解调和协议处理由 app_scan_listen_pre_run_wait_ack() 完成
 */
static void _phase_wait_ack(uint32_t now_tick)
{
    const app_freq_pair_t *p_up = app_msg_freq_uplink();
    PreLinkedEvent_t event = app_scan_listen_pre_run_wait_ack(now_tick,
                                                             p_up->f0_hz,
                                                             p_up->f1_hz);

    /* 状态机只负责状态转移；解调器停止、重发等动作已在监听模块内完成 */
    if (event == PRE_EVENT_ACK_RECEIVED)
    {
        _state_transition(NODE_LINKED, now_tick);
    }
    else if (event == PRE_EVENT_ACK_TIMEOUT_GIVEUP)
    {
        app_msg_freq_clear_uplink();
        _state_transition(NODE_SCAN_LISTEN, now_tick);
    }
}

/**
 * @brief BOOT 状态运行函数
 * @param now_tick 当前时刻（ms）
 * @details BOOT 状态无运行逻辑，等待外部切换
 */
static void _state_run_boot(uint32_t now_tick)
{
    (void)now_tick;
}

/**
 * @brief SCAN_LISTEN 状态运行函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  监听上级扫频信号，850ms 会话硬超时检查：
 *  - 频对未决选成功 → 回到 SCAN_LISTEN（重新监听下一轮扫频）
 *  - 频对决选成功 → 设置上行频点，转移到 PRE_LINKED
 */
static void _state_run_scan_listen(uint32_t now_tick)
{
    uint16_t best_f0 = 0, best_f1 = 0;
    ScanListenEvent_t event = app_scan_listen_run(now_tick, &best_f0, &best_f1);

    if (event == SCAN_LISTEN_EVENT_PAIR_SELECTED)
    {
        /* 频对决选成功：该频对来自上级扫频，即本节点的上行频对 */
        (void)app_msg_freq_set_uplink(best_f0, best_f1);
        app_msg_freq_set_dir(APP_FREQ_DIR_UPLINK);

        _state_transition(NODE_PRE_LINKED, now_tick);
    }
    /* PAIR_SELECTED_FAILED 或 NONE 都继续留在 SCAN_LISTEN */
}

/**
 * @brief SCAN 状态运行函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  主动扫频：委托给 app_scan 模块的 app_scan_run()
 */
static void _state_run_scan(uint32_t now_tick)
{
    ScanEvent_t event = app_scan_run(now_tick);
    
    if (event == SCAN_EVENT_SWEEP_DONE)
    {
        /* 会话结束，转入等待回应阶段 */
        _state_transition(NODE_SCAN_WAIT_REPLY, now_tick);
    }
}

/**
 * @brief SCAN_WAIT_REPLY 状态运行函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  等待下级回应：委托给 app_scan 模块的 app_scan_run_wait_reply()
 */
static void _state_run_scan_wait_reply(uint32_t now_tick)
{
    ScanWaitReplyEvent_t event = app_scan_run_wait_reply(now_tick);
    
    if (event == SCAN_WAIT_EVENT_NO_REPLY)
    {
        /* 下级无回应，作废下行频对并转回 SCAN_LISTEN */
        app_msg_freq_clear_downlink();
        _state_transition(NODE_SCAN_LISTEN, now_tick);
    }
    else if (event == SCAN_WAIT_EVENT_LINK_CONFIRMED)
    {
        /* 确认窗口无重复 1010，链路建立 */
        _state_transition(NODE_LINKED, now_tick);
    }
    else if (event == SCAN_WAIT_EVENT_RETRY_EXHAUSTED)
    {
        /* ACK 重发用尽，作废下行频对并回 SCAN_LISTEN */
        app_msg_freq_clear_downlink();
        _state_transition(NODE_SCAN_LISTEN, now_tick);
    }
}

/**
 * @brief PRE_LINKED 状态运行函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  调用子状态机处理函数（通过函数表）
 */
static void _state_run_pre_linked(uint32_t now_tick)
{
    pre_linked_phase_t phase = app_scan_listen_pre_get_phase();
    if (phase >= (sizeof(s_phase_handlers) / sizeof(s_phase_handlers[0])))
    {
        return;
    }
    
    phase_handler_t h = s_phase_handlers[phase];
    if (h != NULL)
    {
        h(now_tick);
    }
}

// ============================================================================
// LINKED 状态：运行逻辑（委托给 app_link）
// ============================================================================

/**
 * @brief LINKED 状态运行函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  正常通信状态。接收流水线（demod → proto → frame_handler）已下沉到 app_link 模块，
 *  状态机只周期驱动 app_link_run()，不做任何自发状态转移。
 *  节点进入扫频状态的唯一入口是上级下发的 PROTO_CONTROL_SCAN 帧。
 */
static void _state_run_linked(uint32_t now_tick)
{
    app_link_run(now_tick);
}

/**
 * @brief SLEEP 状态运行函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  休眠状态：检测是否有活动，有则回到监听状态
 */
static void _state_run_sleep(uint32_t now_tick)
{
    if (!app_node_fsm_is_clean())
    {
        _state_transition(NODE_SCAN_LISTEN, now_tick);
    }
}

/**
 * @brief FAULT 状态运行函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  故障状态：静默，等待外部复位
 */
static void _state_run_fault(uint32_t now_tick)
{
    (void)now_tick;
    // FAULT 状态静默，等待外部复位
}

// ============================================================================
// 公共 API 实现
// ============================================================================

/**
 * @brief 初始化节点状态机
 * @param hard_id 节点硬件地址
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  初始化流程：
 *  1. 清空上下文，写入硬件地址
 *  2. 初始化底层模块（node_id、LED、版本）
 *  3. 初始化频点唯一权威源 app_msg_freq（内部含 Flash 读回 + 表内精确校验）
 *  4. 根据频点有效性选择初始状态（LINKED 或 SCAN_LISTEN）
 * 
 * @note 这里不直接进入 LINKED：对端可能已掉电重启导致频点失效。
 *       app_link_enter() 会再校验一次频点有效性（双保险）。
 */
void app_node_fsm_init(uint8_t hard_id, uint32_t now_tick)
{
    memset(&s_ctx, 0, sizeof(s_ctx));

    s_ctx.hard_id = hard_id;

    bsw_node_id_init(hard_id);
    bsw_led_init();
    bsw_version_init();

    /* 频点权威源初始化：内部依次完成 bsw_freq_storage_init + load_all + 表内校验 */
    app_msg_freq_init();

    // 根据恢复出来的频点情况选择初始状态
    _select_initial_state(now_tick);  /* 传入系统时刻 */
}

/**
 * @brief 状态机运行函数（周期调用）
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  使用函数表模式，根据当前状态调用对应的运行函数
 */
void app_node_fsm_run(uint32_t now_tick)
{
    // 状态运行函数表
    typedef void (*state_run_t)(uint32_t);
    static const state_run_t s_run_table[] = {
        [NODE_BOOT]             = _state_run_boot,
        [NODE_SCAN_LISTEN]      = _state_run_scan_listen,
        [NODE_SCAN]             = _state_run_scan,
        [NODE_SCAN_WAIT_REPLY]  = _state_run_scan_wait_reply,
        [NODE_PRE_LINKED]       = _state_run_pre_linked,
        [NODE_LINKED]           = _state_run_linked,
        [NODE_SLEEP]            = _state_run_sleep,
        [NODE_FAULT]            = _state_run_fault,
    };

    if (s_ctx.state < sizeof(s_run_table) / sizeof(s_run_table[0]))
    {
        state_run_t run_fn = s_run_table[s_ctx.state];
        if (run_fn != NULL)
        {
            run_fn(now_tick);
        }
    }
}

/**
 * @brief 获取当前状态
 * @return 当前状态机状态
 */
node_state_t app_node_fsm_get_state(void)
{
    return s_ctx.state;
}

/**
 * @brief 检查所有标志位是否清空
 * @return true = 所有标志位为 0（无活动），false = 有活动
 * 
 * @details
 *  用于判断总线是否完全静默，无任何通信活动
 */
bool app_node_fsm_is_clean(void)
{
    return (s_ctx.flags.flag_rx_up_ok  == false)
           && (s_ctx.flags.flag_fwd_dn_ok == false)
           && (s_ctx.flags.flag_rx_dn_ok  == false)
           && (s_ctx.flags.flag_fwd_up_ok == false);
}

/**
 * @brief 获取状态机上下文（只读）
 * @return 指向上下文的常量指针
 * 
 * @details
 *  用于调试和诊断，外部只能读取不能修改
 */
const app_node_ctx_t *app_node_fsm_get_ctx(void)
{
    return &s_ctx;
}

// ============================================================================
// 事件注入实现
// ============================================================================

/**
 * @brief 扫频检测事件注入
 * @param f_hz 检测到的频率（Hz）
 * @param amplitude 信号幅度
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  两个状态处理扫频检测：
 *  1. SCAN_LISTEN：下级节点监听上级的 19 频点扫频
 *  2. SCAN_WAIT_REPLY：上级节点监听下级的 1010 交替波形
 */
void app_node_fsm_on_sweep_detected(uint16_t f_hz, uint16_t amplitude, uint32_t now_tick)
{
    // SCAN_LISTEN 状态：下级节点监听上级的 19 频点扫频
    if (s_ctx.state == NODE_SCAN_LISTEN)
    {
        app_scan_listen_on_freq_detected(f_hz, amplitude, now_tick);
        return;
    }
    
    // SCAN_WAIT_REPLY 状态：上级节点监听下级的 1010 交替波形
    if (s_ctx.state == NODE_SCAN_WAIT_REPLY)
    {
        app_freq_pair_t pair = {0, 0};
        if (app_scan_on_freq_detected(f_hz, amplitude, now_tick, &pair))
        {
            /* 1010 检测成功：确认的频对是与下级通信的下行频对 */
            (void)app_msg_freq_set_downlink(pair.f0_hz, pair.f1_hz);
            app_msg_freq_set_dir(APP_FREQ_DIR_DOWNLINK);

            /* 落盘走全工程唯一出口（上行频对保持原值） */
            (void)app_msg_freq_persist();
        }
        return;
    }
}

/**
 * @brief 扫频完成事件注入（已弃用）
 * @deprecated 所有决选逻辑已移到 app_scan_listen_run()，该回调不再使用
 * 
 * @details
 *  保留供向后兼容。app_node_fsm_on_sweep_detected() 现在处理决选。
 */
void app_node_fsm_on_sweep_complete(uint8_t valid_freq_count, uint32_t now_tick)
{
    (void)valid_freq_count;
    (void)now_tick;
    /* 空实现：所有逻辑已迁移 */
}

/**
 * @brief ACK 接收事件注入
 * @param f0 ACK 中的低频点
 * @param f1 ACK 中的高频点
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  被扫方收到上级 ACK，确认上级频点并进入 LINKED 状态
 */
void app_node_fsm_on_ack_received(uint16_t f0, uint16_t f1, uint32_t now_tick)
{
    if (s_ctx.state != NODE_SCAN)
    {
        return;
    }

    // 被扫方收到上级 ACK，确认上级频点 → 上行频对
    (void)app_msg_freq_set_uplink(f0, f1);
    app_msg_freq_set_dir(APP_FREQ_DIR_UPLINK);

    // 落盘走全工程唯一出口（下行频对保持原值）
    // 备份失败不影响进入 LINKED，只是下次掉电无法快速恢复
    (void)app_msg_freq_persist();

    _state_transition(NODE_LINKED, now_tick);  /* 使用传入的时间戳 */
}

// ============================================================================
// 事务标志位操作
// ============================================================================

/**
 * @brief 设置上行接收标志
 * @details 收到上级信号时调用，停止静默监控
 */
void app_node_fsm_flag_set_rx_up(void)
{
    s_ctx.flags.flag_rx_up_ok = FLAG_SET;
}

/**
 * @brief 设置下行转发标志
 * @details 成功转发给下级时调用，停止静默监控
 */
void app_node_fsm_flag_set_fwd_dn(void)
{
    s_ctx.flags.flag_fwd_dn_ok = FLAG_SET;
}

/**
 * @brief 设置下行接收标志
 * @details 收到下级信号时调用，停止静默监控
 */
void app_node_fsm_flag_set_rx_dn(void)
{
    s_ctx.flags.flag_rx_dn_ok = FLAG_SET;
}

/**
 * @brief 设置上行转发标志
 * @details 成功转发给上级时调用，停止静默监控
 */
void app_node_fsm_flag_set_fwd_up(void)
{
    s_ctx.flags.flag_fwd_up_ok = FLAG_SET;
}

/**
 * @brief 清除上行接收标志
 */
void app_node_fsm_flag_clear_rx_up(void)
{
    s_ctx.flags.flag_rx_up_ok = FLAG_CLEARED;
}

/**
 * @brief 清除下行转发标志
 */
void app_node_fsm_flag_clear_fwd_dn(void)
{
    s_ctx.flags.flag_fwd_dn_ok = FLAG_CLEARED;
}

/**
 * @brief 清除下行接收标志
 */
void app_node_fsm_flag_clear_rx_dn(void)
{
    s_ctx.flags.flag_rx_dn_ok = FLAG_CLEARED;
}

/**
 * @brief 清除上行转发标志
 */
void app_node_fsm_flag_clear_fwd_up(void)
{
    s_ctx.flags.flag_fwd_up_ok = FLAG_CLEARED;
}

/**
 * @brief 扫频命令事件注入
 * @param scan_direction 扫频方向（0=扫上行，1=扫下行）
 * 
 * @details
 *  【中心化扫频控制】
 *  - 井上通过 CMD_SCAN_ORDER 指令指定节点扫频
 *  - scan_direction: 0=扫上行（一般不用），1=扫下行
 *  
 *  扫频方向：
 *  - 1 = 扫下行：设置活动链路为下行，进入 SCAN 状态
 *  - 0 = 扫上行：设置活动链路为上行，进入 SCAN_LISTEN 状态
 */
void app_node_fsm_on_scan_order(uint8_t scan_direction, uint32_t now_tick)
{
    if (scan_direction == 1)
    {
        // 扫下行：设置活动链路为下行，进入 SCAN 状态
        if (app_node_fsm_has_downlink())
        {
            app_msg_freq_set_dir(APP_FREQ_DIR_DOWNLINK);
            _state_transition(NODE_SCAN, now_tick);
        }
        // 井下节点没有下级，忽略此命令
    }
    else
    {
        // 扫上行：一般不需要，因为上行断了应该自动进入 SCAN_LISTEN
        // 但为了协议完整性，也支持这个方向
        if (app_node_fsm_has_uplink())
        {
            app_msg_freq_set_dir(APP_FREQ_DIR_UPLINK);
            _state_transition(NODE_SCAN_LISTEN, now_tick);
        }
        // 井上节点没有上级，忽略此命令
    }
}

/**
 * @brief 静默超时事件注入
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  总线长时间无活动后触发：
 *  - 所有标志位清空 → 进入 SLEEP 状态
 *  - 有标志位置位 → 进入 SCAN_LISTEN 状态
 */
void app_node_fsm_on_quiet_timeout(uint32_t now_tick)
{
    if (app_node_fsm_is_clean())
    {
        _state_transition(NODE_SLEEP, now_tick);
    }
    else
    {
        _state_transition(NODE_SCAN_LISTEN, now_tick);
    }
}

/**
 * @brief 故障事件注入
 * @param fault_code 故障码
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  系统检测到故障时调用，进入 FAULT 状态
 */
void app_node_fsm_on_fault(uint32_t fault_code, uint32_t now_tick)
{
    (void)fault_code;
    _state_transition(NODE_FAULT, now_tick);  /* 使用传入的时间戳 */
}

/**
 * @brief 看门狗超时事件注入
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  看门狗超时，系统异常，进入 FAULT 状态
 */
void app_node_fsm_on_wdt_timeout(uint32_t now_tick)
{
    _state_transition(NODE_FAULT, now_tick);  /* 使用传入的时间戳 */
}

/**
 * @brief 收到 FREQ_PAIR 帧事件注入
 * @param peer_addr 对端节点地址
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  职责：只负责状态转换与落盘，频点写入已由 app_frame_handler 完成
 *  
 *  状态转换规则：
 *  - SCAN_LISTEN + 收到上级频点 → LINKED（被动建立上行链路）
 *  - LINKED + 收到任意频点 → 保持 LINKED（更新已由 app_link 完成）
 *  - 其他状态 → 不转换
 *  
 *  架构说明：
 *  - 频点存储由 app_link 模块负责
 *  - 状态机只关注"何时转换状态"
 *  - 保持单一职责原则
 */
void app_node_fsm_on_freq_pair_received(uint8_t peer_addr, uint32_t now_tick)
{
    uint8_t local_addr = bsw_node_id_get();
    bool is_uplink = (peer_addr < local_addr);  /* peer < local = 上级 */

    /* 频点已由 app_frame_handler 写入 app_msg_freq 权威源，本函数只管方向、落盘与状态 */
    switch (s_ctx.state)
    {
        case NODE_SCAN_LISTEN:
            /* 被动监听状态收到上级频点 → 进入 LINKED */
            if (is_uplink)
            {
                app_msg_freq_set_dir(APP_FREQ_DIR_UPLINK);
                (void)app_msg_freq_persist();
                _state_transition(NODE_LINKED, now_tick);
            }
            /* else: 收到下级频点，不转换状态 */
            break;

        case NODE_LINKED:
            /* 已链接状态收到频点 → 只切换活动方向，不转换状态 */
            app_msg_freq_set_dir(is_uplink ? APP_FREQ_DIR_UPLINK
                                           : APP_FREQ_DIR_DOWNLINK);
            (void)app_msg_freq_persist();
            break;

        default:
            /* 其他状态：不触发状态转换 */
            break;
    }
}

// ============================================================================
// 节点角色判断
// ============================================================================

/**
 * @brief 获取节点角色
 * @return 节点角色（井上/井下/中继）
 * 
 * @details
 *  根据硬件地址判断节点角色：
 *  - BSW_NODE_ADDR_GROUND (0) → 井上节点
 *  - BSW_NODE_ADDR_UNDERGROUND (0xF) → 井下节点
 *  - 其他 → 中继节点
 */
node_role_t app_node_fsm_get_role(void)
{
    if (s_ctx.hard_id == BSW_NODE_ADDR_GROUND)
    {
        return NODE_ROLE_SURFACE;  // 井上节点
    }
    else if (s_ctx.hard_id == BSW_NODE_ADDR_UNDERGROUND)
    {
        return NODE_ROLE_UNDERGROUND;  // 井下节点
    }
    else
    {
        return NODE_ROLE_RELAY;  // 中继节点
    }
}

/**
 * @brief 判断节点是否有上级
 * @return true = 有上级，false = 无上级
 * 
 * @details
 *  井上节点（BSW_NODE_ADDR_GROUND = 0）无上级，其余都有上级
 */
bool app_node_fsm_has_uplink(void)
{
    return (s_ctx.hard_id != BSW_NODE_ADDR_GROUND);
}

/**
 * @brief 判断节点是否有下级
 * @return true = 有下级，false = 无下级
 * 
 * @details
 *  井下节点（BSW_NODE_ADDR_UNDERGROUND = 0xF）无下级，其余都有下级
 */
bool app_node_fsm_has_downlink(void)
{
    return (s_ctx.hard_id != BSW_NODE_ADDR_UNDERGROUND);
}

/**
 * @brief 请求状态转换
 * @param new_state 目标状态
 * @param now_tick  当前时刻（ms）
 */
void app_node_fsm_request_state_transition(node_state_t new_state, uint32_t now_tick)
{
    _state_transition(new_state, now_tick);
}
