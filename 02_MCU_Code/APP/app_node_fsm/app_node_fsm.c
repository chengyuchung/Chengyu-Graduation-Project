/**
 * @file    app_node_fsm.c
 * @brief   井下节点状态机实现
 * @details
 *  - 状态机状态转换：BOOT → SCAN_LISTEN ⇄ SCAN → LINKED
 *  - 支持三种节点角色：井上、井下、中继
 *  - 双频 BFSK 通信协议实现
 */

// ============================================================================
// 头文件包含
// ============================================================================

#include "app_node_fsm.h"
#include <string.h>
#include "main.h"
#include "bsw_adc_ringbuf.h"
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
static void _state_run_linked(uint32_t now_tick);
static void _state_run_sleep(uint32_t now_tick);
static void _state_run_fault(uint32_t now_tick);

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
        app_msg_freq_set_tx_dir(APP_FREQ_DIR_DOWNLINK);
        _state_transition(NODE_LINKED, now_tick);
    }
    else
    {
        // 井下/中继节点：活动链路恒指向上级，再按频点有效性决定初始状态
        app_msg_freq_set_tx_dir(APP_FREQ_DIR_UPLINK);
        _state_transition(uplink_valid ? NODE_LINKED : NODE_SCAN_LISTEN, now_tick);
    }
}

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
        [NODE_SCAN_LISTEN]      = app_scan_listen_enter,
        [NODE_SCAN]             = app_scan_enter,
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

/* 原 PRE_LINKED 的子阶段处理函数与 s_phase_handlers 函数表已随主状态折叠下沉到
 * app_scan_listen.c：
 *   - 由 app_scan_listen_run() 内部按 listen_phase_t 子阶段分派
 *   - 握手频对、码元节拍、1010 重发计数均为该模块私有上下文
 *   - 两个 giveup 出口（避让他人应答 / 1010 重发用尽）内化为 _reset_to_sweep()
 * 因此状态机不再持有握手子状态机，只消费 SCAN_LISTEN_EVENT_LINKED 一个事件。 */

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
 *  被动监听上级扫频，全部业务均由 app_scan_listen 内部按 listen_phase_t 推进：
 *  幅度表累积 → 扫频会话超时 → 频对决选 + 写入上行频对（SWEEP）
 *  → 静默观察避让（QUIET_OBSERVE）→ 回发 1010（SELF_REPLY）
 *  → 等 ASK_FREQ_PAIR（WAIT_ASK_FREQ_PAIR）→ 回传 FREQ_PAIR（SEND_FREQ_PAIR）。
 *  状态机只消费一个需要主状态转移的事件：
 *  - LINKED：握手完成，转入正常通信
 *  握手放弃（避让他人应答 / 重发用尽）已在模块内 _reset_to_sweep() 内化，
 *  主状态仍留在 SCAN_LISTEN，无需状态机介入。
 */
static void _state_run_scan_listen(uint32_t now_tick)
{
    ScanListenEvent_t event = app_scan_listen_run(now_tick);

    if (event == SCAN_LISTEN_EVENT_LINKED)
    {
        _state_transition(NODE_LINKED, now_tick);
    }
}

/**
 * @brief SCAN 状态运行函数
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  主动扫频：委托给 app_scan 模块。逐点发送 → 等待 1010 回应 → 发 ASK_FREQ_PAIR
 *  → 收 FREQ_PAIR 即完成（三次握手无 ACK），这些子阶段均在 app_scan 内部推进，
 *  状态机只处理需要主状态转移的事件：
 *  - LINKED：与下级链路确认完成
 *  - GIVEUP：无回应或重发用尽（下行频对已由 app_scan 作废）
 */
static void _state_run_scan(uint32_t now_tick)
{
    ScanEvent_t event = app_scan_run(now_tick);
    
    if (event == SCAN_EVENT_LINKED)
    {
        _state_transition(NODE_LINKED, now_tick);
    }
    else if (event == SCAN_EVENT_GIVEUP)
    {
        _state_transition(NODE_LINKED, now_tick);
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
 *  正常通信状态。接收流水线（demod → proto → frame_handler）与上行断链检测
 *  均已下沉到 app_link 模块，此处只消费其上报的事件做主状态转移。
 *
 *  【中心化扫频控制】转 NODE_SCAN 禁止自发，唯一入口是上级下发
 *  PROTO_CONTROL_SCAN 帧 → app_node_fsm_on_scan_order()。
 *  转 NODE_SCAN_LISTEN 允许自发，由 app_link 上报 LINK_EVENT_NEED_LISTEN 触发。
 */
static void _state_run_linked(uint32_t now_tick)
{
    LinkEvent_t event = app_link_run(now_tick);

    if (event == LINK_EVENT_NEED_LISTEN)
    {
        /* 与上级通信断链（静默超时 / 上行转发失败 / 频点无效）：
         * 作废上行频对后退回监听，等上级重新扫频。 */
        app_msg_freq_clear_uplink();
        _state_transition(NODE_SCAN_LISTEN, now_tick);
    }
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

    /* BOOT 是 memset 隐式进入的初始态（state = NODE_BOOT = 0）。
     * 为什么显式调用：_state_transition 有同态守卫（state == next 直接返回），
     * 无法再"迁移"进 BOOT，只能在此显式执行其进入逻辑，
     * 否则 _state_entry_boot 成为永远不被调用的死代码。
     * 注意必须在 bsw_led_init() 之后（entry 内要操作 LED）。 */
    _state_entry_boot(now_tick);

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
           && (s_ctx.flags.flag_tx_dn_ok == false)
           && (s_ctx.flags.flag_rx_dn_ok  == false)
           && (s_ctx.flags.flag_tx_up_ok == false);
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
 * @param f_dhz 检测到的频率（0.1Hz 单位）
 * @param amplitude 信号幅度
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  两个主状态处理扫频检测：
 *  1. SCAN_LISTEN：下级节点监听上级的 COUNT 频点扫频
 *     （子阶段门禁由 app_scan_listen 内部判定：仅 LISTEN_PHASE_SELECT_FREQ 才累积幅度表，
 *      握手期间喂幅度会污染决选结果并导致重复决选）
 *  2. SCAN       ：上级节点监听下级的 1010 交替波形
 *     （具体子阶段门禁由 app_scan 内部判定）
 */
void app_node_fsm_on_sweep_detected(uint16_t f_dhz, uint16_t amplitude, uint32_t now_tick)
{
    // SCAN_LISTEN 状态：下级节点监听上级的 COUNT 频点扫频
    if (s_ctx.state == NODE_SCAN_LISTEN)
    {
        app_scan_listen_on_freq_detected(f_dhz, amplitude, now_tick);
        return;
    }

    // SCAN 状态：上级节点监听下级的 1010 交替波形
    // 子阶段门禁（仅 SCAN_PHASE_WAIT_1010 才检测）与下行频对写入、
    // 方向设置、Flash 落盘均在 app_scan 内部完成，状态机不参与业务
    if (s_ctx.state == NODE_SCAN)
    {
        app_scan_on_freq_detected(f_dhz, amplitude, now_tick);
        return;
    }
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
    s_ctx.flags.flag_tx_dn_ok = FLAG_SET;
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
    s_ctx.flags.flag_tx_up_ok = FLAG_SET;
}

/**
 * @brief 一次性清除全部 4 个事务标志
 * @details 上行转发标志置位且四标志全 1（一次完整事务闭环）后立即调用，
 *          避免逐位清零造成中间态。
 */
void app_node_fsm_flag_clear_all(void)
{
    s_ctx.flags.flag_rx_up_ok  = FLAG_CLEARED;
    s_ctx.flags.flag_tx_dn_ok = FLAG_CLEARED;
    s_ctx.flags.flag_rx_dn_ok  = FLAG_CLEARED;
    s_ctx.flags.flag_tx_up_ok = FLAG_CLEARED;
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
            app_msg_freq_set_tx_dir(APP_FREQ_DIR_DOWNLINK);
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
            app_msg_freq_set_tx_dir(APP_FREQ_DIR_UPLINK);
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
 *  职责：只负责方向刷新与落盘，频点写入已由 app_frame_handler 完成
 *
 *  三次握手精简后，本函数不再承担 ACK 触发的 LINKED 转移：
 *  - SCAN_LISTEN 的 LINKED 由 app_scan_listen 在回传 FREQ_PAIR 发完后上报
 *    SCAN_LISTEN_EVENT_LINKED 触发，此处仅落盘上行频对与方向
 *  - SCAN 的 LINKED 由 app_scan 在收到 FREQ_PAIR 后上报 SCAN_EVENT_LINKED 触发
 *
 *  状态转换规则：
 *  - SCAN_LISTEN + 收到上级频点 → 落盘上行频对与方向，保持 SCAN_LISTEN
 *    （LINKED 由 SEND_FREQ_PAIR 发完后上报事件触发）
 *  - SCAN + 收到下级频点 → 只刷新方向（落盘在 app_frame_handler 内完成）
 *  - LINKED + 收到任意频点 → 保持 LINKED（刷新方向 + 落盘）
 *  - 其他状态 → 不转换
 *
 *  架构说明：
 *  - 频点存储由 app_msg_freq 权威源完成
 *  - 状态机只关注"何时转换状态"
 *  - 保持单一职责原则
 */
void app_node_fsm_on_freq_pair_received(uint8_t peer_addr, uint32_t now_tick)
{
    uint8_t local_addr = bsw_node_id_get();
    bool is_uplink = (peer_addr < local_addr);  /* peer < local = 上级 */

    /* 频点已由 app_frame_handler 写入 app_msg_freq 权威源，本函数只管方向、落盘 */
    switch (s_ctx.state)
    {
        case NODE_SCAN_LISTEN:
            /* 被动监听状态收到上级频点：刷新方向并落盘，不在此转 LINKED。
             * 三次握手精简后，监听方回传 FREQ_PAIR 即视为握手完成，此处落盘
             * 上行频对与方向；LINKED 由 SEND_FREQ_PAIR 发完后上报事件触发。*/
            if (is_uplink)
            {
                app_msg_freq_set_tx_dir(APP_FREQ_DIR_UPLINK);
                (void)app_msg_freq_persist();
            }
            /* else: 收到下级频点，不转换状态 */
            break;

        case NODE_SCAN:
            /* 扫频方收到下级回复的频点 → 只更新方向，不在此落盘
             * 注：persist() 已在 app_frame_handler 处理 FREQ_PAIR 时立即调用 */
            if (!is_uplink)
            {
                app_msg_freq_set_tx_dir(APP_FREQ_DIR_DOWNLINK);
            }
            break;

        case NODE_LINKED:
            /* 已链接状态收到频点 → 只切换活动方向，不转换状态 */
            app_msg_freq_set_tx_dir(is_uplink ? APP_FREQ_DIR_UPLINK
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
 *  - BSW_NODE_ADDR_UNDERGROUND (0x31 = 49) → 井下节点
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
 * @brief 判断节点是否为中继
 * @return true = 中继节点（启用完整收/发方向翻转状态机），false = 端点节点
 */
bool app_node_fsm_is_relay(void)
{
    return (app_node_fsm_get_role() == NODE_ROLE_RELAY);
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
 *  井下节点（BSW_NODE_ADDR_UNDERGROUND = 0x31 = 49）无下级，其余都有下级
 */
bool app_node_fsm_has_downlink(void)
{
    return (s_ctx.hard_id != BSW_NODE_ADDR_UNDERGROUND);
}
