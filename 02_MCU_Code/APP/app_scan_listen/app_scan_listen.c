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
 * - LISTEN_PHASE_SEND_FREQ_PAIR：回传 FREQ_PAIR，等发完 → LINKED（三次握手无 WAIT_ACK）
 * 
 * 架构：
 * - 子阶段推进、上行频点写入（app_msg_freq）、失败回退（clear_uplink +
 *   退回 SWEEP）全部内部完成，对外只上报 SCAN_LISTEN_EVENT_LINKED
 * - app_scan_listen_get_phase() 只读，供 app_frame_handler 帧过滤
 * 
 * 并发安全：
 * - 模块维护的所有静态数据访问由 app_node_fsm 单一任务独占
 * - ISR 中的 ADC 中断经 app_scan_listen_on_freq_detected() 更新幅度表
 * - 不含锁/信号量；调用方负责外部同步
 */

#include "app_scan_listen.h"
#include "app_scan.h"       /* SWEEP_SESSION_TIMEOUT_MS（收发两侧共享的扫频会话时长） */
#include "app_node_fsm.h"   /* APP_BFSK_BIT_PERIOD_MS（协议级共享码元周期） */
#include "app_msg_freq.h"   /* APP_MSG_FREQ_* 常数 */
#include "bsw_adc_ringbuf.h" /* ADC 环形缓冲操作 */
#include "mcal_timer.h"      /* 定时器控制 */
#include "bsw_led.h"         /* LED 指示 */
#include "bsw_dac_wave.h"      /* DDS 发射频率配置 */
#include "bsw_node_id.h"     /* 应答时间槽 */
#include "app_msg_receive.h"  /* 解调接收 */
#include "bsw_bfsk_mod.h"    /* 调制器状态查询（等回复帧发完）*/
#include "app_msg_send.h"    /* 发送握手回复帧 */
#include "bsw_proto.h"       /* 协议层接口 */
#include "app_frame_handler.h" /* 握手帧统一分派（ASK_FREQ_PAIR） */
#include <string.h>

/* ============================================================================ */
/* 扫频监听宏定义 - 频点和幅度表相关                                              */
/* ============================================================================ */

/* 扫频会话超时 SWEEP_SESSION_TIMEOUT_MS 直接引用 app_scan.h 的共享定义
 * （(COUNT×DWELL_BITS+1)×比特周期），收发两侧同源，随扫频范围自动推导，不再私有副本。 */

/**
 * @brief 频对最小间隔（0.1Hz 单位）
 * @details 两个频点之间必须相距至少 2 步（20Hz）才能作为有效的频对。
 *          由 APP_MSG_FREQ_STEP×2 推导，随扫频范围自动缩放，
 *          且恒 ≤ 表跨度（END-START），不会导致决选恒失败。
 */
#define SWEEP_MIN_FREQ_GAP_DHZ          (APP_MSG_FREQ_STEP * 2U)

/* ============================================================================ */
/* 扫频监听宏定义 - 标志和算法参数                                               */
/* ============================================================================ */

/**
 * @brief 未启动标记
 * @details 用于初始化扫频开始时刻，表示扫频还未开始
 */
#define SWEEP_NOT_STARTED               (0U)

/**
 * @brief 强度门限百分比（%）
 * @details 决选算法选择幅值≥(max_amp * 70%) 的频点作为强频点
 */
#define SWEEP_AMP_STRENGTH_THRESHOLD_PERCENT (70U)

/**
 * @brief 最少有效频点数 = 频点表的一半（当前 9/2 = 4）
 * @details 必须至少检测到该数量的强频点才能进行决选，随扫频范围自动推导
 */
#define SWEEP_MIN_VALID_FREQ_CNT        (APP_MSG_FREQ_COUNT / 2U)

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
 *   - 访问者：app_node_fsm 主任务（独占）+ ADC 中断 ISR（写幅度表）
 *   - 同步机制：app_node_fsm 负责外部同步，ISR 经 app_scan_listen_on_freq_detected() 更新
 *   - 幅度表更新：ADC ISR 单向写，app_node_fsm 读取（无竞态）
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
    bool           self_reply_cur_is_f0;     /* 标志：当前发送 f0（true）还是 f1（false） */
    uint32_t       self_reply_next_bit_tick; /* 下一个码元切换时刻（ms），SELF_REPLY 用 */
    uint8_t        resend_1010_count;        /* ② 握手总控超时后重发 1010 的重试计数 */

    /* SEND_FREQ_PAIR 回传 FREQ_PAIR 后等调制器回 IDLE 的截止时刻（ms） */
    uint32_t           send_freq_pair_tx_done_deadline;

    /* 握手总控截止时刻（ms）：发完 1010 起算 SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS
     * （当前 30000ms = 4s 收尾同步 + 13s 收扫频方回复 + 13s 我方回复）建链总预算，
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
static void _reset_to_sweep(void);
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

/**
 * @brief 更新幅度表（保留各频点的最大幅值）
 * @param idx 频点索引（0~APP_MSG_FREQ_COUNT-1，对应 20Hz ~ 100Hz，0.1Hz 单位 200~1000）
 * @param amplitude 当前检测到的幅度值
 * 
 * @details
 *   为什么只记录最大值：扫频过程中同一频点会被多次检测，我们只需保留最强信号。
 * 
 * @note
 *   - 调用者：ADC 中断 ISR（app_msg_freq 模块）
 *   - ISR 安全：本函数内无阻塞、无中断控制，O(1) 执行
 *   - 竞态说明：ADC ISR 唯一写，app_node_fsm 任务读幅度表，无竞态
 */
static void _update_amp_table(uint8_t idx, uint16_t amplitude)
{
    /* 参数检查：索引范围 */
    if (idx >= APP_MSG_FREQ_COUNT)
    {
        return;
    }
    
    /* 为什么：只更新更大的幅值，保留最大值 */
    if (amplitude > s_ctx.amp_table[idx])
    {
        s_ctx.amp_table[idx] = amplitude;
    }
}

/**
 * @brief 频对决选算法
 * @param[out] p_out_f0 输出：选出的低频点（0.1Hz 单位）
 * @param[out] p_out_f1 输出：选出的高频点（0.1Hz 单位）
 * @return 0 = 成功，-1 = 有效频点不足，-2 = 找不到满足间距的频对
 * 
 * @details
 *   决选算法分为 4 步：
 *   1. 找出幅值最大的频点
 *   2. 计算强度门限 = max_amp * 70%
 *   3. 筛选超过门限的频点（称为"强频点"）
 *   4. 在强频点中找幅值最接近的两个，且间隔 ≥ 20Hz（2 步）
 * 
 *   为什么这样设计：
 *   - 70% 门限：过滤掉幅值差距太大的频点（可能是干扰）
 *   - 幅值相近原则：表明这两个频点来自同一信号源（双频 BFSK）
 *   - 最小间隔 20Hz（2 步）：保证两个频点在频域可清晰区分
 *   - 幅值只决定"选哪一对"，不决定 f0/f1 的命名；命名恒按频率高低
 *     （f0 = 低频点 = bit0，f1 = 高频点 = bit1），与调制/解调层约定一致。
 *     若按幅值命名，当高幅值频点恰为高频时 f0 > f1，解调 bit 流将整体反相。
 * 
 * @note
 *   - 调用方：app_node_fsm 主任务（不从 ISR 调用）
 *   - 输入：累积的幅度表（由 ADC ISR 更新）
 *   - 线程安全：app_node_fsm 任务独占，无竞态
 */
static int32_t _select_freq_pair(uint16_t *p_out_f0, uint16_t *p_out_f1)
{
    /* 参数检查 */
    if (p_out_f0 == NULL || p_out_f1 == NULL)
    {
        return -1;
    }

    /* 步骤 1：找到幅值最大的频点 */
    uint16_t max_amp = 0;
    
    for (uint8_t i = 0; i < APP_MSG_FREQ_COUNT; ++i)
    {
        if (s_ctx.amp_table[i] > max_amp)
        {
            max_amp = s_ctx.amp_table[i];
        }
    }
    
    if (max_amp == 0)
    {
        return -1;  /* 无有效信号 */
    }
    
    /* 步骤 2：计算强度门限 = max_amp * 70% */
    uint16_t strength_threshold = (max_amp * SWEEP_AMP_STRENGTH_THRESHOLD_PERCENT) / 100u;
    
    /* 步骤 3：筛选超过门限的频点 */
    uint8_t strong_idx[APP_MSG_FREQ_COUNT];
    uint8_t strong_cnt = 0;
    
    for (uint8_t i = 0; i < APP_MSG_FREQ_COUNT; ++i)
    {
        if (s_ctx.amp_table[i] >= strength_threshold)
        {
            strong_idx[strong_cnt++] = i;
        }
    }
    
    if (strong_cnt < SWEEP_MIN_VALID_FREQ_CNT)
    {
        return -1;  /* 强度足够的频点不足 */
    }
    
    /* 步骤 4：在强频点中找幅值最接近的两个，且满足最小间隔 */
    uint8_t  best_f0_idx = APP_MSG_FREQ_INVALID_INDEX;
    uint8_t  best_f1_idx = APP_MSG_FREQ_INVALID_INDEX;
    uint16_t best_amp_diff = 0xFFFFU;  /* 幅值差异最小为目标 */
    
    for (uint8_t i = 0; i < strong_cnt; ++i)
    {
        for (uint8_t j = i + 1; j < strong_cnt; ++j)
        {
            uint8_t  idx_a = strong_idx[i];
            uint8_t  idx_b = strong_idx[j];
            uint16_t amp_a = s_ctx.amp_table[idx_a];
            uint16_t amp_b = s_ctx.amp_table[idx_b];
            
            /* 检查频率间隔是否满足最小要求 */
            uint8_t  gap_idx = (idx_b > idx_a) ? (idx_b - idx_a) : (idx_a - idx_b);
            uint16_t gap_dhz = (uint16_t)gap_idx * APP_MSG_FREQ_STEP;

            if (gap_dhz < SWEEP_MIN_FREQ_GAP_DHZ)
            {
                continue;  /* 间隔不足，跳过 */
            }
            
            /* 计算幅值差异 */
            uint16_t amp_diff = (amp_a > amp_b) ? (amp_a - amp_b) : (amp_b - amp_a);
            
            /* 选择差异最小的那一对 */
            if (amp_diff < best_amp_diff)
            {
                best_amp_diff = amp_diff;
                
                /* f0/f1 一律按频率高低命名，不得按幅值命名：
                 * bsw_bfsk_mod / bsw_bfsk_demod 约定 f0 = 低频点 = bit0，
                 * f1 = 高频点 = bit1；索引与频率单调对应，比较索引即可。
                 * 幅值仅用于决定"选哪一对"，不参与命名。 */
                best_f0_idx = (idx_a < idx_b) ? idx_a : idx_b;
                best_f1_idx = (idx_a < idx_b) ? idx_b : idx_a;
            }
        }
    }
    
    if (best_f0_idx == APP_MSG_FREQ_INVALID_INDEX)
    {
        return -2;  /* 找不到满足间隔要求的频点对 */
    }

    /* 输出选中的频点 */
    *p_out_f0 = (uint16_t)APP_MSG_FREQ_START + (uint16_t)best_f0_idx * APP_MSG_FREQ_STEP;
    *p_out_f1 = (uint16_t)APP_MSG_FREQ_START + (uint16_t)best_f1_idx * APP_MSG_FREQ_STEP;
    return 0;
}

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

void app_scan_listen_init(void)
{
    /* 清零所有字段，包括预链接子状态机数据 */
    memset(&s_ctx, 0, sizeof(s_ctx));
    
    /* 初始化完成标记 */
    s_ctx.is_initialized = 1;
}

void app_scan_listen_enter(uint32_t now_tick)
{
    (void)now_tick;  /* 暂未使用，预留给未来扩展 */

    /* 握手时序精密（时隙/1010 窗口/ASK 互发窗口），关闭发前监听机制，
     * 避免监听等待打乱握手时序（与 app_scan_enter 同策略） */
    bsw_bfsk_mod_enable_listen(false);
    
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

    _update_amp_table(idx, amplitude);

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
    if (_select_freq_pair(&f0_dhz, &f1_dhz) != 0)
    {
        return;  /* 决选失败：留在 SWEEP 重新监听 */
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
 *   5. LED 显示预链接指示
 * 
 * @note 握手频对 hs_f0_dhz/hs_f1_dhz 由 _run_sweep() 先行写入，本函数不复位
 */
static void _enter_handshake(uint32_t now_tick)
{
    /* 硬件配置 */
    bsw_adc_ringbuf_enable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    
    /* 为什么：初始化握手子状态机的节拍与重试计数；总控截止清零，
     * 由本轮首次发完 1010（_run_self_reply）锚定 */
    s_ctx.bus_check_last_tick      = now_tick;
    s_ctx.self_reply_cur_is_f0     = true;
    s_ctx.self_reply_next_bit_tick = now_tick;
    s_ctx.resend_1010_count        = 0;
    s_ctx.handshake_total_deadline = 0;
    
    /* 子阶段切到静默观察（同时记录进入时刻、清除握手收尾标志）*/
    _set_phase(LISTEN_PHASE_QUIET_OBSERVE, now_tick);
    
    /* 用户反馈 */
    bsw_led_set_state(LED_STATE_PRELINK);
}

/**
 * @brief 放弃握手，回到 SWEEP 子阶段重新监听
 * 
 * @details
 *   两个 giveup 出口共用：QUIET_OBSERVE 检测到他人应答、WAIT_ASK_FREQ_PAIR 重发次数用尽。
 *   原 NODE_PRE_LINKED → NODE_SCAN_LISTEN 的主状态回退已折叠为本函数，
 *   对外行为与原先一致：作废上行频对 + 按 app_scan_listen_enter() 复位软硬件。
 */
static void _reset_to_sweep(void)
{
    /* 静默发射机：giveup 可能发生在重发路径之后，功放若仍在输出会污染总线 */
    (void)bsw_dac_wave_sleep(true);
    
    /* 作废本轮决选出的上行频对（与 app_link 断链出口行为一致）*/
    app_msg_freq_clear_uplink();
    
    /* 清除握手中间态（重试计数与总控截止复位；
     * TX 截止时刻进入 SEND_FREQ_PAIR 时重写，总控截止下轮首次发完 1010 时锚定） */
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
 *   特殊逻辑：进入 LISTEN_PHASE_REPLY_1010 时从 f0 开始，并计算下一个码元切换时刻。
 *   为什么：确保码元周期定时准确。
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

    /* 进入 SELF_REPLY：从 f0 开始，下一个码元周期后切换 */
    if (phase == LISTEN_PHASE_REPLY_1010)
    {
        s_ctx.self_reply_cur_is_f0     = true;
        s_ctx.self_reply_next_bit_tick = now_tick + APP_BFSK_BIT_PERIOD_MS;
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
                _reset_to_sweep();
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

    /* 步骤 4：槽点到期，配置发射机并进入回发阶段（与超时直接重发共用入口） */
    _enter_reply_1010(now_tick);
}

/**
 * @brief 进入 REPLY_1010 回发阶段（首次槽点到期与超时直接重发共用入口）
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *   发 1010 前统一配置发射机：
 *   1. 关 ADC 能量采样 + 停解调：发射期间不能采到自己的波形
 *   2. 唤醒 DDS（_reset_to_sweep()/上一轮收发可能将其掉电，不唤醒则发不出）
 *   3. 按握手频对 hs_f0_dhz/hs_f1_dhz 配置 REG_0/REG_1 并选 REG_0（从 f0 起发）
 *   4. 切到 LISTEN_PHASE_REPLY_1010（_set_phase 内复位码元节拍）
 *
 * @note 超时重发不再经过 QUIET_OBSERVE，直接调用本入口立即重发，
 *       发完由 _run_self_reply 重新锚定 30s 总控截止。
 */
static void _enter_reply_1010(uint32_t now_tick)
{
    bsw_adc_ringbuf_disable();
    app_msg_receive_stop();

    (void)bsw_dac_wave_sleep(false);
    (void)bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_0, s_ctx.hs_f0_dhz);
    (void)bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_1, s_ctx.hs_f1_dhz);
    (void)bsw_dac_wave_select(BSW_DAC_WAVE_REG_0);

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
 *   回发时长 LISTEN_REPLY_1010_MS 到期后停发，并立即用同一对频点启动解调器
 *   等待上级 ASK_FREQ_PAIR 确认，子阶段切到 LISTEN_PHASE_WAIT_ASK_FREQ_PAIR。
 *   本子阶段不产生主状态转移，因此无返回值。
 *
 * @note hard_id 不再由调用方传参，直接读 app_node_fsm 上下文（只读访问）
 */
static void _run_self_reply(uint32_t now_tick)
{
    /* 检查是否发送完成 */
    if (_phase_elapsed(now_tick) >= LISTEN_REPLY_1010_MS)
    {
        /* 发送完毕：停止发射，启动解调器监听 ASK_FREQ_PAIR，进入 WAIT_ASK_FREQ_PAIR。
         * 每次发完 1010 都重新锚定握手总控截止（SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS 建链总预算）：首次与重发
         * 各给独立预算，否则重发后 deadline 已过期，重发形同虚设。
         * 本代码块每次 1010 发完只执行一次（随即切 WAIT_ASK），无条件赋值安全。 */
        (void)bsw_dac_wave_sleep(true);

        _restart_rx_demod(now_tick);
        s_ctx.handshake_total_deadline = now_tick + LISTEN_HANDSHAKE_TOTAL_TIMEOUT_MS;

        _set_phase(LISTEN_PHASE_WAIT_ASK_FREQ_PAIR, now_tick);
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
 *   ① 发完 1010 后进入本阶段，等扫频方发回 ASK_FREQ_PAIR：
 *   1. 收 ASK_FREQ_PAIR → frame_handler 学上游地址并回传 FREQ_PAIR，本模块停解调
 *      等调制器发完（此时调制器进入 SENDING），子阶段切 SEND_FREQ_PAIR
 *   2. 握手总控超时（发完 1010 起 SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS，当前 30s）→
 *      直接重发 1010（跳过静默观察，_enter_reply_1010），发完重新起算 30s；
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
            /* ASK_FREQ_PAIR：frame_handler 学上游地址并回传 FREQ_PAIR（调制器转 SENDING），
             * 阶段门禁在 frame_handler 内靠 WAIT_ASK_FREQ_PAIR 过滤，无关帧不会误推进。*/
            (void)app_frame_handler_dispatch(&frame, now_tick, NULL);

            /* frame_handler 若回了 FREQ_PAIR，调制器已进入发送态：
             * 停解调、记录发完兜底时刻，切 SEND_FREQ_PAIR 等调制器回 IDLE。*/
            if (bsw_bfsk_mod_get_state() != BSW_BFSK_MOD_IDLE)
            {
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

    /* ② 握手总控超时（发完 1010 起 SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS，跨解调重启累计）→ 重发 1010 或放弃 */
    if ((int32_t)(now_tick - s_ctx.handshake_total_deadline) >= 0)
    {
        if (_try_retry())
        {
            /* 直接重发 1010：跳过静默观察/槽位等待，立即进 REPLY_1010
             * （内部停解调 + 关 ADC + 配置 DDS），发完由 _run_self_reply
             * 重新锚定 30s 总控截止。与扫频方"重试不重扫"对称。 */
            _enter_reply_1010(now_tick);
            return SCAN_LISTEN_EVENT_NONE;
        }

        /* 重发次数用尽（共 2 次尝试）：停解调、放弃握手，作废上行频对并回到 SWEEP 重新监听。*/
        app_msg_receive_stop();
        _reset_to_sweep();
        return SCAN_LISTEN_EVENT_NONE;
    }

    /* 解调异常终止（bit 缓冲满，仅 stop() 之外的唯一停收路径）
     * 但总控尚未截止 → 重启解调继续监听，总控截止保持不变 */
    if (ev == MSG_RECEIVE_EVENT_SESSION_END)
    {
        _restart_rx_demod(now_tick);
    }

    return SCAN_LISTEN_EVENT_NONE;
}

/**
 * @brief LISTEN_PHASE_SEND_FREQ_PAIR：回传 FREQ_PAIR 后等调制器发完 → LINKED
 * @param now_tick 当前时刻（ms）
 * @return SCAN_LISTEN_EVENT_LINKED / SCAN_LISTEN_EVENT_NONE
 *
 * @details
 *   ③ 已回传 FREQ_PAIR，等调制器把回复帧发完（释放 DAC）后直接上报 LINKED。
 *   三次握手精简：不再等扫频方 ACK，建链完成由 LINKED 阶段首帧自然确认。
 *   tx_done_deadline 为兜底：调制器状态机若未被周期任务推进，get_state()
 *   永远不回 IDLE，无兜底则握手卡死于此。
 */
static ScanListenEvent_t _run_send_freq_pair(uint32_t now_tick)
{
    bool tx_done = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE);
    bool expired = ((int32_t)(now_tick - s_ctx.send_freq_pair_tx_done_deadline) >= 0);

    if (tx_done || expired)
    {
        /* 兜底到期而调制器未回 IDLE（如 mod_run 未接周期任务）：
         * stop() = 立即关功放 + 清缓冲 + 状态强制回 IDLE，
         * 避免发射残留干扰 LINKED 即将开启的解调器，
         * 同时保证后续 mod_send() 的 IDLE 前置检查不被卡住 */
        if (!tx_done)
        {
            (void)bsw_bfsk_mod_stop();
        }
        return SCAN_LISTEN_EVENT_LINKED;
    }
    return SCAN_LISTEN_EVENT_NONE;
}
