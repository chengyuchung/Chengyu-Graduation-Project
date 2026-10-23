/**
 * @file    app_scan_listen.c
 * @brief   扫频监听模块 - NODE_SCAN_LISTEN 主状态的全部业务实现
 * 
 * @details
 * 功能职责（四阶段子状态机，原 NODE_PRE_LINKED 已折叠进来）：
 * - LISTEN_PHASE_SWEEP        ：监听上级扫频、累积幅度表、850ms 会话到期决选频对
 * - LISTEN_PHASE_QUIET_OBSERVE：静默观察等待自己的时隙，监测总线避让他人
 * - LISTEN_PHASE_SELF_REPLY   ：在决选频对上回发 1010 波形
 * - LISTEN_PHASE_WAIT_ACK     ：等待上级 ASK_FREQ_PAIR 确认，校验频对后回复
 * 
 * 架构：
 * - 子阶段推进、上行频点写入（app_msg_freq）、失败回退（clear_uplink +
 *   退回 SWEEP）全部内部完成，对外只上报 SCAN_LISTEN_EVENT_LINKED
 * - app_scan_listen_get_phase() 只读，供 app_frame_handler 帧过滤
 * 
 * 并发安全：
 * - 模块维护的所有静态数据访问由 app_node_fsm 单一任务独占
 * - ISR 中的 ADC 中断通过 app_scan_listen_update_amp_table() 更新幅度表
 * - 不含锁/信号量；调用方负责外部同步
 */

#include "app_scan_listen.h"
#include "app_node_fsm.h"   /* APP_BFSK_BIT_PERIOD_MS（协议级共享码元周期） */
#include "app_msg_freq.h"   /* APP_MSG_FREQ_* 常数 */
#include "bsw_adc_ringbuf.h" /* ADC 环形缓冲操作 */
#include "mcal_timer.h"      /* 定时器控制 */
#include "bsw_led.h"         /* LED 指示 */
#include "bsw_ad9833.h"      /* DDS 发射频率配置 */
#include "bsw_node_id.h"     /* 应答时间槽 */
#include "bsw_bfsk_demod.h"  /* BFSK 解调器 */
#include "bsw_bfsk_mod.h"    /* 调制器状态查询（等回复帧发完）*/
#include "app_msg_send.h"    /* 发送握手回复帧 */
#include "bsw_proto.h"       /* 协议层接口 */
#include <string.h>

/* ============================================================================ */
/* 扫频监听宏定义 - 频点和幅度表相关                                              */
/* ============================================================================ */

/**
 * @brief 扫频频点总数
 * @details 19 个频点：125Hz ~ 1025Hz，步进 50Hz
 */
#define SWEEP_FREQ_COUNT                (19U)

/**
 * @brief 扫频起始频率（Hz）
 * @details 最低频点频率
 */
#define SWEEP_FREQ_START                (125U)

/**
 * @brief 扫频频率步进（Hz）
 * @details 相邻频点之间的间隔
 */
#define SWEEP_FREQ_STEP                 (50U)

/**
 * @brief 扫频频率容差（Hz）
 * @details 检测到的频率与标准频点的最大允许偏差
 */
#define SWEEP_FREQ_TOLERANCE_HZ         (15U)

/**
 * @brief 扫频会话超时时间（ms）
 * @details 从监听启动起，850ms 后若未到达决选条件则硬超时
 */
#define SWEEP_SESSION_TIMEOUT_MS        (850U)

/**
 * @brief 幅度有效门限
 * @details 低于此值的信号视为无效噪声，不纳入幅度表
 */
#define SWEEP_AMP_VALID_THRESHOLD       (100U)

/**
 * @brief 频对最小间隔（Hz）
 * @details 两个频点之间必须相距至少该距离才能作为有效的频对
 */
#define SWEEP_MIN_FREQ_GAP_HZ           (150U)

/* ============================================================================ */
/* 扫频监听宏定义 - 标志和算法参数                                               */
/* ============================================================================ */

/**
 * @brief 未启动标记
 * @details 用于初始化扫频开始时刻，表示扫频还未开始
 */
#define SWEEP_NOT_STARTED               (0U)

/**
 * @brief 无效频点索引标记
 * @details 在频对决选时用于标记未找到的频点
 */
#define SWEEP_FREQ_INDEX_INVALID        (0xFFU)

/**
 * @brief 强度门限百分比（%）
 * @details 决选算法选择幅值≥(max_amp * 70%) 的频点作为强频点
 */
#define SWEEP_AMP_STRENGTH_THRESHOLD_PERCENT (70U)

/**
 * @brief 最少有效频点数
 * @details 必须至少检测到该数量的强频点才能进行决选
 */
#define SWEEP_MIN_VALID_FREQ_CNT        (10U)

/* ============================================================================ */
/* 握手子状态机宏定义 - 模块内部参数                                              */
/* ============================================================================ */

/**
 * @brief 握手总线检测周期（ms）
 * @details QUIET_OBSERVE 阶段每隔该周期检测一次总线信号（避让他人）
 */
#define LISTEN_BUS_CHECK_INTERVAL_MS    (40U)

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
 *   - 同步机制：app_node_fsm 负责外部同步，ISR 通过 app_scan_listen_update_amp_table() 更新
 *   - 幅度表更新：ADC ISR 单向写，app_node_fsm 读取（无竞态）
 *   - 握手子阶段：app_node_fsm 独占驱动（仅通过 app_scan_listen_run()，子阶段推进全部内部完成）
 */
static struct
{
    /* ===== 扫频监听相关 ===== */
    uint16_t amp_table[SWEEP_FREQ_COUNT];   /* 19 个频点的幅度表，ADC ISR 更新 */
    uint32_t start_tick;                     /* 扫频会话开始时刻（ms） */
    uint32_t timeout_tick;                   /* 扫频超时时刻（ms） */
    uint8_t  is_active;                      /* 标志：正在监听（1）或已停止（0） */
    uint8_t  is_initialized;                 /* 标志：初始化完成 */
    
    /* ===== 握手子状态机相关（原 NODE_PRE_LINKED 已折叠为本状态子阶段） ===== */
    listen_phase_t listen_phase;             /* 当前子阶段（SWEEP/QUIET_OBSERVE/SELF_REPLY/WAIT_ACK） */
    uint32_t       phase_enter_tick;         /* 进入当前阶段的时刻（ms） */
    uint32_t       bus_check_last_tick;      /* 上次检查总线的时刻（ms），QUIET_OBSERVE 用 */
    uint16_t       hs_f0_hz;                 /* 握手频对低频点（Hz），SWEEP 决选成功后写入 */
    uint16_t       hs_f1_hz;                 /* 握手频对高频点（Hz） */
    bool           self_reply_cur_is_f0;     /* 标志：当前发送 f0（true）还是 f1（false） */
    uint32_t       self_reply_next_bit_tick; /* 下一个码元切换时刻（ms），SELF_REPLY 用 */
    uint8_t        ack_retry_count;          /* ACK 重试计数，WAIT_ACK 用 */

    /* 握手收尾（WAIT_ACK 专用）
     * 为什么需要粘滞标志：帧已被 proto_rx_take_frame() 取走，下一 tick 不会再
     * 进入同一个分支，所以"已确认、只等发完"这个中间态必须自己记住。*/
    bool               wait_ack_link_ready;        /* 频对已校验、回复帧已发出 */
    uint32_t           wait_ack_tx_done_deadline;  /* 等调制器回 IDLE 的截止时刻（ms）*/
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
static void _run_self_reply(uint32_t now_tick);
static ScanListenEvent_t _run_wait_ack(uint32_t now_tick);
static void _set_phase(listen_phase_t phase, uint32_t now_tick);
static uint32_t _phase_elapsed(uint32_t now_tick);
static bool _bus_check_due(uint32_t now_tick);
static bool _bit_toggle_due(uint32_t now_tick);
static bool _toggle_bit(uint32_t now_tick);
static bool _try_retry(void);

/**
 * @brief 更新幅度表（保留各频点的最大幅值）
 * @param idx 频点索引（0~18，对应 125Hz ~ 1025Hz）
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
    if (idx >= SWEEP_FREQ_COUNT)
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
 * @param[out] p_out_f0 输出：选出的低频点（Hz）
 * @param[out] p_out_f1 输出：选出的高频点（Hz）
 * @return 0 = 成功，-1 = 有效频点不足，-2 = 找不到满足间距的频对
 * 
 * @details
 *   决选算法分为 4 步：
 *   1. 找出幅值最大的频点
 *   2. 计算强度门限 = max_amp * 70%
 *   3. 筛选超过门限的频点（称为"强频点"）
 *   4. 在强频点中找幅值最接近的两个，且间隔 ≥ 150Hz
 * 
 *   为什么这样设计：
 *   - 70% 门限：过滤掉幅值差距太大的频点（可能是干扰）
 *   - 幅值相近原则：表明这两个频点来自同一信号源（双频 BFSK）
 *   - 最小间隔 150Hz：保证两个频点在频域可清晰区分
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
            uint16_t gap_hz  = (uint16_t)gap_idx * APP_MSG_FREQ_STEP;
            
            if (gap_hz < SWEEP_MIN_FREQ_GAP_HZ)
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

void app_scan_listen_start(uint32_t now_tick)
{
    (void)now_tick;  /* 暂未使用，预留给未来扩展 */
    
    /* 为什么：清空幅度表，准备新一轮监听 */
    memset(s_ctx.amp_table, 0, sizeof(s_ctx.amp_table));
    
    /* 重置计时器 */
    s_ctx.start_tick   = 0;
    s_ctx.timeout_tick = 0;
    
    /* 标记为活动状态 */
    s_ctx.is_active = 1;
    
    /* 子阶段复位：进入 NODE_SCAN_LISTEN 一律从扫频监听开始 */
    s_ctx.listen_phase = LISTEN_PHASE_SWEEP;
    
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

uint8_t app_scan_listen_get_valid_freq_count(void)
{
    uint8_t cnt = 0;
    
    /* 为什么：统计幅值超过门限的频点数，用于判断信号强度 */
    for (uint8_t i = 0; i < APP_MSG_FREQ_COUNT; ++i)
    {
        if (s_ctx.amp_table[i] > APP_SCAN_LISTEN_AMP_VALID_THRESHOLD)
        {
            ++cnt;
        }
    }
    
    return cnt;
}

void app_scan_listen_update_amp_table(uint8_t idx, uint16_t amplitude)
{
    _update_amp_table(idx, amplitude);
}

int32_t app_scan_listen_select_freq_pair(uint16_t *p_out_f0, uint16_t *p_out_f1)
{
    return _select_freq_pair(p_out_f0, p_out_f1);
}

void app_scan_listen_on_freq_detected(uint16_t f_hz, uint16_t amplitude, uint32_t now_tick)
{
    /* 子阶段门禁：仅 SWEEP 阶段累积幅度表。
     * 握手期间（QUIET_OBSERVE/SELF_REPLY/WAIT_ACK）总线上是本机发射
     * 或他人应答，喂进来会污染幅度表并引发重复决选 */
    if (s_ctx.listen_phase != LISTEN_PHASE_SWEEP)
    {
        return;
    }

    uint8_t idx = app_msg_freq_to_index(f_hz);
    if (idx == APP_MSG_FREQ_INVALID_INDEX)
    {
        return;
    }

    _update_amp_table(idx, amplitude);

    /* 首次命中才启动 850ms 会话倒计时，之后的命中只累积幅度 */
    if (s_ctx.start_tick == SWEEP_NOT_STARTED)
    {
        s_ctx.start_tick   = now_tick;
        s_ctx.timeout_tick = now_tick + SWEEP_SESSION_TIMEOUT_MS;
    }
}

ScanListenEvent_t app_scan_listen_run(uint32_t now_tick)
{
    switch (s_ctx.listen_phase)
    {
    case LISTEN_PHASE_SWEEP:
        _run_sweep(now_tick);
        break;

    case LISTEN_PHASE_QUIET_OBSERVE:
        _run_quiet_observe(now_tick);
        break;

    case LISTEN_PHASE_SELF_REPLY:
        _run_self_reply(now_tick);
        break;

    case LISTEN_PHASE_WAIT_ACK:
        return _run_wait_ack(now_tick);

    default:
        break;
    }

    return SCAN_LISTEN_EVENT_NONE;
}

/**
 * @brief SWEEP 子阶段：850ms 会话到期决选，成功则写入频对并转入握手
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
    s_ctx.timeout_tick = SWEEP_NOT_STARTED;

    uint16_t f0_hz = 0, f1_hz = 0;
    if (_select_freq_pair(&f0_hz, &f1_hz) != 0)
    {
        return;  /* 决选失败：留在 SWEEP 重新监听 */
    }

    /* 决选出的频对来自上级扫频 → 本节点的上行频对。
     * 频点/方向写入内聚到本模块，状态机零业务写入（与原 fsm 行为一致） */
    (void)app_msg_freq_set_uplink(f0_hz, f1_hz);
    app_msg_freq_set_dir(APP_FREQ_DIR_UPLINK);
    s_ctx.hs_f0_hz = f0_hz;
    s_ctx.hs_f1_hz = f1_hz;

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
 * @note 握手频对 hs_f0_hz/hs_f1_hz 由 _run_sweep() 先行写入，本函数不复位
 */
static void _enter_handshake(uint32_t now_tick)
{
    /* 硬件配置 */
    bsw_adc_ringbuf_enable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    
    /* 为什么：初始化握手子状态机的节拍与重试计数 */
    s_ctx.bus_check_last_tick      = now_tick;
    s_ctx.self_reply_cur_is_f0     = true;
    s_ctx.self_reply_next_bit_tick = now_tick;
    s_ctx.ack_retry_count          = 0;
    
    /* 子阶段切到静默观察（同时记录进入时刻、清除握手收尾标志）*/
    _set_phase(LISTEN_PHASE_QUIET_OBSERVE, now_tick);
    
    /* 用户反馈 */
    bsw_led_set_state(LED_STATE_PRELINK);
}

/**
 * @brief 放弃握手，回到 SWEEP 子阶段重新监听
 * 
 * @details
 *   两个 giveup 出口共用：QUIET_OBSERVE 检测到他人应答、WAIT_ACK 重发次数用尽。
 *   原 NODE_PRE_LINKED → NODE_SCAN_LISTEN 的主状态回退已折叠为本函数，
 *   对外行为与原先一致：作废上行频对 + 按 app_scan_listen_start() 复位软硬件。
 */
static void _reset_to_sweep(void)
{
    /* 静默发射机：giveup 可能发生在重发路径之后，功放若仍在输出会污染总线 */
    (void)bsw_ad9833_sleep(true);
    
    /* 作废本轮决选出的上行频对（与 app_link 断链出口行为一致）*/
    app_msg_freq_clear_uplink();
    
    /* 清除握手收尾中间态 */
    s_ctx.wait_ack_link_ready = false;
    s_ctx.ack_retry_count     = 0;
    
    /* 复用监听入口：清幅度表、复位会话计时、开 ADC、关 IC、LED 回 LISTEN，
     * 并把子阶段复位为 LISTEN_PHASE_SWEEP */
    app_scan_listen_start(0U);
}

/**
 * @brief 获取当前子阶段（供 app_frame_handler 做接收帧过滤门禁）
 * @return 当前子阶段（SWEEP/QUIET_OBSERVE/SELF_REPLY/WAIT_ACK）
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
 *   特殊逻辑：进入 LISTEN_PHASE_SELF_REPLY 时从 f0 开始，并计算下一个码元切换时刻。
 *   为什么：确保码元周期定时准确。
 */
static void _set_phase(listen_phase_t phase, uint32_t now_tick)
{
    s_ctx.listen_phase     = phase;
    s_ctx.phase_enter_tick = now_tick;

    /* 阶段切换一律清除握手收尾标志（重发路径不能残留上一轮的中间态）*/
    s_ctx.wait_ack_link_ready = false;
    
    /* 进入 SELF_REPLY：从 f0 开始，下一个码元周期后切换 */
    if (phase == LISTEN_PHASE_SELF_REPLY)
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
 *   QUIET_OBSERVE 阶段每 40ms 检测一次总线，判断是否有他人在应答。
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
 * @brief 切换当前码元（f0 ↔ f1），并更新下一码元切换时刻
 * @param now_tick 当前时刻（ms）
 * @return true = 切换后为 f0，false = 切换后为 f1
 * 
 * @details
 *   SELF_REPLY 阶段需要在 f0 和 f1 之间交替，形成 1010 波形。
 *   返回值表示切换后的频点，调用方用于控制 AD9833 输出。
 */
static bool _toggle_bit(uint32_t now_tick)
{
    s_ctx.self_reply_cur_is_f0     = !s_ctx.self_reply_cur_is_f0;
    s_ctx.self_reply_next_bit_tick = now_tick + APP_BFSK_BIT_PERIOD_MS;
    return s_ctx.self_reply_cur_is_f0;
}

/**
 * @brief 尝试消耗一次 ACK 重试机会
 * @return true = 还有重试机会（计数已 +1），false = 重试次数已用尽
 * 
 * @details
 *   WAIT_ACK 阶段在超时后最多重试 LISTEN_ACK_MAX_RETRY 次。
 *   为什么返回 bool：简化调用方的条件判断。
 */
static bool _try_retry(void)
{
    if (s_ctx.ack_retry_count >= LISTEN_ACK_MAX_RETRY)
    {
        return false;
    }
    
    s_ctx.ack_retry_count++;
    return true;
}

/* ============================================================================ */
/* 握手子阶段驱动（QUIET_OBSERVE / SELF_REPLY / WAIT_ACK）                                           */
/* ============================================================================ */

/**
 * @brief LISTEN_PHASE_QUIET_OBSERVE：等待自己的时间槽，期间监测总线避让
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *   1. 每 LISTEN_BUS_CHECK_INTERVAL_MS 检测一次总线，有信号说明他人在应答
 *      → _reset_to_sweep() 退让，本轮握手作废（不再向状态机上报事件）
 *   2. 未到时间槽 → 直接返回，继续留在本子阶段
 *   3. 时间槽到期 → 关闭 ADC、按 hs_f0_hz/hs_f1_hz 配置 AD9833、切到 SELF_REPLY
 *
 * @note 握手频对取自 s_ctx.hs_f0_hz/hs_f1_hz（SWEEP 决选成功时写入），
 *       不再依赖调用方从 app_msg_freq 取参后传入
 */
static void _run_quiet_observe(uint32_t now_tick)
{
    /* 步骤 1：周期性检测总线信号 */
    if (_bus_check_due(now_tick))
    {
        uint32_t rms_sq = bsw_adc_ringbuf_calc_rms_sq();
        if (rms_sq > BSW_ADC_RINGBUF_SIGNAL_THRESHOLD)
        {
            /* 检测到别人应答：退让，作废上行频对并回到 SWEEP 重新监听 */
            _reset_to_sweep();
            return;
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

    /* 步骤 4：槽点到期，配置发射机并进入回发阶段 */
    bsw_adc_ringbuf_disable();

    (void)bsw_ad9833_set_freq(BSW_AD9833_REG_0, s_ctx.hs_f0_hz);
    (void)bsw_ad9833_set_freq(BSW_AD9833_REG_1, s_ctx.hs_f1_hz);
    (void)bsw_ad9833_select(BSW_AD9833_REG_0);

    _set_phase(LISTEN_PHASE_SELF_REPLY, now_tick);
}

/**
 * @brief LISTEN_PHASE_SELF_REPLY：在 (hs_f0, hs_f1) 上交替发送 1010 波形
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *   回发时长 LISTEN_REPLY_DURATION_MS 到期后停发，并立即用同一对频点启动解调器
 *   等待上级 ASK_FREQ_PAIR 确认，子阶段切到 LISTEN_PHASE_WAIT_ACK。
 *   本子阶段不产生主状态转移，因此无返回值。
 *
 * @note hard_id 不再由调用方传参，直接读 app_node_fsm 上下文（只读访问）
 */
static void _run_self_reply(uint32_t now_tick)
{
    /* 检查是否发送完成 */
    if (_phase_elapsed(now_tick) >= LISTEN_REPLY_DURATION_MS)
    {
        /* 发送完毕：停止发射，启动解调器监听 ACK，进入 WAIT_ACK */
        (void)bsw_ad9833_sleep(true);

        bsw_bfsk_demod_start(s_ctx.hs_f0_hz,
                             s_ctx.hs_f1_hz,
                             APP_BFSK_BIT_PERIOD_MS,
                             LISTEN_ACK_TIMEOUT_MS,
                             app_node_fsm_get_ctx()->hard_id,
                             now_tick);

        _set_phase(LISTEN_PHASE_WAIT_ACK, now_tick);
        return;
    }
    
    /* 检查是否到达下一个码元切换时刻 */
    if (!_bit_toggle_due(now_tick))
    {
        return;
    }
    
    /* 切换频率（f0 ↔ f1） */
    bool is_f0 = _toggle_bit(now_tick);
    (void)bsw_ad9833_select(is_f0 ? BSW_AD9833_REG_0 : BSW_AD9833_REG_1);
    
    return;
}

/**
 * @brief 回复 ASK_FREQ_PAIR 帧（原样回传频对，交换地址）
 * @param p_req 上级发来的 ASK_FREQ_PAIR 帧
 *
 * @details
 *  为什么必须回这一帧：上级扫频时用的是广播地址，它根本不知道本机地址。
 *  本帧的 SRC 字段就是本机地址的唯一传递途径，上级收到后才能存为下级地址。
 *  频对原样回传，让上级能用精确比对确认"这帧确实是回给我的"。
 *
 * @note 走 app_msg_send_ack() 通道：发完即走。上级不会再给这帧回 ACK，
 *       若走带重传的通道会白白占用发送缓冲区并重发 3 次，干扰已建立的链路。
 */
static void _reply_ask_freq_pair(const proto_frame_t *p_req)
{
    proto_frame_t reply;

    reply.addr.dst           = p_req->addr.src;   /* 回给上级 */
    reply.addr.src           = bsw_node_id_get(); /* 上级靠这个字段学到本机地址 */
    reply.type_info.type     = PROTO_TYPE_ASK;
    reply.type_info.msg_num  = PROTO_ASK_FREQ_PAIR;
    reply.seq                = p_req->seq;
    reply.payload_len        = 4;
    reply.payload[0]         = p_req->payload[0];
    reply.payload[1]         = p_req->payload[1];
    reply.payload[2]         = p_req->payload[2];
    reply.payload[3]         = p_req->payload[3];

    (void)app_msg_send_ack(&reply);
}

/**
 * @brief LISTEN_PHASE_WAIT_ACK：等待上级 ASK_FREQ_PAIR 确认
 * @param now_tick 当前时刻（ms）
 * @return SCAN_LISTEN_EVENT_LINKED = 握手完成，请主状态切到 NODE_LINKED
 *         SCAN_LISTEN_EVENT_NONE   = 继续等待 / 重试 / 已放弃（放弃时内部已回 SWEEP）
 *
 * @details
 *   握手频对取自 s_ctx.hs_f0_hz/hs_f1_hz。三个出口：
 *   1. 频对精确匹配 → 学上级地址、回同帧、停解调器，转粘滞收尾
 *   2. 粘滞收尾且调制器发完（或超时兜底）→ 上报 LINKED
 *   3. 解调超时且重试次数用尽 → _reset_to_sweep()，上报 NONE
 */
static ScanListenEvent_t _run_wait_ack(uint32_t now_tick)
{
    /* 握手已确认，回复帧已发出：只等调制器把它发完。
     * 为什么必须等：LINKED 入口会立即启动解调器并操作 AD9833，
     * 若功放还在发帧，两边抢同一颗 DDS，链路第一帧必然损坏。
     * 减法用有符号比较，避免 tick 回绕误判。*/
    if (s_ctx.wait_ack_link_ready)
    {
        bool tx_done = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE);
        bool expired = ((int32_t)(now_tick - s_ctx.wait_ack_tx_done_deadline) >= 0);

        if (tx_done || expired)
        {
            s_ctx.wait_ack_link_ready = false;
            return SCAN_LISTEN_EVENT_LINKED;
        }
        return SCAN_LISTEN_EVENT_NONE;
    }

    bsw_bfsk_demod_state_t demod_state = bsw_bfsk_demod_get_state();
    
    if (demod_state == BSW_BFSK_DEMOD_DONE_OK)
    {
        bsw_bfsk_demod_result_t demod_result;
        if (bsw_bfsk_demod_take_result(&demod_result, now_tick) == BSW_BFSK_DEMOD_OK)
        {
            /* 初始化协议接收器（首次） */
            static bool s_proto_rx_initialized = false;
            if (!s_proto_rx_initialized)
            {
                proto_rx_init(bsw_node_id_get());
                s_proto_rx_initialized = true;
            }
            
            /* 把 bit 流喂给协议层 */
            proto_rx_feed_bits(demod_result.bit_buf, demod_result.bit_count);
            
            /* 检查是否有解析好的帧 */
            if (proto_rx_get_state() == PROTO_RX_DONE)
            {
                proto_frame_t frame;
                if (proto_rx_take_frame(&frame) == PROTO_ERR_OK)
                {
                    /* 检查是否是 ACK 帧（ASK_FREQ_PAIR: type=0x2, msg_num=0xC） */
                    if (frame.type_info.type == PROTO_TYPE_ASK 
                        && frame.type_info.msg_num == PROTO_ASK_FREQ_PAIR)
                    {
                        if (frame.payload_len >= 4)
                        {
                            uint16_t ack_f0 = frame.payload[0] | (frame.payload[1] << 8);
                            uint16_t ack_f1 = frame.payload[2] | (frame.payload[3] << 8);
                            
                            if (ack_f0 == s_ctx.hs_f0_hz && ack_f1 == s_ctx.hs_f1_hz)
                            {
                                /* 频对精确匹配就是寻址手段：
                                 * 握手第一帧是广播，总线上所有 WAIT_ACK 节点都收得到，
                                 * 只有频对对得上的节点才知道"这帧是发给我的"。*/
                                bsw_node_id_set_upstream(frame.addr.src);

                                /* 回复同帧，把本机地址传给上级 */
                                _reply_ask_freq_pair(&frame);

                                bsw_bfsk_demod_stop();

                                /* 转入收尾等待：下一 tick 起只轮询调制器状态 */
                                s_ctx.wait_ack_link_ready       = true;
                                s_ctx.wait_ack_tx_done_deadline = now_tick
                                                                + LISTEN_WAIT_ACK_TX_DONE_MAX_MS;
                                return SCAN_LISTEN_EVENT_NONE;
                            }
                        }
                    }
                }
            }
        }
        return SCAN_LISTEN_EVENT_NONE;
    }
    else if (demod_state == BSW_BFSK_DEMOD_DONE_TIMEOUT)
    {
        bsw_bfsk_demod_stop();
        
        if (_try_retry())
        {
            /* 重新发送频对 */
            (void)bsw_ad9833_sleep(false);
            (void)bsw_ad9833_set_freq(BSW_AD9833_REG_0, s_ctx.hs_f0_hz);
            (void)bsw_ad9833_set_freq(BSW_AD9833_REG_1, s_ctx.hs_f1_hz);
            (void)bsw_ad9833_select(BSW_AD9833_REG_0);
            
            _set_phase(LISTEN_PHASE_SELF_REPLY, now_tick);
            return SCAN_LISTEN_EVENT_NONE;
        }

        /* 重发次数用尽：放弃握手，作废上行频对并回到 SWEEP 重新监听。
         * 原 PRE_EVENT_ACK_TIMEOUT_GIVEUP 由 app_node_fsm 转成主状态回退，
         * 折叠后该出口内化为本模块的 _reset_to_sweep()。*/
        _reset_to_sweep();
        return SCAN_LISTEN_EVENT_NONE;
    }
    
    return SCAN_LISTEN_EVENT_NONE;
}
