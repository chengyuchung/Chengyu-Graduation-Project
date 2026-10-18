/**
 * @file    app_scan_listen.c
 * @brief   扫频监听模块 - 被动接收上级扫频信号
 * 
 * @details
 * 功能职责：
 * - 被动监听上级节点的扫频信号（SCAN_LISTEN 状态）
 * - 累积各频点的信号幅度
 * - 执行频对决选算法（70% 门限 + 最接近原则）
 * - 初始化预链接状态（PRE_LINKED 硬件配置和子状态机）
 * 
 * 架构：
 * - 扫频幅度表管理：app_scan_listen_update_amp_table()
 * - 频对决选算法：app_scan_listen_select_freq_pair()
 * - 预链接状态初始化：app_scan_listen_enter_pre_linked()
 * - 预链接子状态机 API：app_scan_listen_pre_xxx()
 * 
 * 并发安全：
 * - 模块维护的所有静态数据访问由 app_node_fsm 单一任务独占
 * - ISR 中的 ADC 中断通过 app_scan_listen_update_amp_table() 更新幅度表
 * - 不含锁/信号量；调用方负责外部同步
 * 
 * @note 预链接子状态机数据存储于本模块，app_node_fsm 通过公开 API 访问
 */

#include "app_scan_listen.h"
#include "app_node_fsm.h"   /* pre_linked_phase_t 枚举与 PRE_* 参数宏 */
#include "app_msg_freq.h"   /* APP_MSG_FREQ_* 常数 */
#include "bsw_adc_ringbuf.h" /* ADC 环形缓冲操作 */
#include "mcal_timer.h"      /* 定时器控制 */
#include "bsw_led.h"         /* LED 指示 */
#include "bsw_ad9833.h"      /* DDS 发射频率配置 */
#include "bsw_node_id.h"     /* 应答时间槽 */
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
/* 预链接宏定义 - 子状态机参数                                                  */
/* ============================================================================ */

/**
 * @brief 预链接总线检测周期（ms）
 * @details QUIET_OBSERVE 阶段每隔该周期检测一次总线信号（避让他人）
 */
#define PRE_LINKED_CHECK_INTERVAL_MS    (40U)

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
 *   - 预链接状态：app_node_fsm 独占访问（通过 app_scan_listen_pre_xxx() API）
 */
static struct
{
    /* ===== 扫频监听相关 ===== */
    uint16_t amp_table[SWEEP_FREQ_COUNT];   /* 19 个频点的幅度表，ADC ISR 更新 */
    uint32_t start_tick;                     /* 扫频会话开始时刻（ms） */
    uint32_t timeout_tick;                   /* 扫频超时时刻（ms） */
    uint8_t  is_active;                      /* 标志：正在监听（1）或已停止（0） */
    uint8_t  is_initialized;                 /* 标志：初始化完成 */
    
    /* ===== 预链接子状态机相关 ===== */
    /* @rationale: 预链接子状态机数据从 app_node_fsm 迁移至此 */
    uint32_t           pre_linked_last_check_tick; /* 上次检查总线的时刻（ms），QUIET_OBSERVE 用 */
    pre_linked_phase_t pre_linked_phase;           /* 当前子阶段（PRE_QUIET_OBSERVE/SELF_REPLY/WAIT_ACK） */
    uint32_t           pre_phase_enter_tick;       /* 进入当前阶段的时刻（ms） */
    bool               self_reply_cur_is_f0;       /* 标志：当前发送 f0（true）还是 f1（false） */
    uint32_t           self_reply_next_bit_tick;   /* 下一个码元切换时刻（ms），SELF_REPLY 用 */
    uint8_t            pre_ack_retry_count;        /* ACK 重试计数，WAIT_ACK 用 */
} s_ctx = {0};

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

/* ============================================================================ */
/* 内部函数声明                                                                  */
/* ============================================================================ */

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
                
                /* f0 为幅值较大的，f1 为幅值较小的 */
                if (amp_a >= amp_b)
                {
                    best_f0_idx = idx_a;
                    best_f1_idx = idx_b;
                }
                else
                {
                    best_f0_idx = idx_b;
                    best_f1_idx = idx_a;
                }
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

/* ============================================================================ */
/* 预链接状态机 API 实现                                                        */
/* ============================================================================ */

/**
 * @brief 进入预链接状态（PRE_LINKED 状态入口函数）
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *   初始化预链接状态的硬件配置和子状态机参数：
 *   1. 启用 ADC 环形缓冲（用于 QUIET_OBSERVE 阶段监测总线）
 *   2. 停止定时器输入捕获
 *   3. 初始化子状态机为 PRE_QUIET_OBSERVE
 *   4. 清零重试计数
 *   5. LED 显示预链接状态
 * 
 * @note
 *   - 调用者：app_node_fsm 主任务（状态转移时）
 *   - 线程安全：app_node_fsm 独占调用
 *   - 后续：app_node_fsm 通过 _state_run_pre_linked() 驱动子状态机
 */
void app_scan_listen_enter_pre_linked(uint32_t now_tick)
{
    /* 硬件配置 */
    bsw_adc_ringbuf_enable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    
    /* 为什么：初始化预链接子状态机所有参数 */
    s_ctx.pre_linked_last_check_tick = now_tick;
    s_ctx.pre_linked_phase           = PRE_QUIET_OBSERVE;
    s_ctx.pre_phase_enter_tick       = now_tick;
    s_ctx.self_reply_cur_is_f0       = true;
    s_ctx.self_reply_next_bit_tick   = now_tick;
    s_ctx.pre_ack_retry_count        = 0;
    
    /* 用户反馈 */
    bsw_led_set_state(LED_STATE_PRELINK);
}

/**
 * @brief 获取当前预链接子阶段
 * @return 当前子阶段（PRE_QUIET_OBSERVE/SELF_REPLY/WAIT_ACK）
 */
pre_linked_phase_t app_scan_listen_pre_get_phase(void)
{
    return s_ctx.pre_linked_phase;
}

/**
 * @brief 设置预链接子阶段并记录进入时刻
 * @param phase 目标子阶段
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *   特殊逻辑：进入 PRE_SELF_REPLY 时从 f0 开始，并计算下一个码元切换时刻。
 *   为什么：确保码元周期定时准确。
 */
void app_scan_listen_pre_set_phase(pre_linked_phase_t phase, uint32_t now_tick)
{
    s_ctx.pre_linked_phase     = phase;
    s_ctx.pre_phase_enter_tick = now_tick;
    
    /* 进入 SELF_REPLY：从 f0 开始，下一个码元周期后切换 */
    if (phase == PRE_SELF_REPLY)
    {
        s_ctx.self_reply_cur_is_f0     = true;
        s_ctx.self_reply_next_bit_tick = now_tick + PRE_BFSK_BIT_PERIOD_MS;
    }
}

/**
 * @brief 获取当前子阶段已持续时长（ms）
 * @param now_tick 当前时刻（ms）
 * @return 经过的时间（ms）
 */
uint32_t app_scan_listen_pre_phase_elapsed(uint32_t now_tick)
{
    return (uint32_t)(now_tick - s_ctx.pre_phase_enter_tick);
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
bool app_scan_listen_pre_bus_check_due(uint32_t now_tick)
{
    if ((uint32_t)(now_tick - s_ctx.pre_linked_last_check_tick) < PRE_LINKED_CHECK_INTERVAL_MS)
    {
        return false;
    }
    
    /* 为什么：自动更新检测时刻 */
    s_ctx.pre_linked_last_check_tick = now_tick;
    return true;
}

/**
 * @brief 判断是否到达下一个码元切换时刻
 * @param now_tick 当前时刻（ms）
 * @return true = 到达切换时刻，false = 还未到达
 */
bool app_scan_listen_pre_bit_toggle_due(uint32_t now_tick)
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
bool app_scan_listen_pre_toggle_bit(uint32_t now_tick)
{
    s_ctx.self_reply_cur_is_f0     = !s_ctx.self_reply_cur_is_f0;
    s_ctx.self_reply_next_bit_tick = now_tick + PRE_BFSK_BIT_PERIOD_MS;
    return s_ctx.self_reply_cur_is_f0;
}

/**
 * @brief 尝试消耗一次 ACK 重试机会
 * @return true = 还有重试机会（计数已 +1），false = 重试次数已用尽
 * 
 * @details
 *   WAIT_ACK 阶段在超时后最多重试 PRE_ACK_MAX_RETRY 次。
 *   为什么返回 bool：简化调用方的条件判断。
 */
bool app_scan_listen_pre_try_retry(void)
{
    if (s_ctx.pre_ack_retry_count >= PRE_ACK_MAX_RETRY)
    {
        return false;
    }
    
    s_ctx.pre_ack_retry_count++;
    return true;
}

/* ============================================================================ */
/* 预链接事件驱动 - QUIET_OBSERVE 阶段                                           */
/* ============================================================================ */

/**
 * @brief PRE_QUIET_OBSERVE 子阶段：等待自己的时间槽，期间监测总线避让
 * @param now_tick 当前时刻（ms）
 * @param f0_hz    待回发的上行频点 0（Hz）
 * @param f1_hz    待回发的上行频点 1（Hz）
 * @return PRE_EVENT_NONE / PRE_EVENT_DETECTED_OTHERS / PRE_EVENT_SLOT_REACHED
 *
 * @details
 *   1. 每 PRE_LINKED_CHECK_INTERVAL_MS 检测一次总线，有信号说明他人在应答 → 返回 DETECTED_OTHERS
 *   2. 未到时间槽 → 返回 NONE
 *   3. 时间槽到期 → 关闭 ADC、配置 AD9833、切到 PRE_SELF_REPLY → 返回 SLOT_REACHED
 *
 * @note 状态跳转（回 SCAN_LISTEN）由调用方 app_node_fsm 负责，避免本模块反向依赖状态机
 */
PreLinkedEvent_t app_scan_listen_pre_run_quiet_observe(uint32_t now_tick,
                                                       uint16_t f0_hz,
                                                       uint16_t f1_hz)
{
    /* 步骤 1：周期性检测总线信号 */
    if (app_scan_listen_pre_bus_check_due(now_tick))
    {
        uint32_t rms_sq = bsw_adc_ringbuf_calc_rms_sq();
        if (rms_sq > BSW_ADC_RINGBUF_SIGNAL_THRESHOLD)
        {
            /* 检测到别人应答，需要退让并重新扫频 */
            return PRE_EVENT_DETECTED_OTHERS;
        }
    }

    /* 步骤 2：计算自己的时间槽偏移；未分配槽位时按最大观察时长兜底 */
    uint32_t my_slot_offset = bsw_node_id_get_reply_delay_ms();
    if (my_slot_offset == BSW_NODE_ID_SLOT_INVALID)
    {
        my_slot_offset = PRE_QUIET_OBSERVE_MAX_MS;
    }

    /* 步骤 3：检查是否到达时间槽 */
    uint32_t since_phase_enter = app_scan_listen_pre_phase_elapsed(now_tick);
    if (since_phase_enter < my_slot_offset
        && since_phase_enter < PRE_QUIET_OBSERVE_MAX_MS)
    {
        return PRE_EVENT_NONE;
    }

    /* 步骤 4：槽点到期，配置发射机并进入回发阶段 */
    bsw_adc_ringbuf_disable();

    (void)bsw_ad9833_set_freq(BSW_AD9833_REG_0, f0_hz);
    (void)bsw_ad9833_set_freq(BSW_AD9833_REG_1, f1_hz);
    (void)bsw_ad9833_select(BSW_AD9833_REG_0);

    app_scan_listen_pre_set_phase(PRE_SELF_REPLY, now_tick);

    return PRE_EVENT_SLOT_REACHED;
}
