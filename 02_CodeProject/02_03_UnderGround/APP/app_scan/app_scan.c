/**
 * @file    app_scan.c
 * @brief   主动扫频模块实现
 *
 * @details
 * 持有 NODE_SCAN 主状态的全部业务逻辑和硬件操作，内部按子阶段推进：
 * SWEEP（向下级逐个发送 19 个扫频点）→ WAIT_REPLY（检测 1010 回应并确认频对）
 * → ACK_SENT（确认窗口）。子阶段跳转在本模块内完成，
 * 只有需要主状态转移的结果（LINKED / GIVEUP）才上报给 app_node_fsm。
 *
 * 本文件不 include app_node_fsm.h：扫频参数与子阶段枚举均定义在 app_scan.h。
 */

#include "app_scan.h"
#include <string.h>
#include "app_msg_freq.h"
#include "bsw_adc_ringbuf.h"
#include "bsw_ad9833.h"
#include "bsw_bfsk_demod.h"
#include "bsw_bfsk_mod.h"
#include "bsw_led.h"
#include "bsw_node_id.h"
#include "mcal_timer.h"

/* ============================================================================ */
/* 宏定义                                                                       */
/* ============================================================================ */

/**
 * @brief 1010 回应检测的最小幅度
 * @details 与迁移前状态机的计算一致：有效门限 0 + REPLY_MIN_AMPLITUDE_MARGIN
 */
#define SCAN_REPLY_AMP_MIN_THRESHOLD    (0U + REPLY_MIN_AMPLITUDE_MARGIN)

/**
 * @brief 回应频对的最小间隔（Hz）
 * @note  取值与监听侧 APP_SCAN_LISTEN_MIN_FREQ_GAP_HZ 一致。不直接引用那个宏，
 *        否则 app_scan 要反向依赖 app_scan_listen.h；两侧必须同步修改。
 */
#define SCAN_REPLY_MIN_FREQ_GAP_HZ      (150U)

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
    uint32_t sweep_start_tick;              /* 扫频会话开始时刻（ms） */
    uint8_t  scan_freq_index;               /* 当前发送的频点索引（0~18） */
    uint32_t scan_freq_next_tick;           /* 下一次频点切换时刻（ms） */
    
    uint32_t scan_wait_reply_start_tick;    /* 等待回应的开始时刻（ms） */
    scan_phase_t scan_phase;                /* 当前子阶段（SWEEP/WAIT_REPLY/ACK_SENT） */
    uint32_t scan_ack_sent_tick;            /* ACK 发送时刻（ms） */
    uint8_t  scan_ack_retry_count;          /* ACK 重发次数 */
    uint32_t scan_1010_detected_tick;       /* 1010 检测时刻（ms） */

    /* 握手收尾（ACK_SENT 专用）：下级 FREQ_PAIR 回复已受理、ACK 回复已排入
     * 发送队列。等调制器把 ACK 发完（回 IDLE）后上报 LINKED，避免解调与
     * 发送抢时序（自干扰/起始乱码）。*/
    uint8_t  peer_reply_ack_queued;         /* 1 = ACK 回复已排入发送队列 */
    uint32_t peer_reply_ack_deadline;       /* 等调制器回 IDLE 的兜底截止时刻（ms）*/
    
    uint16_t reply_detected_f0;             /* 检测到的低频点（Hz） */
    uint16_t reply_detected_f1;             /* 检测到的高频点（Hz） */
    uint16_t reply_last_freq;               /* 上一次检测的频率（Hz） */
    uint8_t  reply_toggle_count;            /* 1010 交替切换计数 */
    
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

void app_scan_enter(uint32_t now_tick)
{
    /* 禁用 ADC、停止输入捕获（发送模式不需要接收） */
    bsw_adc_ringbuf_disable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    
    /* 子阶段复位：每次进入 NODE_SCAN 都从逐点发送开始 */
    s_ctx.scan_phase = SCAN_PHASE_SWEEP;
    s_ctx.peer_reply_ack_queued = 0;
    s_ctx.peer_reply_ack_deadline = SCAN_TICK_NOT_STARTED;

    /* 初始化扫频会话计时器 */
    s_ctx.sweep_start_tick = now_tick;
    s_ctx.scan_freq_index  = 0;
    s_ctx.scan_freq_next_tick = now_tick + SCAN_FREQ_DURATION_MS;
    
    /* 唤醒 AD9833 并发送第一个频点 */
    (void)bsw_ad9833_sleep(false);
    uint16_t first_freq = APP_MSG_FREQ_START;
    (void)bsw_ad9833_set_freq(BSW_AD9833_REG_0, first_freq);
    (void)bsw_ad9833_select(BSW_AD9833_REG_0);
    
    s_ctx.is_active = 1;
    bsw_led_set_state(LED_STATE_SCAN);
}

void app_scan_stop(void)
{
    (void)bsw_ad9833_sleep(true);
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

/**
 * @brief SCAN_PHASE_SWEEP：逐点发送扫频信号，会话到期后内部转入等待回应
 */
static ScanEvent_t _run_sweep(uint32_t now_tick)
{
    /* 按 SCAN_FREQ_DURATION_MS 逐点切换 */
    if ((int32_t)(now_tick - s_ctx.scan_freq_next_tick) >= 0)
    {
        s_ctx.scan_freq_index++;
        
        if (s_ctx.scan_freq_index < APP_MSG_FREQ_COUNT)
        {
            uint16_t next_freq = APP_MSG_FREQ_START + (s_ctx.scan_freq_index * APP_MSG_FREQ_STEP);
            (void)bsw_ad9833_set_freq(BSW_AD9833_REG_0, next_freq);
            (void)bsw_ad9833_select(BSW_AD9833_REG_0);
            s_ctx.scan_freq_next_tick = now_tick + SCAN_FREQ_DURATION_MS;
        }
        else
        {
            /* 19 个频点全部发送完毕，进入静默等待 */
            (void)bsw_ad9833_sleep(true);
        }
    }
    
    /* 850ms 会话超时：子阶段推进在模块内部完成，不上报主状态转移 */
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
    (void)bsw_ad9833_sleep(true);
    bsw_adc_ringbuf_enable();
    
    s_ctx.scan_phase                 = SCAN_PHASE_WAIT_REPLY;
    s_ctx.scan_wait_reply_start_tick = now_tick;
    s_ctx.scan_ack_sent_tick         = SCAN_TICK_NOT_STARTED;
    s_ctx.scan_ack_retry_count       = 0;
    s_ctx.scan_1010_detected_tick    = SCAN_TICK_NOT_STARTED;
    s_ctx.reply_last_freq            = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_detected_f0          = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_detected_f1          = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_toggle_count         = 0;
    s_ctx.peer_reply_ack_queued      = 0;
    s_ctx.peer_reply_ack_deadline    = SCAN_TICK_NOT_STARTED;
}

/**
 * @brief SCAN_PHASE_WAIT_REPLY / SCAN_PHASE_ACK_SENT：等待超时、确认窗口与 ACK 重发
 */
static ScanEvent_t _run_wait_reply(uint32_t now_tick)
{
    if (s_ctx.scan_phase == SCAN_PHASE_ACK_SENT)
    {
        /* 收到下级 FREQ_PAIR 回复后，frame_handler 已把 ACK 回复排入发送队列
         * （app_scan_on_peer_reply_accepted 置位）。等调制器把 ACK 发完、回到
         * IDLE 再上报 LINKED：此时 app_link_enter() 才会启动解调，避免解调与
         * 正在发送的 ACK 抢时序。
         * 兜底 deadline：调制器周期任务若未接线，get_state() 永远不会回 IDLE，
         * 没有兜底会把 SCAN 卡死。*/
        if (s_ctx.peer_reply_ack_queued)
        {
            bool tx_done = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE);
            bool expired = ((int32_t)(now_tick - s_ctx.peer_reply_ack_deadline) >= 0);

            if (tx_done || expired)
            {
                s_ctx.peer_reply_ack_queued   = 0;
                s_ctx.peer_reply_ack_deadline = SCAN_TICK_NOT_STARTED;
                return SCAN_EVENT_LINKED;
            }
        }
        return SCAN_EVENT_NONE;
    }

    /* SCAN_PHASE_WAIT_REPLY：TODO 实现等待回应完整逻辑（原 app_scan_run_wait_reply）
     *  - 超过 SCAN_WAIT_REPLY_TIMEOUT_MS 无回应 → SCAN_EVENT_GIVEUP
     *  - 上报 GIVEUP 前需在本模块内 app_msg_freq_clear_downlink() 作废下行频对 */
    (void)now_tick;
    return SCAN_EVENT_NONE;
}

/**
 * @brief 通告：下级 FREQ_PAIR 回复已受理、ACK 回复已排入发送队列
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  仅在 SCAN_PHASE_ACK_SENT 阶段有意义（其余阶段收到该通告说明握手时序异常，
 *  忽略即可）。置位后由 _run_wait_reply() 等待调制器回 IDLE 再上报 LINKED。
 */
void app_scan_on_peer_reply_accepted(uint32_t now_tick)
{
    if (s_ctx.scan_phase != SCAN_PHASE_ACK_SENT)
    {
        return;
    }

    s_ctx.peer_reply_ack_queued   = 1;
    s_ctx.peer_reply_ack_deadline = now_tick + SCAN_ACK_CONFIRM_TIMEOUT_MS;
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

        case SCAN_PHASE_WAIT_REPLY:
        case SCAN_PHASE_ACK_SENT:
            return _run_wait_reply(now_tick);

        default:
            return SCAN_EVENT_NONE;
    }
}

void app_scan_on_freq_detected(uint16_t f_hz,
                               uint16_t amplitude,
                               uint32_t now_tick)
{
    /* 子阶段门禁：本机正在发射（SWEEP）时忽略检测结果，
     * 避免把自己发出的扫频信号当成下级的 1010 回应 */
    if ((s_ctx.scan_phase != SCAN_PHASE_WAIT_REPLY)
        && (s_ctx.scan_phase != SCAN_PHASE_ACK_SENT))
    {
        return;
    }

    /* TODO: 实现 1010 检测逻辑（批次 3B）。确认成功后在本模块内一次性完成：
     *  app_msg_freq_set_downlink(f0, f1) → 设置收/发方向 → app_msg_freq_persist()
     *  → 关 ADC → 启动解调器 → scan_phase = SCAN_PHASE_ACK_SENT
     *  状态机不再参与频点写入与落盘 */
    (void)f_hz;
    (void)amplitude;
    (void)now_tick;
}
