/**
 * @file    app_scan.c
 * @brief   主动扫频模块实现
 *
 * @details
 * 持有 SCAN 与 SCAN_WAIT_REPLY 两个状态的全部业务逻辑和硬件操作：
 * - SCAN：向下级逐个发送 19 个扫频点
 * - SCAN_WAIT_REPLY：检测下级 1010 回应波形并确认频对
 * 状态跳转由 app_node_fsm 根据本模块返回的事件完成。
 */

#include "app_scan.h"
#include <string.h>
#include "app_node_fsm.h"    /* scan_wait_reply_phase_t, SCAN_* / REPLY_* / PRE_* 宏 */
#include "app_msg_freq.h"
#include "bsw_adc_ringbuf.h"
#include "bsw_ad9833.h"
#include "bsw_bfsk_demod.h"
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
 */
#define SCAN_REPLY_MIN_FREQ_GAP_HZ      (APP_SCAN_LISTEN_MIN_FREQ_GAP_HZ)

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
    scan_wait_reply_phase_t scan_wait_reply_phase;  /* PHASE 阶段标记 */
    uint32_t scan_ack_sent_tick;            /* ACK 发送时刻（ms） */
    uint8_t  scan_ack_retry_count;          /* ACK 重发次数 */
    uint32_t scan_1010_detected_tick;       /* 1010 检测时刻（ms） */
    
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

void app_scan_start(uint32_t now_tick)
{
    /* 禁用 ADC、停止输入捕获（发送模式不需要接收） */
    bsw_adc_ringbuf_disable();
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    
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
    s_ctx.is_active = 0;
}

ScanEvent_t app_scan_run(uint32_t now_tick)
{
    if (!s_ctx.is_active)
        return SCAN_EVENT_NONE;
    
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
            /* 19 个频点全部发送完毕 */
            (void)bsw_ad9833_sleep(true);
        }
    }
    
    /* 850ms 会话超时检查 */
    if ((now_tick - s_ctx.sweep_start_tick) >= SWEEP_SESSION_TIMEOUT_MS)
    {
        return SCAN_EVENT_SWEEP_DONE;
    }
    
    return SCAN_EVENT_NONE;
}

void app_scan_enter_wait_reply(uint32_t now_tick)
{
    (void)bsw_ad9833_sleep(true);
    bsw_adc_ringbuf_enable();
    
    s_ctx.scan_wait_reply_start_tick = now_tick;
    s_ctx.scan_wait_reply_phase      = SCAN_WAIT_1010;
    s_ctx.scan_ack_sent_tick         = QUIET_NOT_STARTED;
    s_ctx.scan_ack_retry_count       = 0;
    s_ctx.scan_1010_detected_tick    = QUIET_NOT_STARTED;
    s_ctx.reply_last_freq            = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_detected_f0          = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_detected_f1          = APP_FREQ_NOT_LOCKED;
    s_ctx.reply_toggle_count         = 0;
}

ScanWaitReplyEvent_t app_scan_run_wait_reply(uint32_t now_tick)
{
    /* TODO: 实现 SCAN_WAIT_REPLY 完整逻辑 */
    (void)now_tick;
    return SCAN_WAIT_EVENT_NONE;
}

bool app_scan_on_freq_detected(uint16_t f_hz,
                               uint16_t amplitude,
                               uint32_t now_tick,
                               app_freq_pair_t *p_pair)
{
    /* TODO: 实现 1010 检测逻辑 */
    (void)f_hz;
    (void)amplitude;
    (void)now_tick;
    (void)p_pair;
    return false;
}
