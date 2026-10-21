/**
 * @file    app_scan.h
 * @brief   主动扫频模块 - 向下级发送扫频信号并等待下级回应
 *
 * @details
 * 本模块持有 SCAN 与 SCAN_WAIT_REPLY 两个状态的全部业务逻辑和硬件操作：
 * - SCAN：逐个发送 19 个扫频点，850ms 会话到期后上报事件
 * - SCAN_WAIT_REPLY：检测下级的 1010 回应波形，确认频对后启动解调器等待确认
 *
 * app_node_fsm 只根据本模块返回的事件做状态跳转和频对落盘。
 *
 * 使用流程：
 * 1. app_scan_init() 系统启动时调用一次
 * 2. 进入 SCAN：app_scan_start()，周期调用 app_scan_run()，
 *    收到 SCAN_EVENT_SWEEP_DONE 后由状态机转入 SCAN_WAIT_REPLY
 * 3. 进入 SCAN_WAIT_REPLY：app_scan_enter_wait_reply()
 *    - ADC 检测到频率时调用 app_scan_on_freq_detected()
 *    - 周期调用 app_scan_run_wait_reply() 处理超时与确认
 * 4. 需要中止扫频时调用 app_scan_stop()
 */

#ifndef APP_SCAN_H
#define APP_SCAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "app_msg_freq.h"    /* app_freq_pair_t */
#include "app_node_fsm.h"    /* scan_wait_reply_phase_t */

/* ============================================================================ */
/* 事件类型                                                                      */
/* ============================================================================ */

/**
 * @brief SCAN 状态事件
 */
typedef enum {
    SCAN_EVENT_NONE = 0,        /*!< 继续发送，无需状态转移 */
    SCAN_EVENT_SWEEP_DONE,      /*!< 850ms 扫频会话结束，转入 SCAN_WAIT_REPLY */
} ScanEvent_t;

/**
 * @brief SCAN_WAIT_REPLY 状态事件
 */
typedef enum {
    SCAN_WAIT_EVENT_NONE = 0,       /*!< 继续等待 */
    SCAN_WAIT_EVENT_NO_REPLY,       /*!< 下级始终没有回应，回 SCAN_LISTEN（ADC 已在模块内关闭） */
    SCAN_WAIT_EVENT_LINK_CONFIRMED, /*!< 确认窗口内无重复 1010，链路建立，转 LINKED */
    SCAN_WAIT_EVENT_RETRY_EXHAUSTED,/*!< ACK 重发次数用尽，回 SCAN_LISTEN 并清下行频点 */
} ScanWaitReplyEvent_t;

/* ============================================================================ */
/* 公开 API 声明                                                                */
/* ============================================================================ */

/**
 * @brief 初始化主动扫频模块
 * @details 必须在使用前调用一次
 */
void app_scan_init(void);

/**
 * @brief 启动主动扫频会话（SCAN 状态入口）
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  1. 禁用 ADC、停止输入捕获（发送模式不需要接收）
 *  2. 以 now_tick 作为本轮 850ms 会话起点
 *  3. 唤醒 AD9833 并发送第一个频点
 *  4. LED 显示扫频状态
 */
void app_scan_start(uint32_t now_tick);

/**
 * @brief 停止主动扫频会话
 * @details AD9833 进入睡眠，清除活动标志
 */
void app_scan_stop(void);

/**
 * @brief 运行 SCAN 状态：按 SCAN_FREQ_DURATION_MS 逐点切换频率并检查会话超时
 * @param now_tick 当前时刻（ms）
 * @return SCAN_EVENT_SWEEP_DONE 表示会话结束，其余返回 SCAN_EVENT_NONE
 *
 * @details
 *  19 个频点发完后 AD9833 进入睡眠，但仍等满 850ms，
 *  让接收方有足够时间处理幅度表。
 */
ScanEvent_t app_scan_run(uint32_t now_tick);

/**
 * @brief 进入等待下级回应阶段（SCAN_WAIT_REPLY 状态入口）
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  1. AD9833 进入睡眠，启用 ADC 环形缓冲（接收模式）
 *  2. 复位 1010 检测参数，进入 SCAN_WAIT_1010 子阶段
 */
void app_scan_enter_wait_reply(uint32_t now_tick);

/**
 * @brief 运行 SCAN_WAIT_REPLY 状态：处理等待超时、确认窗口与 ACK 重发
 * @param now_tick 当前时刻（ms）
 * @return 事件类型
 *
 * @details
 *  SCAN_WAIT_1010：超过 SCAN_WAIT_REPLY_TIMEOUT_MS 无回应 → NO_REPLY
 *  SCAN_ACK_SENT ：确认窗口到期 → LINK_CONFIRMED；重复 1010 且重发用尽 → RETRY_EXHAUSTED
 */
ScanWaitReplyEvent_t app_scan_run_wait_reply(uint32_t now_tick);

/**
 * @brief 处理 ADC 检测到的频率（1010 回应检测，仅 SCAN_WAIT_REPLY 状态调用）
 * @param f_hz      检测到的频率（Hz）
 * @param amplitude 信号幅度
 * @param now_tick  当前时刻（ms）
 * @param[out] p_pair 确认成功时输出下行频对（f0 < f1），不可为 NULL
 * @return true = 已确认有效频对（模块内已关 ADC、启动解调器并进入 SCAN_ACK_SENT），
 *         false = 尚未确认
 *
 * @note 频对写入 app_msg_freq 权威源和 Flash 备份由调用方（app_node_fsm）负责
 */
bool app_scan_on_freq_detected(uint16_t f_hz,
                               uint16_t amplitude,
                               uint32_t now_tick,
                               app_freq_pair_t *p_pair);

#ifdef __cplusplus
}
#endif

#endif /* APP_SCAN_H */
