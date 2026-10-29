/**
 * @file    app_scan.h
 * @brief   主动扫频模块 - 向下级发送扫频信号并等待下级回应
 *
 * @details
 * 本模块持有 NODE_SCAN 主状态的全部业务逻辑和硬件操作，内部按子阶段推进：
 * - SCAN_PHASE_SWEEP     ：逐个发送 19 个扫频点，850ms 会话到期后自动转下一阶段
 * - SCAN_PHASE_WAIT_REPLY：检测下级的 1010 回应波形，确认频对后启动解调器
 * - SCAN_PHASE_ACK_SENT  ：确认窗口内无重复 1010 则链路建立
 *
 * 子阶段推进完全在模块内部完成，只把"需要主状态转移"的结果以事件形式上报：
 * app_node_fsm 收到 LINKED 转 NODE_LINKED，收到 GIVEUP 转 NODE_SCAN_LISTEN。
 *
 * 使用流程：
 * 1. app_scan_init() 系统启动时调用一次
 * 2. 进入 NODE_SCAN：app_scan_start()（子阶段复位到 SCAN_PHASE_SWEEP）
 * 3. 周期调用 app_scan_run() 推进子阶段
 *    ADC 检测到频率时调用 app_scan_on_freq_detected()（模块内部按子阶段门禁）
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

/* ============================================================================ */
/* 扫频参数（原定义在 app_node_fsm.h，随子状态下沉到本模块）                        */
/* ============================================================================ */

#define SCAN_FREQ_DURATION_MS       (40U)    /*!< 单个频点发送时长（ms） */
#define SCAN_WAIT_REPLY_TIMEOUT_MS  (5000U)  /*!< 等待下级 1010 回应超时（ms） */
#define SCAN_ACK_CONFIRM_TIMEOUT_MS (6000U)  /*!< ACK 确认窗口（ms） */
#define SCAN_ACK_MAX_RETRY          (2U)     /*!< ACK 最大重发次数 */

/**
 * @brief 扫频会话总时长（ms）
 * @note  收发两侧必须一致。监听侧 app_scan_listen.c 目前另有一份同值私有定义，
 *        后续应统一到此处，避免两侧参数漂移。
 */
#define SWEEP_SESSION_TIMEOUT_MS    (850U)

/* 1010 回应检测参数（原 app_node_fsm.h 的 REPLY_* 宏，仅本模块使用） */
#define REPLY_1010_MIN_BIT_COUNT    (8U)   /*!< 1010 最少位数 */
#define REPLY_1010_MIN_TOGGLE_COUNT (6U)   /*!< 1010 最少切换次数 */
#define REPLY_MIN_AMPLITUDE_MARGIN  (50U)  /*!< 最小幅度裕度 */
#define REPLY_FREQ_DIFF_MIN_HZ      (100U) /*!< 最小频率差（Hz） */
#define REPLY_FREQ_TOLERANCE_HZ     (30U)  /*!< 频率容差（Hz） */

/* ============================================================================ */
/* 事件类型                                                                      */
/* ============================================================================ */

/**
 * @brief NODE_SCAN 主状态的子阶段
 * @details 原 NODE_SCAN_WAIT_REPLY 主状态已折叠为 WAIT_REPLY / ACK_SENT 两个子阶段，
 *          子状态定义与子状态数据同处本模块，不再反向依赖 app_node_fsm.h。
 */
typedef enum {
    SCAN_PHASE_SWEEP = 0,   /*!< 逐点发送 19 个扫频点 */
    SCAN_PHASE_WAIT_REPLY,  /*!< 扫频完毕，检测下级 1010 回应（原 SCAN_WAIT_1010） */
    SCAN_PHASE_ACK_SENT,    /*!< ACK 已发送，等待确认窗口到期（原 SCAN_ACK_SENT） */
} scan_phase_t;

/**
 * @brief SCAN 状态事件（只上报需要主状态转移的事件）
 */
typedef enum {
    SCAN_EVENT_NONE = 0,  /*!< 扫频事务进行中，子阶段推进已在模块内完成 */
    SCAN_EVENT_LINKED,    /*!< 下级链路确认完成 → NODE_LINKED */
    SCAN_EVENT_GIVEUP,    /*!< 无回应或重发用尽，下行频对已在模块内作废 → NODE_SCAN_LISTEN */
} ScanEvent_t;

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
void app_scan_enter(uint32_t now_tick);

/**
 * @brief 停止主动扫频会话
 * @details AD9833 进入睡眠，清除活动标志
 */
void app_scan_stop(void);

/**
 * @brief 运行 NODE_SCAN：内部推进子阶段，只上报需要主状态转移的事件
 * @param now_tick 当前时刻（ms）
 * @return SCAN_EVENT_LINKED / SCAN_EVENT_GIVEUP / SCAN_EVENT_NONE
 *
 * @details
 *  SCAN_PHASE_SWEEP：按 SCAN_FREQ_DURATION_MS 逐点切换频率；19 个频点发完后
 *                   AD9833 进入睡眠，但仍等满 850ms 让接收方处理幅度表；
 *                   会话到期后模块内部自动转入 SCAN_PHASE_WAIT_REPLY。
 *  SCAN_PHASE_WAIT_REPLY：超过 SCAN_WAIT_REPLY_TIMEOUT_MS 无回应 → GIVEUP。
 *  SCAN_PHASE_ACK_SENT  ：确认窗口到期 → LINKED；重复 1010 且重发用尽 → GIVEUP。
 */
ScanEvent_t app_scan_run(uint32_t now_tick);

/**
 * @brief 获取当前扫频子阶段
 * @return scan_phase_t 当前子阶段
 */
scan_phase_t app_scan_get_phase(void);

/**
 * @brief 处理 ADC 检测到的频率（1010 回应检测）
 * @param f_hz      检测到的频率（Hz）
 * @param amplitude 信号幅度
 * @param now_tick  当前时刻（ms）
 *
 * @details
 *  子阶段门禁在模块内部完成：仅 SCAN_PHASE_WAIT_REPLY / SCAN_PHASE_ACK_SENT
 *  生效，SCAN_PHASE_SWEEP 期间（本机正在发射）直接忽略，调用方无需查询子阶段。
 *
 *  确认成功后模块内部一次性完成：写下行频对到 app_msg_freq 权威源 →
 *  设置收发方向 → Flash 落盘 → 关 ADC、启动解调器 → 进入 SCAN_PHASE_ACK_SENT。
 *  状态机不再参与任何频点写入与落盘。
 */
void app_scan_on_freq_detected(uint16_t f_hz,
                               uint16_t amplitude,
                               uint32_t now_tick);

/**
 * @brief 通告：下级 FREQ_PAIR 回复已受理、ACK 回复已排入发送队列
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  由 app_frame_handler 在 SCAN_PHASE_ACK_SENT 收到下级 FREQ_PAIR 回复、组装
 *  ACK 回复帧后调用。置位后，app_scan_run() 在 ACK_SENT 阶段等待调制器把 ACK
 *  发完（回 BSW_BFSK_MOD_IDLE）再上报 SCAN_EVENT_LINKED。
 *
 *  为什么不在 frame_handler 里直接转 LINKED：ACK 的回复帧是在处理函数返回后
 *  才由 _send_frames() 发起的，若此时同步转 LINKED，app_link_enter() 会立刻
 *  启动解调，与正在发送的 ACK 抢时序（自干扰/起始乱码）。故把状态转移推迟到
 *  ACK 真正发完之后。
 */
void app_scan_on_peer_reply_accepted(uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* APP_SCAN_H */
