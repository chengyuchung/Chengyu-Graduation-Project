/**
 * @file    app_scan.h
 * @brief   主动扫频模块 - 向下级发送扫频信号并等待下级回应
 *
 * @details
 * 本模块持有 NODE_SCAN 主状态的全部业务逻辑和硬件操作，内部按子阶段推进：
 * - SCAN_PHASE_SWEEP           ：逐个发送 19 个扫频点，850ms 会话到期后自动转下一阶段
 * - SCAN_PHASE_WAIT_REPLY      ：ADC 检测下级的 1010 回应波形，确认频对后转下一阶段
 * - SCAN_PHASE_SEND_ASK_FREQ_PAIR：发 ASK_FREQ_PAIR（先等 1010 收尾，再等发射机回 IDLE）
 * - SCAN_PHASE_WAIT_FREQ_PAIR  ：解调收下级 FREQ_PAIR，收到即 LINKED（三次握手不再回 ACK）
 *
 * 子阶段推进完全在模块内部完成，只把"需要主状态转移"的结果以事件形式上报：
 * app_node_fsm 收到 LINKED 转 NODE_LINKED，收到 GIVEUP 转 NODE_LINKED（恢复默认方向）。
 *
 * 使用流程：
 * 1. app_scan_init() 系统启动时调用一次
 * 2. 进入 NODE_SCAN：app_scan_enter()（子阶段复位到 SCAN_PHASE_SWEEP）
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

/**
 * @brief 等待下级 1010 回应的超时（ms）
 * @note  必须覆盖下级一轮应答及一次重发：静默观察（槽间距 200ms，
 *        最长槽 14 × 200 = 2800）+ 回发 1010 LISTEN_REPLY_DURATION_MS(1000)
 *        + 等 ASK 回复 LISTEN_WAIT_ASK_FREQ_PAIR_TIMEOUT_MS(8000) + 重发 1010(1000)
 *        ≈ 12800ms，取 13000ms 留余量。
 */
#define SCAN_WAIT_REPLY_TIMEOUT_MS  (13000U)

/**
 * @brief 检测到 1010 后等待对端把本轮波形发完的时长（ms）
 * @note  立即回 ASK_FREQ_PAIR 会与对端剩余的 1010 在空中相撞（半双工，
 *        对方此时还没切到接收）故必须延后发送。确认 1010 只需 6 次切换
 *        ≈ 240ms，可能落在对端 LISTEN_REPLY_DURATION_MS(1000) 的任意位置，
 *        因此按对端整个回发时长取值，宁可发晚（对方收包窗口 6000ms 兜底）
 *        也不能发早。
 */
#define SCAN_1010_TAIL_MS           (1000U)

/**
 * @brief 等发射机把 ASK_FREQ_PAIR 发完的兜底时长（ms）
 * @note  握手帧无转义 11 字节 = 88 bit × 40ms ≈ 3540ms，最坏转义 17 字节
 *        = 136 bit × 40ms = 5460ms；按最坏值兜底取 6000ms，防止转义帧
 *        传输未完成就误判卡死。调制器周期任务若未接线，get_state() 永不回
 *        IDLE，没有兜底同样会卡死。
 */
#define SCAN_ASK_TX_DONE_MAX_MS     (6000U)

/**
 * @brief 发出 ASK_FREQ_PAIR 后等待下级 FREQ_PAIR 回复的超时（ms）
 * @note  下级收到 ASK 后立即回帧，帧长约 5.5s（含转义最坏情况），
 *        取 8000ms 覆盖“发送完成 + 对端处理 + 回帧传输”。
 */
#define SCAN_PEER_REPLY_TIMEOUT_MS  (8000U)

/** @brief 握手频对载荷字节数（f0_hz(2) + f1_hz(2)，小端） */
#define SCAN_FREQ_PAIR_PAYLOAD_SIZE (4U)

#define SCAN_ASK_RESEND_MAX_RETRY    (2U)     /*!< ASK_FREQ_PAIR 最大重发次数（三次握手无 ACK） */

/**
 * @brief 扫频会话总时长（ms）
 * @note  收发两侧必须一致。监听侧 app_scan_listen.c 目前另有一份同值私有定义，
 *        后续应统一到此处，避免两侧参数漂移。
 */
#define SWEEP_SESSION_TIMEOUT_MS    (850U)

/* 1010 回应检测参数（原 app_node_fsm.h 的 REPLY_* 宏，仅本模块使用） */
#define REPLY_1010_MIN_TOGGLE_COUNT (6U)   /*!< 1010 最少切换次数（确认 f0?f1 交替） */
#define REPLY_MIN_AMPLITUDE_MARGIN  (50U)  /*!< 最小幅度裕度 */
#define REPLY_FREQ_DIFF_MIN_HZ      (100U) /*!< 最小频率差（Hz） */
#define REPLY_FREQ_TOLERANCE_HZ     (30U)  /*!< 频率容差（Hz） */

/* ============================================================================ */
/* 事件类型                                                                      */
/* ============================================================================ */

/**
 * @brief NODE_SCAN 主状态的子阶段
 * @details 原 NODE_SCAN_WAIT_REPLY 主状态已折叠为 WAIT_REPLY 子阶段，并进一步把
 *          ACK_SENT 拆分为 SEND_ASK_FREQ_PAIR / WAIT_FREQ_PAIR 两步（三次握手，
 *          无 SEND_ACK），子状态定义与子状态数据同处本模块，不再反向依赖 app_node_fsm.h。
 */
typedef enum {
    SCAN_PHASE_SWEEP = 0,            /*!< 逐点发送 19 个扫频点 */
    SCAN_PHASE_WAIT_REPLY,           /*!< 扫频完毕，ADC 检测下级 1010 回应 */
    SCAN_PHASE_SEND_ASK_FREQ_PAIR,   /*!< ② 发 ASK_FREQ_PAIR（先等 1010 收尾，再等发射机回 IDLE） */
    SCAN_PHASE_WAIT_FREQ_PAIR,       /*!< ③ 解调收下级 FREQ_PAIR，收到即 LINKED */
} scan_phase_t;

/**
 * @brief SCAN 状态事件（只上报需要主状态转移的事件）
 */
typedef enum {
    SCAN_EVENT_NONE = 0,  /*!< 扫频事务进行中，子阶段推进已在模块内完成 */
    SCAN_EVENT_LINKED,    /*!< 下级链路确认完成 → NODE_LINKED */
    SCAN_EVENT_GIVEUP,    /*!< 无回应或重发用尽，下行频对已作废、方向已恢复 → NODE_LINKED */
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
 *  SCAN_PHASE_SWEEP          ：按 SCAN_FREQ_DURATION_MS 逐点切换频率；19 个频点发完后
 *                              AD9833 进入睡眠，但仍等满 850ms 让接收方处理幅度表；
 *                              会话到期后模块内部自动转入 SCAN_PHASE_WAIT_REPLY。
 *  SCAN_PHASE_WAIT_REPLY     ：超过 SCAN_WAIT_REPLY_TIMEOUT_MS 无回应 → GIVEUP。
 *  SCAN_PHASE_SEND_ASK_FREQ_PAIR：等 1010 收尾（SCAN_1010_TAIL_MS）→ 发 ASK_FREQ_PAIR
 *                              → 等发射机回 IDLE → 转 WAIT_FREQ_PAIR。
 *  SCAN_PHASE_WAIT_FREQ_PAIR ：解调收下级 FREQ_PAIR；收到即 LINKED；超时按
 *                              SCAN_ASK_RESEND_MAX_RETRY 重发 ASK_FREQ_PAIR（回 SEND_ASK_FREQ_PAIR），
 *                              用尽 → GIVEUP。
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
 *  子阶段门禁在模块内部完成：仅 SCAN_PHASE_WAIT_REPLY 生效，其余阶段
 *  （SWEEP 本机正在发射、后续握手阶段已切到解调器收帧）一律忽略，
 *  调用方无需查询子阶段。
 *
 *  确认成功后模块内部一次性完成：写下行频对到 app_msg_freq 权威源 →
 *  设置收发方向 → 关 ADC → 进入 SCAN_PHASE_SEND_ASK_FREQ_PAIR（先等 1010 收尾，
 *  再由 app_scan_run() 发 ASK_FREQ_PAIR 并启动解调收 FREQ_PAIR）。
 *  Flash 落盘由 app_frame_handler 收到 FREQ_PAIR 后统一执行，本模块不落盘。
 */
void app_scan_on_freq_detected(uint16_t f_hz,
                               uint16_t amplitude,
                               uint32_t now_tick);

/**
 * @brief 通告：下级 FREQ_PAIR 回复已受理，建链完成
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  由 app_frame_handler 在 SCAN_PHASE_WAIT_FREQ_PAIR 收到下级 FREQ_PAIR 回复、
 *  校验频对匹配并落盘后调用。调用后置起建链完成标志，app_scan_run() 在
 *  WAIT_FREQ_PAIR 阶段检测到该标志后停解调并上报 SCAN_EVENT_LINKED。
 *  （三次握手：扫频方收到 FREQ_PAIR 后不再回 ACK，直接完成建链。）
 */
void app_scan_on_freq_pair_accepted(uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* APP_SCAN_H */
