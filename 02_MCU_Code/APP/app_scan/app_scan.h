/**
 * @file    app_scan.h
 * @brief   主动扫频模块 - 向下级发送扫频信号并等待下级回应
 *
 * @details
 * 本模块持有 NODE_SCAN 主状态的全部业务逻辑和硬件操作，内部按子阶段推进：
 * - SCAN_PHASE_SWEEP           ：逐个发送 COUNT 个扫频点，会话到期后自动转下一阶段
 * - SCAN_PHASE_WAIT_1010      ：ADC 检测下级的 1010 回应波形，确认频对后转下一阶段
 * - SCAN_PHASE_SEND_ASK_FREQ_PAIR：发 ASK_FREQ_PAIR（先等 1010 收尾，再等发射机回 IDLE）
 * - SCAN_PHASE_WAIT_ASK_FREQ_PAIR  ：解调收下级 FREQ_PAIR，收到即 LINKED；超时计入
 *                                    小循环失败（无帧级重发）
 *
 * 超时总控（无帧级重发，靠回退检查点重同步）：
 * - 小循环 = 一个 SCAN_WAIT_1010_TIMEOUT_MS 等 1010 窗口；1010 检测到后握手段
 *   独立计时，不受该窗口约束
 * - 小循环失败（等 1010 超时 / 握手收包超时）→ 重开下一个小循环
 * - SCAN_MAX_SMALL_LOOPS 次小循环用尽 → GIVEUP（回 NODE_LINKED + 上报 LINK_FAIL，不自动重扫）
 *
 * 子阶段推进完全在模块内部完成，只把"需要主状态转移"的结果以事件形式上报：
 * app_node_fsm 收到 LINKED 转 NODE_LINKED（上报 LINK_RESTORE），收到 GIVEUP 转
 * NODE_LINKED（恢复默认方向、上报 LINK_FAIL）。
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
#include "app_msg_freq.h"    /* app_freq_pair_t + APP_MSG_FREQ_*（含比特周期） */
#include "bsw_node_id.h"     /* BSW_NODE_ADDR_UNDERGROUND / BSW_NODE_REPLY_STEP_MS（等 1010 窗口推导） */

/* ============================================================================ */
/* 扫频参数（原定义在 app_node_fsm.h，随子状态下沉到本模块）                        */
/* ============================================================================ */

#define SCAN_FREQ_DURATION_MS       (MCAL_SYS_CFG_SWEEP_DWELL_MS)   /*!< 单个频点发送时长（ms）= 扫频驻留 DWELL_BITS×BIT（当前 400ms）；驻留 2 比特使监听侧 400ms 分析窗分辨率 2.5Hz < 10Hz 步进，分辨相邻频点 */

/**
 * @brief 最坏节点时隙（ms）向上取整整秒：49×BSW_NODE_REPLY_STEP_MS=24500 → 25000
 * @note  随扫频范围挂钩（节点数×回应步进），改范围自动跟随。
 */
#define SCAN_WORST_SLOT_MS  (((BSW_NODE_ADDR_UNDERGROUND * BSW_NODE_REPLY_STEP_MS + 999U) / 1000U) * 1000U)

/**
 * @brief 小循环总控超时（ms）：WAIT_1010 阶段等下级 1010 信标的窗口
 * @note  6 项最坏值之和，逐项向上取整整秒（全部随扫频范围挂钩）：
 *        ① 扫频时差 ceil(会话)=SCAN_1010_WAVE_MS  ② 最坏时隙 SCAN_WORST_SLOT_MS
 *        ③ 1010 波形持续 SCAN_1010_WAVE_MS        ④ 等 1010 及冷却结束 SCAN_1010_TAIL_MS
 *        ⑤ 我方回复帧 SCAN_HANDSHAKE_FRAME_MS     ⑥ 对方回复帧 SCAN_HANDSHAKE_FRAME_MS
 *        （当前 4000 + 25000 + 4000 + 4060 + 13000 + 13000 = 63060ms）。
 *        ①扫频时差向上取整恰等于 SCAN_1010_WAVE_MS（其定义即 ceil(SWEEP_SESSION)）。
 *        本计时器只在 WAIT_1010 阶段生效：1010 一旦检测到即转入握手段，
 *        握手用自己的预算（见 SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS），不受本窗口
 *        约束，因此晚到的 1010 也能跑完一次完整握手，不会被总计时腰斩。
 */
#define SCAN_WAIT_1010_TIMEOUT_MS  (SCAN_1010_WAVE_MS + \
                                    SCAN_WORST_SLOT_MS + \
                                    SCAN_1010_WAVE_MS + \
                                    SCAN_1010_TAIL_MS + \
                                    SCAN_HANDSHAKE_FRAME_MS + \
                                    SCAN_HANDSHAKE_FRAME_MS)

/**
 * @brief 握手预算（ms）：检测到 1010 后握手段的独立总计时（两个时间锚点之一）
 * @note  1010 检测到即重新起算（相当于减去了前面的会话差值 + 槽等待 + 1010 波形），
 *        与监听方 LISTEN_HANDSHAKE_TOTAL_TIMEOUT_MS 对称同值
 *        （TAIL + 2×帧时长 = 4060 + 13000 + 13000 = 30060ms）。
 *        本预算覆盖握手剩余三段：等 1010 收尾(SCAN_1010_TAIL_MS) + 发 ASK(SCAN_HANDSHAKE_FRAME_MS)
 *        + 收 FREQ_PAIR(SCAN_HANDSHAKE_FRAME_MS，见 SCAN_WAITE_ASK_FREQ_PAIR_TIMEOUT_MS)。
 *        实现上由三段截止时刻分担（收尾/发完/收包），本宏是文档化的总预算。
 */
#define SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS (SCAN_1010_TAIL_MS + \
                                         SCAN_TX_ASK_FREQ_PAIR_DONE_MAX_MS + \
                                         SCAN_WAITE_ASK_FREQ_PAIR_TIMEOUT_MS)

/** @brief 每次扫频会话允许的小循环次数（每次小循环 = 一个 WAIT_1010 窗口），用尽 → GIVEUP */
#define SCAN_MAX_SMALL_LOOPS       (2U)

/**
 * @brief 1010 波形持续时间（ms）= 扫频会话时长向上取整到整秒
 * @note  约束：1010 波形持续时间 ≥ 扫频会话时长 SWEEP_SESSION_TIMEOUT_MS。
 *        向上取整到整秒（非四舍五入）：当前会话 3800ms → 4000ms。
 *        会话时长 = (COUNT×DWELL_BITS+1)×BIT 全部源自 mcal_syscfg.h，
 *        故改扫频范围时本值自动跟随，无需回头手工改时序。
 *        收发两侧共用本值：监听方有效 1010 时长 LISTEN_REPLY_1010_MS 取它；
 *        扫描方等待尾窗 SCAN_1010_TAIL_MS 在此基础上另加对端 PA 冷却时间。
 */
#define SCAN_1010_WAVE_MS           (((SWEEP_SESSION_TIMEOUT_MS + 999U) / 1000U) * 1000U)

/**
 * @brief 检测到 1010 后等待对端波形及末载波冷却结束的时长（ms）
 * @note  立即回 ASK_FREQ_PAIR 会与对端剩余的 1010 在空中相撞（半双工，
 *        对方此时还没切到接收）故必须延后发送。确认 1010 可能落在对端
 *        回发波形的任意位置，因此覆盖完整 SCAN_1010_WAVE_MS；对端随后还会
 *        保持最后载波 MCAL_SYS_CFG_PA_COOLDOWN_MS 才开接收，尾窗须同时覆盖
 *        这两段（当前 4000 + 60 = 4060ms），宁可发晚也不能发早。
 */
#define SCAN_1010_TAIL_MS           (SCAN_1010_WAVE_MS + MCAL_SYS_CFG_PA_COOLDOWN_MS)

/**
 * @brief 握手帧（ASK_FREQ_PAIR）线缆时长（ms）= 最坏线缆位数 × 比特周期，向上取整整秒
 * @note  去载荷后帧 = HEAD+DST+SRC+TYPE_INFO(4字节,不转义) + CRC16(2字节,转义后2~4字节)。
 *        名义6字节=48bit；CRC两字节都转义时最坏8字节=64bit。按最坏64bit兜底，
 *        任何转义帧都不会在发完前被误判超时。当前 64×200ms=12800ms → 13000ms。
 *        挂钩 APP_MSG_FREQ_BIT_PERIOD_MS（→MCAL_SYS_CFG_BIT_PERIOD_MS），改比特周期自动跟随。
 *        收发两侧共用：扫描方发ASK兜底/收回复窗口、监听方发回复兜底均取它。
 */
#define SCAN_HANDSHAKE_FRAME_MS  (((64U * APP_MSG_FREQ_BIT_PERIOD_MS + 999U) / 1000U) * 1000U)

/**
 * @brief 等发射机把 ASK_FREQ_PAIR 发完的兜底时长（ms）= 握手帧线缆时长
 * @note  取 SCAN_HANDSHAKE_FRAME_MS（最坏 64bit 向上取整整秒，当前 13000ms），
 *        防止转义帧传输未完成就误判卡死。调制器周期任务若未接线，
 *        get_state() 永不回 IDLE，没有兜底同样会卡死。
 */
#define SCAN_TX_ASK_FREQ_PAIR_DONE_MAX_MS     (SCAN_HANDSHAKE_FRAME_MS)

/**
 * @brief 发出 ASK_FREQ_PAIR 后等待下级 FREQ_PAIR 回复的收包窗口（ms）
 * @note  这是第二个时间锚点（发完 ASK 后重新起算），取 SCAN_HANDSHAKE_FRAME_MS
 *        （当前 13000ms）：覆盖对端收包处理 + 回帧空中时长（最坏 64bit）+ 余量，
 *        与握手预算自洽（TAIL + 2×帧时长）。
 *        该值仅用作收包窗口截止时刻；解调器已无超时参数，只由 stop() 关闭。
 */
#define SCAN_WAITE_ASK_FREQ_PAIR_TIMEOUT_MS  (SCAN_HANDSHAKE_FRAME_MS)

/** @brief 握手频对载荷字节数：无载荷（半周期法用扫频确认频点解调，解出合法帧即频点正确） */
#define SCAN_FREQ_PAIR_PAYLOAD_SIZE (0U)

/**
 * @brief 扫频会话总时长（ms）= (COUNT×DWELL_BITS+1) × 比特周期（当前 (9×2+1)×200 = 3800ms）
 * @note  收发两侧必须一致：监听侧 app_scan_listen.c 直接引用本宏（已无私有副本）。
 *        COUNT 个频点各驻留 SWEEP_DWELL_MS（DWELL_BITS×BIT），末频点后保留 1 个
 *        比特周期尾窗供接收方处理幅度表并覆盖 PA 冷却；下方编译期断言保证尾窗不短于冷却时间。
 */
#define SWEEP_SESSION_TIMEOUT_MS    ((APP_MSG_FREQ_COUNT * MCAL_SYS_CFG_SWEEP_DWELL_BITS + 1U) * APP_MSG_FREQ_BIT_PERIOD_MS)

#if ((SWEEP_SESSION_TIMEOUT_MS - (APP_MSG_FREQ_COUNT * SCAN_FREQ_DURATION_MS)) < MCAL_SYS_CFG_PA_COOLDOWN_MS)
#error "APP_SCAN: sweep tail must cover PA cooldown"
#endif

/* 1010 回应检测参数（原 app_node_fsm.h 的 REPLY_* 宏，仅本模块使用） */
#define REPLY_1010_MIN_TOGGLE_COUNT (6U)   /*!< 1010 最少切换次数（确认 f0/f1 交替） */
#define REPLY_MIN_AMPLITUDE_MARGIN  (50U)  /*!< 最小幅度裕度 */
#define REPLY_FREQ_DIFF_MIN_DHZ     (APP_MSG_FREQ_STEP * 2U) /*!< 最小频率差（0.1Hz 单位）：2 步 = 20Hz，须 ≤ 表跨度（当前 80Hz） */
#define REPLY_FREQ_TOLERANCE_DHZ    (APP_MSG_FREQ_TOLERANCE)  /*!< 频率容差（0.1Hz 单位）：±5Hz */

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
    SCAN_PHASE_SWEEP = 0,            /*!< 逐点发送 COUNT 个扫频点 */
    SCAN_PHASE_WAIT_1010,           /*!< 扫频完毕，ADC 检测下级 1010 回应 */
    SCAN_PHASE_SEND_ASK_FREQ_PAIR,   /*!< ② 发 ASK_FREQ_PAIR（先等 1010 收尾，再等发射机回 IDLE） */
    SCAN_PHASE_WAIT_ASK_FREQ_PAIR,       /*!< ③ 解调收下级 FREQ_PAIR，收到即 LINKED */
} scan_phase_t;

/**
 * @brief SCAN 状态事件（只上报需要主状态转移的事件）
 */
typedef enum {
    SCAN_EVENT_NONE = 0,  /*!< 扫频事务进行中，子阶段推进已在模块内完成 */
    SCAN_EVENT_LINKED,    /*!< 下级链路确认完成 → NODE_LINKED */
    SCAN_EVENT_GIVEUP,    /*!< 小循环全部用尽仍未建链，下行频对已作废、方向已恢复 → NODE_LINKED（上报 LINK_FAIL） */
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
 * @brief 启动主动扫频会话（SCAN 状态外部入口）
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  1. 复位重试预算：小循环计数清零，本会话重新获得完整的
 *     SCAN_MAX_SMALL_LOOPS 次小循环（不自动重扫，无大循环）
 *  2. 禁用 ADC、停止输入捕获（发送模式不需要接收）
 *  3. 开启 PA 并预热，以首个频点实际输出时刻作为有效扫频会话起点
 *  4. DAC 保持休眠并装载第一个频点，预热结束后再选择并唤醒输出
 *  5. LED 显示扫频状态
 */
void app_scan_enter(uint32_t now_tick);

/**
 * @brief 停止主动扫频会话
 * @details DAC 进入睡眠，清除活动标志
 */
void app_scan_stop(void);

/**
 * @brief 运行 NODE_SCAN：内部推进子阶段，只上报需要主状态转移的事件
 * @param now_tick 当前时刻（ms）
 * @return SCAN_EVENT_LINKED / SCAN_EVENT_GIVEUP / SCAN_EVENT_NONE
 *
 * @details
 *  SCAN_PHASE_SWEEP          ：PA 预热后按 SCAN_FREQ_DURATION_MS 逐点切换频率；COUNT 个频点发完后
 *                              DAC 进入睡眠，但仍等满会话尾窗让接收方处理幅度表并覆盖 PA 冷却；
 *                              会话到期后模块内部自动转入 SCAN_PHASE_WAIT_1010。
 *  SCAN_PHASE_WAIT_1010     ：小循环窗口内无 1010 → 小循环失败计数：
 *                              未用尽重开窗口继续等，用尽 → GIVEUP（不自动重扫）。
 *  SCAN_PHASE_SEND_ASK_FREQ_PAIR：等 1010 收尾（SCAN_1010_TAIL_MS）→ 发 ASK_FREQ_PAIR
 *                              → 等发射机回 IDLE → 转 WAIT_FREQ_PAIR。
 *  SCAN_PHASE_WAIT_ASK_FREQ_PAIR ：解调收下级 FREQ_PAIR；收到即 LINKED；
 *                              SCAN_WAITE_ASK_FREQ_PAIR_TIMEOUT_MS(=SCAN_HANDSHAKE_FRAME_MS) 收包窗口
 *                              超时不做帧级重发，按小循环失败处理（回 WAIT_1010）。
 */
ScanEvent_t app_scan_run(uint32_t now_tick);

/**
 * @brief 获取当前扫频子阶段
 * @return scan_phase_t 当前子阶段
 */
scan_phase_t app_scan_get_phase(void);

/**
 * @brief 处理 ADC 检测到的频率（1010 回应检测）
 * @param f_dhz     检测到的频率（0.1Hz 单位）
 * @param amplitude 信号幅度
 * @param now_tick  当前时刻（ms）
 *
 * @details
 *  子阶段门禁在模块内部完成：仅 SCAN_PHASE_WAIT_1010 生效，其余阶段
 *  （SWEEP 本机正在发射、后续握手阶段已切到解调器收帧）一律忽略，
 *  调用方无需查询子阶段。
 *
 *  确认成功后模块内部一次性完成：写下行频对到 app_msg_freq 权威源 →
 *  设置收发方向 → 关 ADC → 进入 SCAN_PHASE_SEND_ASK_FREQ_PAIR（先等 1010 收尾，
 *  再由 app_scan_run() 发 ASK_FREQ_PAIR 并启动解调收 FREQ_PAIR）。
 *  Flash 落盘由 app_frame_handler 收到 FREQ_PAIR 后统一执行，本模块不落盘。
 */
void app_scan_on_freq_detected(uint16_t f_dhz,
                               uint16_t amplitude,
                               uint32_t now_tick);

/**
 * @brief 通告：下级 FREQ_PAIR 回复已受理，建链完成
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  由 app_frame_handler 在 SCAN_PHASE_WAIT_ASK_FREQ_PAIR 收到下级 FREQ_PAIR 回复、
 *  校验频对匹配并落盘后调用。调用后置起建链完成标志，app_scan_run() 在
 *  WAIT_FREQ_PAIR 阶段检测到该标志后停解调并上报 SCAN_EVENT_LINKED。
 *  （三次握手：扫频方收到 FREQ_PAIR 后不再回 ACK，直接完成建链。）
 */
void app_scan_on_freq_pair_accepted(uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* APP_SCAN_H */
