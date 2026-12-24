/**
 * @file    app_scan_listen.h
 * @brief   扫频监听模块 - 被动接收上级扫频信号
 * 
 * @details
 * 功能：
 * - NODE_SCAN_LISTEN 主状态的完整业务封装（五阶段子状态机）
 * - LISTEN_PHASE_SELECT_FREQ           ：监听上级扫频、累积幅度表、会话到期决选频对
 * - LISTEN_PHASE_QUIET_OBSERVE   ：静默观察，等待自己的时隙（监测总线避让他人）
 * - LISTEN_PHASE_REPLY_1010      ：在决选频对上回发 1010 波形
 * - LISTEN_PHASE_WAIT_ASK_FREQ_PAIR：等待上级 ASK_FREQ_PAIR 确认，校验频对后回复
 * - LISTEN_PHASE_SEND_ASK_FREQ_PAIR  ：回传 FREQ_PAIR，等发完 → LINKED（三次握手无 WAIT_ACK）
 * 
 * 架构说明：
 * - 原 NODE_PRE_LINKED 主状态已折叠为本模块的子阶段
 * - 子阶段推进、上行频点写入（app_msg_freq）、失败回退（clear_uplink + 退回
 *   SWEEP）全部内部完成，app_node_fsm 只消费 SCAN_LISTEN_EVENT_LINKED
 * 
 * 模块职责：
 * 1. 管理扫频监听过程（启动/停止/超时/幅度表/决选）
 * 2. 驱动握手子状态机（避让 → 回发 → 等频对 → 回频对 → 上报 LINKED）
 * 
 * 初始化：
 * - app_scan_listen_init() 在系统启动时调用
 * 
 * 使用流程：
 * 1. app_scan_listen_init() 初始化模块
 * 2. 进入 NODE_SCAN_LISTEN 时调用 app_scan_listen_enter()（子阶段复位到 SWEEP）
 * 3. ADC 检测到频率时调用 app_scan_listen_on_freq_detected()（仅 SWEEP 阶段累积）
 * 4. 周期调用 app_scan_listen_run() 驱动子状态机
 * 5. 退出状态时调用 app_scan_listen_stop()
 */

#ifndef APP_SCAN_LISTEN_H
#define APP_SCAN_LISTEN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#include "app_msg_freq.h"   /* APP_MSG_FREQ_BIT_PERIOD_MS / APP_MSG_FREQ_STEP（时间宏推导基准） */
#include "bsw_node_id.h"    /* BSW_NODE_ADDR_UNDERGROUND / BSW_NODE_REPLY_STEP_MS（静默观察上限推导） */
#include "app_scan.h"       /* SCAN_1010_WAVE_MS / SWEEP_SESSION_TIMEOUT_MS（1010 波形时长共享推导） */

/* 子状态定义与数据同处本模块，不再反向依赖 app_node_fsm.h（打破循环 include） */

/* ============================================================================ */
/* 握手参数（原 app_node_fsm.h 的 PRE_* 宏，随子状态下沉到本模块）                 */
/* ============================================================================ */

#define LISTEN_QUIET_OBSERVE_MAX_MS   ((BSW_NODE_ADDR_UNDERGROUND * BSW_NODE_REPLY_STEP_MS) + (10U * APP_MSG_FREQ_BIT_PERIOD_MS)) /* 静默观察最大时长（ms）= 最大槽偏移(49×BSW_NODE_REPLY_STEP_MS=24500ms，步长500ms) + 10×BIT 余量，当前 26500ms */
#define LISTEN_REPLY_1010_MS      (SCAN_1010_WAVE_MS) /* 有效 1010 波形时长（ms），当前 4000ms；不含 PA 预热及末载波冷却 */

/**
 * @brief 握手总控超时（ms）：每次 1010 及冷却结束起算的建链总预算 = SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS（当前 30060ms）
 * @note  推导（与扫频方总窗口对齐）：本预算直接取扫频方握手预算
 *        SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS（TAIL + 2×帧时长 = 4060 + 13000 + 13000），
 *        两侧对称同值，均随扫频范围/比特周期自动推导。
 *        到期未建链 → 直接重发 1010（跳过静默观察，1010 及冷却结束重新起算本预算）；
 *        重发用尽（LISTEN_RESEND_1010_MAX_RETRY，首次 + 1 重发 = 共 2 次尝试）→ _reset_to_sweep() 放弃。
 */
#define LISTEN_HANDSHAKE_TOTAL_TIMEOUT_MS (SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS)

/** @brief 握手总控超时后重发 1010 的最大次数（1 次重发 + 首次 = 共 2 次 1010） */
#define LISTEN_RESEND_1010_MAX_RETRY  (1U)

/**
 * @brief 回传 FREQ_PAIR 后，等调制器回到 IDLE 的兜底时限（ms）= SCAN_HANDSHAKE_FRAME_MS（当前 13000ms）
 * @details 取握手帧线缆时长 SCAN_HANDSHAKE_FRAME_MS（去载荷后名义 6 字节=48bit，
 *          CRC 两字节都转义时最坏 8 字节=64bit，向上取整整秒）。
 *          为什么需要兜底：调制器状态机靠 bsw_bfsk_mod_run() 推进，若周期任务
 *          尚未接线，get_state() 永远不会回 IDLE，没兜底握手会卡死在这里。
 */
#define LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS (SCAN_HANDSHAKE_FRAME_MS)

/**
 * @brief NODE_SCAN_LISTEN 子阶段
 * @details 原 pre_linked_phase_t（PRE_QUIET_OBSERVE/SELF_REPLY/WAIT_ACK）
 *          折叠进本模块后新增 SWEEP 阶段（原 SCAN_LISTEN 主逻辑）；
 *          三次握手精简后 WAIT_ACK 由 SEND_ASK_FREQ_PAIR 替代（回传频对、发完即 LINKED）。
 *          命名沿用历史：SEND_ASK_FREQ_PAIR 阶段实际发送的是 FREQ_PAIR 回复帧（非 ASK）
 */
typedef enum {
    LISTEN_PHASE_SELECT_FREQ = 0,           /*!< 监听上级扫频、累积幅度表、决选频对 */
    LISTEN_PHASE_QUIET_OBSERVE,       /*!< 静默观察，等待自己的时隙 */
    LISTEN_PHASE_REPLY_1010,          /*!< 回发频对 1010 波形 */
    LISTEN_PHASE_WAIT_ASK_FREQ_PAIR,  /*!< ② 等上级 ASK_FREQ_PAIR 频对校验帧 */
    LISTEN_PHASE_SEND_ASK_FREQ_PAIR,      /*!< ③ 回传 FREQ_PAIR，等发完 → LINKED */
} listen_phase_t;

/* ============================================================================ */
/* 公开常量                                                                      */
/* ============================================================================ */

// /**
//  * @brief 频对最小间隔（0.1Hz 单位）
//  * @details 两个频点之间至少相距 2 步（20Hz）才能有效区分
//  */
// #define APP_SCAN_LISTEN_MIN_FREQ_GAP_DHZ  (APP_MSG_FREQ_STEP * 2U)

/* ============================================================================ */
/* 公开 API 声明                                                                */
/* ============================================================================ */

/**
 * @brief 初始化扫频监听模块
 * @details 必须在使用前调用一次
 */
void app_scan_listen_init(void);

/**
 * @brief 启动扫频监听会话
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  进入 SCAN_LISTEN 状态时调用，完成以下初始化：
 *  1. 清空幅度表和计时器
 *  2. 启用 ADC 环形缓冲（接收信号）
 *  3. 停止定时器输入捕获（监听模式不需要解调）
 *  4. 设置 LED 显示为"监听状态"
 */
void app_scan_listen_enter(uint32_t now_tick);

/**
 * @brief 停止扫频监听会话
 * 
 * @details
 *  退出 SCAN_LISTEN 状态时调用，完成以下清理：
 *  1. 禁用 ADC 环形缓冲
 *  2. 重置监听状态标志
 */
void app_scan_listen_stop(void);

/* ============================================================================ */
/* 子阶段查询（只读）                                                             */
/* ============================================================================ */

/**
 * @brief 获取当前子阶段
 * @details 供 app_frame_handler 帧过滤：WAIT_ASK_FREQ_PAIR 阶段接收上级的
 *          ASK_FREQ_PAIR。子阶段推进全部在本模块内部完成，外部只读
 */
listen_phase_t app_scan_listen_get_phase(void);

/* ============================================================================ */
/* SCAN_LISTEN 事件类型                                                          */
/* ============================================================================ */

/**
 * @brief SCAN_LISTEN 状态事件
 * @details 只上报"需要主状态转移"的事件：子阶段推进、避让/重发用尽/发送失败的
 *          回退（clear_uplink + 退回 SWEEP）全部在模块内部消化
 */
typedef enum {
    SCAN_LISTEN_EVENT_NONE = 0, /*!< 继续推进当前子阶段 */
    SCAN_LISTEN_EVENT_LINKED,   /*!< 收到上级确认帧（解调成功即频点正确）→ NODE_LINKED */
} ScanListenEvent_t;

/* 五个子阶段驱动函数（quiet_observe / self_reply / wait_ask_freq_pair / send_freq_pair）
 * 已降为 app_scan_listen.c 内部 static，由 app_scan_listen_run() 按子阶段分派 */

/* ============================================================================ */
/* SCAN_LISTEN 状态运行接口                                                     */
/* ============================================================================ */

/**
 * @brief 运行 NODE_SCAN_LISTEN 子状态机（五阶段分派）
 * @param now_tick 当前时刻（ms）
 * @return 事件类型（唯一对外事件为 SCAN_LISTEN_EVENT_LINKED）
 * 
 * @details
 *  SWEEP             : 首次命中起会话（SWEEP_SESSION_TIMEOUT_MS）到期后决选频对，成功则写入上行频点
 *                      与方向并转 QUIET_OBSERVE，失败则复位重新监听
 *  QUIET_OBSERVE     : 周期监测总线避让；时隙到期配置发射机转 SELF_REPLY
 *  SELF_REPLY        : PA 预热后回发 1010 波形 LISTEN_REPLY_1010_MS，保持末载波冷却
 *                      MCAL_SYS_CFG_PA_COOLDOWN_MS，再启动解调器转 WAIT_ASK_FREQ_PAIR
 *  WAIT_ASK_FREQ_PAIR: 校验频对回复 FREQ_PAIR 发完后转 SEND_FREQ_PAIR；
 *                      总控超时（1010 及冷却结束起 SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS）直接重发 1010，用尽放弃
 *  SEND_FREQ_PAIR   : 等 FREQ_PAIR 发完（调制器回 IDLE）→ LINKED；兜底到期未发完 → 放弃退回 SWEEP
 */
ScanListenEvent_t app_scan_listen_run(uint32_t now_tick);

/**
 * @brief 处理扫频检测事件（SCAN_LISTEN 状态专用）
 * @param f_dhz 检测到的频率（0.1Hz 单位）
 * @param amplitude 信号幅度
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  1. 验证频率在扫频表内（±5Hz 容差，APP_MSG_FREQ_TOLERANCE = 50 个 0.1Hz）
 *  2. 更新幅度表
 *  3. 首次命中启动扫频会话倒计时（SWEEP_SESSION_TIMEOUT_MS）
 */
void app_scan_listen_on_freq_detected(uint16_t f_dhz, uint16_t amplitude, uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* APP_SCAN_LISTEN_H */
