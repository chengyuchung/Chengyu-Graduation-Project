/**
 * @file    app_scan_listen.h
 * @brief   扫频监听模块 - 被动接收上级扫频信号
 * 
 * @details
 * 功能：
 * - NODE_SCAN_LISTEN 主状态的完整业务封装（四阶段子状态机）
 * - LISTEN_PHASE_SWEEP        ：监听上级扫频、累积幅度表、850ms 会话到期决选频对
 * - LISTEN_PHASE_QUIET_OBSERVE：静默观察，等待自己的时隙（监测总线避让他人）
 * - LISTEN_PHASE_SELF_REPLY   ：在决选频对上回发 1010 波形
 * - LISTEN_PHASE_WAIT_ACK     ：等待上级 ASK_FREQ_PAIR 确认，校验频对后回复
 * 
 * 架构说明：
 * - 原 NODE_PRE_LINKED 主状态已折叠为本模块的子阶段
 * - 子阶段推进、上行频点写入（app_msg_freq）、失败回退（clear_uplink + 退回
 *   SWEEP）全部内部完成，app_node_fsm 只消费 SCAN_LISTEN_EVENT_LINKED
 * 
 * 模块职责：
 * 1. 管理扫频监听过程（启动/停止/超时/幅度表/决选）
 * 2. 驱动握手子状态机（避让 → 回发 → 等确认 → 上报 LINKED）
 * 
 * 初始化：
 * - app_scan_listen_init() 在系统启动时调用
 * 
 * 使用流程：
 * 1. app_scan_listen_init() 初始化模块
 * 2. 进入 NODE_SCAN_LISTEN 时调用 app_scan_listen_start()（子阶段复位到 SWEEP）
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

/* 子状态定义与数据同处本模块，不再反向依赖 app_node_fsm.h（打破循环 include） */

/* ============================================================================ */
/* 握手参数（原 app_node_fsm.h 的 PRE_* 宏，随子状态下沉到本模块）                 */
/* ============================================================================ */

#define LISTEN_QUIET_OBSERVE_MAX_MS   (4000U) /* 静默观察最大时长（ms） */
#define LISTEN_REPLY_DURATION_MS      (1000U) /* 回应发送时长（ms） */
#define LISTEN_ACK_TIMEOUT_MS         (5000U) /* 等待上级确认的解调超时（ms） */
#define LISTEN_ACK_MAX_RETRY          (1U)    /* 确认超时后的最大重发次数 */

/**
 * @brief 握手回复帧发出后，等调制器回到 IDLE 的兜底时限（ms）
 * @details 11 字节帧 = 88bit × 40ms ≈ 3520ms，加预热/冷却余量取整 4000ms。
 *          为什么需要兜底：调制器状态机靠 bsw_bfsk_mod_run() 推进，若周期任务
 *          尚未接线，get_state() 永远不会回 IDLE，没兜底握手会卡死在这里。
 */
#define LISTEN_WAIT_ACK_TX_DONE_MAX_MS (4000U)

/**
 * @brief NODE_SCAN_LISTEN 子阶段
 * @details 原 pre_linked_phase_t（PRE_QUIET_OBSERVE/SELF_REPLY/WAIT_ACK）
 *          折叠进本模块后新增 SWEEP 阶段（原 SCAN_LISTEN 主逻辑）
 */
typedef enum {
    LISTEN_PHASE_SWEEP = 0,      /*!< 监听上级扫频、累积幅度表、决选频对 */
    LISTEN_PHASE_QUIET_OBSERVE,  /*!< 静默观察，等待自己的时隙 */
    LISTEN_PHASE_SELF_REPLY,     /*!< 回发频对 1010 波形 */
    LISTEN_PHASE_WAIT_ACK,       /*!< 等待上级确认（ASK_FREQ_PAIR 频对校验） */
} listen_phase_t;

/* ============================================================================ */
/* 公开常量                                                                      */
/* ============================================================================ */

/**
 * @brief 频对最小间隔（Hz）
 * @details 两个频点之间至少相距 150Hz 才能有效区分
 */
#define APP_SCAN_LISTEN_MIN_FREQ_GAP_HZ  (150U)

/**
 * @brief 有效信号幅度门限
 * @details 扫频监听时，只有幅值超过此门限的频点才被认为是有效信号
 */
#define APP_SCAN_LISTEN_AMP_VALID_THRESHOLD  (100U)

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
void app_scan_listen_start(uint32_t now_tick);

/**
 * @brief 停止扫频监听会话
 * 
 * @details
 *  退出 SCAN_LISTEN 状态时调用，完成以下清理：
 *  1. 禁用 ADC 环形缓冲
 *  2. 重置监听状态标志
 */
void app_scan_listen_stop(void);

/**
 * @brief 获取有效频点数（幅值超过门限的频点数）
 * @return 有效频点数
 * 
 * @details
 *  统计所有幅值超过 APP_NODE_FSM_SWEEP_AMP_VALID_THRESHOLD 的频点
 *  用于判断扫频监听是否检测到足够的信号
 */
uint8_t app_scan_listen_get_valid_freq_count(void);

/**
 * @brief 更新幅度表（保留各频点的最大幅值）
 * @param idx 频点索引（0~18）
 * @param amplitude 当前检测到的幅度
 * 
 * @details
 *  用于在扫频过程中累积各频点的信号强度
 *  调用者应先通过 app_msg_freq_to_index() 将检测频率转换为索引
 */
void app_scan_listen_update_amp_table(uint8_t idx, uint16_t amplitude);

/**
 * @brief 频对决选算法
 * @param[out] p_out_f0 选出的低频点（输出）
 * @param[out] p_out_f1 选出的高频点（输出）
 * @return 0 = 成功选出频对，-1 = 有效频点不足，-2 = 找不到满足间距的频对
 * 
 * @details
 *  根据扫频监听过程中累积的幅度表，选择最佳频对
 *  算法步骤：
 *  1. 找出幅值最大的频点
 *  2. 计算强度门限 = max_amp * 70%
 *  3. 筛选超过门限的频点
 *  4. 在强频点中找幅值最接近的两个，且满足最小间隔要求（≥150Hz）
 *
 * @note
 *  命名契约（跨模块，勿改）：
 *  - *p_out_f0 恒为低频点，对应 bit=0；*p_out_f1 恒为高频点，对应 bit=1
 *  - 与 bsw_bfsk_mod_send() / bsw_bfsk_demod_start() 的 (f0_hz, f1_hz) 语义一致
 *  - 幅值大小只影响"选中哪一对"，绝不影响 f0/f1 的先后
 *  - 故返回值恒满足 *p_out_f0 < *p_out_f1，调用方可据此断言
 */
int32_t app_scan_listen_select_freq_pair(uint16_t *p_out_f0, uint16_t *p_out_f1);

/* ============================================================================ */
/* 子阶段查询（只读）                                                             */
/* ============================================================================ */

/**
 * @brief 获取当前子阶段
 * @details 供 app_frame_handler 帧过滤：仅 SWEEP / WAIT_ACK 阶段接收上级的
 *          ASK_FREQ_PAIR。子阶段推进全部在本模块内部完成，外部只读
 */
listen_phase_t app_scan_listen_get_phase(void);

/* ============================================================================ */
/* SCAN_LISTEN 事件类型                                                          */
/* ============================================================================ */

/**
 * @brief SCAN_LISTEN 状态事件
 * @details 只上报"需要主状态转移"的事件：子阶段推进、避让/重发用尽的
 *          回退（clear_uplink + 退回 SWEEP）全部在模块内部消化
 */
typedef enum {
    SCAN_LISTEN_EVENT_NONE = 0, /*!< 继续推进当前子阶段 */
    SCAN_LISTEN_EVENT_LINKED,   /*!< 收到上级确认且频对匹配 → NODE_LINKED */
} ScanListenEvent_t;

/* 三个子阶段驱动函数（quiet_observe / self_reply / wait_ack）已降为
 * app_scan_listen.c 内部 static，由 app_scan_listen_run() 按子阶段分派 */

/* ============================================================================ */
/* SCAN_LISTEN 状态运行接口                                                     */
/* ============================================================================ */

/**
 * @brief 运行 NODE_SCAN_LISTEN 子状态机（四阶段分派）
 * @param now_tick 当前时刻（ms）
 * @return 事件类型（唯一对外事件为 SCAN_LISTEN_EVENT_LINKED）
 * 
 * @details
 *  SWEEP        : 首次命中起 850ms 会话到期后决选频对，成功则写入上行频点
 *                 与方向并转 QUIET_OBSERVE，失败则复位重新监听
 *  QUIET_OBSERVE: 周期监测总线避让；时隙到期配置发射机转 SELF_REPLY
 *  SELF_REPLY   : 回发 1010 波形 LISTEN_REPLY_DURATION_MS 后启动解调器转 WAIT_ACK
 *  WAIT_ACK     : 频对校验通过且回复帧发完 → LINKED；重发用尽 → 内部退回 SWEEP
 */
ScanListenEvent_t app_scan_listen_run(uint32_t now_tick);

/**
 * @brief 处理扫频检测事件（SCAN_LISTEN 状态专用）
 * @param f_hz 检测到的频率（Hz）
 * @param amplitude 信号幅度
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  1. 验证频率在扫频表内（±15Hz 容差）
 *  2. 更新幅度表
 *  3. 首次命中启动 850ms 会话倒计时
 */
void app_scan_listen_on_freq_detected(uint16_t f_hz, uint16_t amplitude, uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* APP_SCAN_LISTEN_H */
