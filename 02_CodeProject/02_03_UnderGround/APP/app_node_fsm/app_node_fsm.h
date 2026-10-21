/**
 * @file    app_node_fsm.h
 * @brief   井下节点状态机模块 - 公共接口
 * 
 * @details
 *  本模块实现井下通信节点的状态机，支持：
 *  - 自动扫频和频点锁定
 *  - 上行/下行链路管理
 *  - 断链检测和自动恢复
 *  - 三种节点角色：井上、井下、中继
 *  
 *  使用流程：
 *  1. 调用 app_node_fsm_init() 初始化
 *  2. 周期调用 app_node_fsm_run() 运行状态机
 *  3. 通过事件注入 API 注入外部事件
 *  4. 通过查询 API 获取状态和频点信息
 */

#ifndef APP_NODE_FSM_H
#define APP_NODE_FSM_H

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// 头文件依赖
// ============================================================================

#include <stdint.h>
#include <stdbool.h>
#include "mcal_timer.h"
#include "app_msg_freq.h"

// ============================================================================
// 节点状态枚举
// ============================================================================

/**
 * @brief 节点状态机状态
 * @details 状态转换流程：
 *  BOOT → SCAN_LISTEN ↔ SCAN → PRE_LINKED → LINKED ↔ SLEEP/FAULT
 */
typedef enum {
    NODE_BOOT = 0,              // 启动状态
    NODE_SCAN_LISTEN,           // 被动监听上级扫频
    NODE_SCAN,                  // 主动扫频下级
    NODE_SCAN_WAIT_REPLY,       // 等待下级回应
    NODE_PRE_LINKED,            // 预链接（回发频对）
    NODE_LINKED,                // 已链接（正常通信）
    NODE_SLEEP,                 // 休眠状态
    NODE_FAULT                  // 故障状态
} node_state_t;

// ============================================================================
// 事务标志位结构体
// ============================================================================

/**
 * @brief 4 标志位事务上下文
 * @details 用于跟踪链路活动状态：
 *  - flag_rx_up_ok:  收到上级信号
 *  - flag_fwd_dn_ok: 成功转发给下级
 *  - flag_rx_dn_ok:  收到下级信号
 *  - flag_fwd_up_ok: 成功转发给上级
 */
typedef struct {
    uint8_t flag_rx_up_ok  : 1;  // 上行接收标志
    uint8_t flag_fwd_dn_ok : 1;  // 下行转发标志
    uint8_t flag_rx_dn_ok  : 1;  // 下行接收标志
    uint8_t flag_fwd_up_ok : 1;  // 上行转发标志
} node_xact_flags_t;

// ============================================================================
// 频点对结构体（已迁移到 app_msg_freq.h）
// ============================================================================
// 统一使用 app_freq_pair_t 作为全工程唯一频对类型：
//   f0_hz = 低频点 = bit0，f1_hz = 高频点 = bit1，恒满足 f0 < f1

// ============================================================================
// 扫频参数宏定义（已迁移到 app_msg_freq.h）
// ============================================================================
// 使用 app_msg_freq.h 中的常量：
//   APP_MSG_FREQ_COUNT         (19)
//   APP_MSG_FREQ_START         (125)
//   APP_MSG_FREQ_STEP          (50)
//   APP_MSG_FREQ_TOLERANCE     (15)
//   APP_MSG_FREQ_INVALID_INDEX (0xFF)

// ============================================================================
// 频对决选参数宏定义（已迁移到 app_scan_listen 模块）
// ============================================================================
// 
// 以下常量已不再使用，保留作为参考：
// - SWEEP_MIN_FREQ_GAP_HZ → 使用 APP_SCAN_LISTEN_MIN_FREQ_GAP_HZ (150Hz)
// - SWEEP_MIN_VALID_FREQ_CNT → 内部使用 (10)
// - SWEEP_AMP_STRENGTH_THRESHOLD_PERCENT → 内部使用 (70%)

#define SWEEP_SESSION_TIMEOUT_MS                (850U)  // 扫频会话超时（ms）

// ============================================================================
// 时间常量宏定义
// ============================================================================

#define ADC_CHECK_PERIOD_MS         (40U)    // ADC 检查周期（ms）
#define SCAN_FREQ_DURATION_MS       (40U)    // 单个频点发送时长（ms）
#define SCAN_WAIT_REPLY_TIMEOUT_MS  (5000U)  // 等待回应超时（ms）
#define SCAN_ACK_CONFIRM_TIMEOUT_MS (6000U)  // ACK 确认超时（ms）
#define SCAN_ACK_MAX_RETRY          (2U)     // ACK 最大重发次数

// ============================================================================
// 节点角色枚举
// ============================================================================

/**
 * @brief 节点角色定义
 * @details 根据硬件地址判断节点在网络中的角色
 */
typedef enum {
    NODE_ROLE_SURFACE    = 0,  // 井上节点（地面站）
    NODE_ROLE_RELAY      = 1,  // 中继节点
    NODE_ROLE_UNDERGROUND = 2  // 井下节点（终端）
} node_role_t;

// ============================================================================
// 链路方向常量（已迁移到 app_msg_freq.h）
// ============================================================================
// 使用 app_freq_dir_t 枚举：APP_FREQ_DIR_UPLINK / APP_FREQ_DIR_DOWNLINK

// ============================================================================
// 标志位状态常量
// ============================================================================

#define FLAG_SET     (1U)  // 标志位置位
#define FLAG_CLEARED (0U)  // 标志位清零

// ============================================================================
// 频率状态常量（已迁移到 app_msg_freq.h）
// ============================================================================
// 使用 APP_FREQ_NOT_LOCKED

// ============================================================================
// 时刻状态常量
// ============================================================================

#define QUIET_NOT_STARTED (0U)  // 静默计时未开始

// ============================================================================
// 1010 检测参数宏定义
// ============================================================================

#define REPLY_1010_MIN_BIT_COUNT    (8U)   // 1010 最少位数
#define REPLY_1010_MIN_TOGGLE_COUNT (6U)   // 1010 最少切换次数
#define REPLY_MIN_AMPLITUDE_MARGIN  (50U)  // 最小幅度裕度
#define REPLY_FREQ_DIFF_MIN_HZ      (100U) // 最小频率差（Hz）
#define REPLY_FREQ_TOLERANCE_HZ     (30U)  // 频率容差（Hz）

// ============================================================================
// PRE_LINKED 参数宏定义
// ============================================================================

#define PRE_QUIET_OBSERVE_MAX_MS (4000U)  // 静默观察最大时长（ms）
#define PRE_REPLY_DURATION_MS    (1000U)  // 回应发送时长（ms）
#define PRE_ACK_TIMEOUT_MS       (5000U)  // ACK 超时（ms）
#define PRE_ACK_MAX_RETRY        (1U)     // ACK 最大重试次数
#define PRE_BFSK_BIT_PERIOD_MS   (40U)    // BFSK 码元周期（ms）

/**
 * @brief 握手回复帧发出后，等调制器回到 IDLE 的兜底时限（ms）
 * @details
 *  推导：ASK_FREQ_PAIR 回复帧 = 5(帧头) + 4(载荷) + 2(CRC) = 11 字节
 *        → 88 bit × 40ms = 3520ms，再加预热/冷却各 10ms ≈ 3540ms，取整 4000ms。
 *  为什么需要兜底：调制器状态机靠 bsw_bfsk_mod_run() 推进，若周期任务尚未接线，
 *        get_state() 永远不会回到 IDLE，没兜底就会把握手卡死在这里。
 */
#define PRE_WAIT_ACK_TX_DONE_MAX_MS (4000U)

/**
 * @brief 预链接子状态
 * @details PRE_LINKED 状态的内部阶段
 */
typedef enum {
    PRE_QUIET_OBSERVE = 0,  // 静默观察，等待时间槽
    PRE_SELF_REPLY    = 1,  // 回发频对（1010 波形）
    PRE_WAIT_ACK      = 2,  // 等待 ACK 确认
} pre_linked_phase_t;

/**
 * @brief SCAN_WAIT_REPLY 子阶段
 * @details SCAN_WAIT_REPLY 状态的内部阶段
 */
typedef enum {
    SCAN_WAIT_1010 = 0,  // 等待 1010 波形
    SCAN_ACK_SENT  = 1,  // ACK 已发送，等待确认
} scan_wait_reply_phase_t;

// ============================================================================
// 节点全局上下文结构体
// ============================================================================

/**
 * @brief 节点状态机全局上下文
 * @details 只包含状态机自身的运行信息（状态、时刻、事务标志、硬件地址）
 *          频点、扫频子状态、预链接子状态均已下沉到各自的专职模块
 */
typedef struct {
    // 状态机基本信息
    node_state_t       state;              // 当前状态
    uint32_t           state_enter_tick;   // 进入当前状态的时刻（ms）

    // 事务标志位
    node_xact_flags_t  flags;              // 链路活动标志

    // 节点身份
    uint8_t            hard_id;            // 节点硬件地址

    // 频点数据（上/下行频对、活动方向）已迁移至 app_msg_freq 模块：
    //   读：app_msg_freq_uplink() / downlink() / active() / is_locked()
    //   写：app_msg_freq_set_uplink() / set_downlink() / clear_*() / set_dir()
    // SCAN 与 SCAN_WAIT_REPLY 子状态数据已迁移至 app_scan 模块
    // PRE_LINKED 子状态数据已迁移至 app_scan_listen 模块
} app_node_ctx_t;

// ============================================================================
// 公共 API - 初始化和运行
// ============================================================================

/**
 * @brief 初始化节点状态机
 * @param hard_id 节点硬件地址
 * @param now_tick 当前系统时刻（ms），来自 xTaskGetTickCount()
 * 
 * @details
 *  初始化流程：
 *  1. 清空上下文
 *  2. 从 Flash 读取频点备份
 *  3. 校验频点有效性
 *  4. 选择初始状态（LINKED 或 SCAN_LISTEN）
 * 
 * @details FreeRTOS 兼容性：
 *          接收外部传入的 now_tick 参数，避免内部调用 HAL_GetTick()
 *          调用方示例：app_node_fsm_init(hard_id, xTaskGetTickCount());
 */
void app_node_fsm_init(uint8_t hard_id, uint32_t now_tick);

/**
 * @brief 状态机运行函数（周期调用）
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  应在主循环中周期调用，建议周期：10~50ms
 */
void app_node_fsm_run(uint32_t now_tick);

// ============================================================================
// 公共 API - 状态查询
// ============================================================================

/**
 * @brief 获取当前状态
 * @return 当前状态机状态
 */
node_state_t app_node_fsm_get_state(void);

/**
 * @brief 检查所有标志位是否清空
 * @return true = 所有标志位为 0（无活动），false = 有活动
 */
bool app_node_fsm_is_clean(void);

/**
 * @brief 获取状态机上下文（只读）
 * @return 指向上下文的常量指针
 * 
 * @details
 *  用于调试和诊断，外部只能读取不能修改
 */
const app_node_ctx_t *app_node_fsm_get_ctx(void);

// ============================================================================
// 公共 API - 节点角色查询
// ============================================================================

/**
 * @brief 获取节点角色
 * @return 节点角色（井上/井下/中继）
 */
node_role_t app_node_fsm_get_role(void);

/**
 * @brief 判断节点是否有上级
 * @return true = 有上级，false = 无上级（井上节点）
 */
bool app_node_fsm_has_uplink(void);

/**
 * @brief 判断节点是否有下级
 * @return true = 有下级，false = 无下级（井下节点）
 */
bool app_node_fsm_has_downlink(void);

/**
 * @brief 请求状态转换
 * @param new_state 目标状态
 * @param now_tick  当前时刻（ms）
 * 
 * @details
 * 用于模块间的状态转换请求（如 app_link 在 LINKED 进入时发现频点无效，
 * 请求转换到 SCAN_LISTEN）
 */
void app_node_fsm_request_state_transition(node_state_t new_state, uint32_t now_tick);

// ============================================================================
// 事件注入 API - 扫频相关
// ============================================================================

/**
 * @brief 扫频检测事件注入
 * @param f_hz 检测到的频率（Hz）
 * @param amplitude 信号幅度
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  当 ADC 检测到有效频率时调用，用于：
 *  - SCAN_LISTEN 状态：累积幅度表
 *  - SCAN_WAIT_REPLY 状态：检测 1010 波形
 */
void app_node_fsm_on_sweep_detected(uint16_t f_hz, uint16_t amplitude, uint32_t now_tick);

/**
 * @brief 扫频完成事件注入
 * @param valid_freq_count 有效频点数量
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  扫频会话超时后调用，触发频对决选算法
 */
void app_node_fsm_on_sweep_complete(uint8_t valid_freq_count, uint32_t now_tick);

/**
 * @brief ACK 接收事件注入
 * @param f0 ACK 中的低频点（Hz）
 * @param f1 ACK 中的高频点（Hz）
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  收到上级 ACK 确认后调用，确认频点并进入 LINKED 状态
 */
void app_node_fsm_on_ack_received(uint16_t f0, uint16_t f1, uint32_t now_tick);

// ============================================================================
// 事件注入 API - 标志位操作
// ============================================================================

/**
 * @brief 设置上行接收标志
 * @details 收到上级信号时调用
 */
void app_node_fsm_flag_set_rx_up(void);

/**
 * @brief 设置下行转发标志
 * @details 成功转发给下级时调用
 */
void app_node_fsm_flag_set_fwd_dn(void);

/**
 * @brief 设置下行接收标志
 * @details 收到下级信号时调用
 */
void app_node_fsm_flag_set_rx_dn(void);

/**
 * @brief 设置上行转发标志
 * @details 成功转发给上级时调用
 */
void app_node_fsm_flag_set_fwd_up(void);

/**
 * @brief 清除上行接收标志
 */
void app_node_fsm_flag_clear_rx_up(void);

/**
 * @brief 清除下行转发标志
 */
void app_node_fsm_flag_clear_fwd_dn(void);

/**
 * @brief 清除下行接收标志
 */
void app_node_fsm_flag_clear_rx_dn(void);

/**
 * @brief 清除上行转发标志
 */
void app_node_fsm_flag_clear_fwd_up(void);

// ============================================================================
// 事件注入 API - 系统事件
// ============================================================================

/**
 * @brief 静默超时事件注入
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  总线长时间无活动时调用，触发休眠或重新监听
 */
void app_node_fsm_on_quiet_timeout(uint32_t now_tick);

/**
 * @brief 故障事件注入
 * @param fault_code 故障码
 * 
 * @details
 *  系统检测到故障时调用，进入 FAULT 状态
 */
void app_node_fsm_on_fault(uint32_t fault_code, uint32_t now_tick);

/**
 * @brief 看门狗超时事件注入
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  看门狗超时时调用，进入 FAULT 状态
 */
void app_node_fsm_on_wdt_timeout(uint32_t now_tick);

/**
 * @brief 扫频命令事件注入
 * @param scan_direction 扫频方向（0=扫上行，1=扫下行）
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  上位机发送扫频命令时调用，中心化扫频控制
 */
void app_node_fsm_on_scan_order(uint8_t scan_direction, uint32_t now_tick);

/**
 * @brief 收到 FREQ_PAIR 帧事件注入
 * @param peer_addr 对端节点地址
 * @param now_tick 当前系统时刻（ms）
 * 
 * @details
 *  收到 FREQ_PAIR 帧后（已由 app_frame_handler 保存到 app_link），
 *  调用此接口通知状态机，由状态机决定是否转换状态。
 *  
 *  流程说明：
 *  1. app_frame_handler 解析 FREQ_PAIR 帧
 *  2. app_frame_handler 调用 app_link_set_uplink/downlink 保存频点
 *  3. app_frame_handler 调用本接口
 *  4. 状态机从 app_link 读取频点，决定是否转入 LINKED
 *  
 *  职责分离：
 *  - app_link: 负责频点存储
 *  - app_node_fsm: 负责状态转换逻辑
 *  
 *  状态转换规则：
 *  - SCAN_LISTEN + 收到上级频点 → LINKED
 *  - LINKED + 收到任意频点 → 保持 LINKED
 *  - 其他状态 → 不转换
 */
void app_node_fsm_on_freq_pair_received(uint8_t peer_addr, uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* APP_NODE_FSM_H */
