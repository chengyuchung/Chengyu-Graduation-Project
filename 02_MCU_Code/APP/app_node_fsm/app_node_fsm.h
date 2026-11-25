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
 * @brief 节点状态机主状态
 * @details 只保留主状态。握手/等回应这类阶段属于子状态，不得提升为主状态：
 *  - 原 NODE_SCAN_WAIT_REPLY 已折叠为 NODE_SCAN 的子阶段
 *    （scan_phase_t，定义在 app_scan.h）
 *  - 原 NODE_PRE_LINKED 已折叠为 NODE_SCAN_LISTEN 的子阶段
 *    （listen_phase_t，定义在 app_scan_listen.h）
 *
 *  状态转换流程：
 *  BOOT → SCAN_LISTEN → LINKED ⇄ SLEEP/FAULT
 *         SCAN（唯一入口：上级下发 PROTO_CONTROL_SCAN）→ LINKED
 */
typedef enum {
    NODE_BOOT = 0,              // 启动状态
    NODE_SCAN_LISTEN,           // 被动监听上级扫频（含握手子阶段）
    NODE_SCAN,                  // 主动扫频下级（含等待回应子阶段）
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
 *  - flag_tx_dn_ok: 成功转发给下级
 *  - flag_rx_dn_ok:  收到下级信号
 *  - flag_tx_up_ok: 成功转发给上级
 */
typedef struct {
    uint8_t flag_rx_up_ok  : 1;  // 接收上级信号成功
    uint8_t flag_tx_dn_ok : 1;  // 成功转发给下级
    uint8_t flag_rx_dn_ok  : 1;  // 接收下级信号成功
    uint8_t flag_tx_up_ok : 1;  // 成功转发给上级
} node_xact_flags_t;

// ============================================================================
// 频点对结构体（已迁移到 app_msg_freq.h）
// ============================================================================
// 统一使用 app_freq_pair_t 作为全工程唯一频对类型（0.1Hz 单位）：
//   f0_dhz = 低频点 = bit0，f1_dhz = 高频点 = bit1，恒满足 f0 < f1

// ============================================================================
// 扫频参数宏定义（已迁移到 app_msg_freq.h）
// ============================================================================
// 使用 app_msg_freq.h 中的常量（均为 0.1Hz 单位）：
//   APP_MSG_FREQ_START         (200，即 20Hz)
//   APP_MSG_FREQ_END           (1000，即 100Hz)
//   APP_MSG_FREQ_STEP          (100，即 10Hz)
//   APP_MSG_FREQ_COUNT         (9，宏推导)
//   APP_MSG_FREQ_TOLERANCE     (STEP/2 = 50，即 5Hz，宏推导)
//   APP_MSG_FREQ_INVALID_INDEX (0xFF)

// ============================================================================
// 频对决选参数宏定义（已迁移到 app_scan_listen 模块）
// ============================================================================
// 
// 以下常量已不再使用，保留作为参考：
// - SWEEP_MIN_FREQ_GAP_DHZ → 使用 app_scan_listen.c 内部宏 (20Hz，2 步)
// - SWEEP_MIN_VALID_FREQ_CNT → 内部使用 (COUNT/2 = 4)
// - SWEEP_AMP_STRENGTH_THRESHOLD_PERCENT → 内部使用 (70%)

// ============================================================================
// 扫频时间常量（已迁移到 app_scan.h）
// ============================================================================
// 使用 app_scan.h 中的常量：
//   SWEEP_SESSION_TIMEOUT_MS  ((COUNT×DWELL_BITS+1)×BIT = 3800)  扫频会话超时
//   SCAN_FREQ_DURATION_MS     (SWEEP_DWELL_MS = 400)  单个频点发送时长（扫频驻留）
//   SCAN_WAIT_1010_TIMEOUT_MS (宏推导 = 52500ms)      小循环等 1010 窗口（总控超时）
//   SCAN_TX_ASK_FREQ_PAIR_DONE_MAX_MS (= SCAN_HANDSHAKE_FRAME_MS = 13000) 等 ASK_FREQ_PAIR 发完的兜底

#define ADC_CHECK_PERIOD_MS         (APP_MSG_FREQ_BIT_PERIOD_MS)    // ADC 检查周期（ms）= 1 个比特周期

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
// 1010 检测参数宏定义（已迁移到 app_scan.h）
// ============================================================================
// 使用 app_scan.h 中的 REPLY_1010_MIN_BIT_COUNT / REPLY_1010_MIN_TOGGLE_COUNT /
// REPLY_MIN_AMPLITUDE_MARGIN / REPLY_FREQ_DIFF_MIN_DHZ / REPLY_FREQ_TOLERANCE_DHZ

// ============================================================================
// 协议级共享参数
// ============================================================================

/**
 * @brief BFSK 码元周期（ms）
 * @details 协议级共享别名：源自 mcal_syscfg 的 BIT_PERIOD_MS（4 × 最小频率周期，
 *          当前 200ms）。app_link 启动解调器、app_scan_listen 握手回发都要用。
 */
#define APP_BFSK_BIT_PERIOD_MS   (APP_MSG_FREQ_BIT_PERIOD_MS)

// 握手（原 PRE_LINKED）时序参数已随主状态折叠下沉到 app_scan_listen.h：
//   LISTEN_QUIET_OBSERVE_MAX_MS(49×STEP+10×BIT = 16700) / LISTEN_REPLY_1010_MS(= SCAN_1010_WAVE_MS = 4000)
//   LISTEN_HANDSHAKE_TOTAL_TIMEOUT_MS(= SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS = 30000)
//   LISTEN_RESEND_1010_MAX_RETRY(1)
//   LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS(= SCAN_HANDSHAKE_FRAME_MS = 13000)

// LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS 的推导（定义见 app_scan_listen.h）：
//   取握手帧线缆时长 SCAN_HANDSHAKE_FRAME_MS：去载荷后名义 6 字节 = 48bit，
//   CRC 两字节都转义时最坏 8 字节 = 64bit × 200ms = 12800ms，向上取整整秒 = 13000ms。
//   为什么需要兜底：调制器状态机靠 bsw_bfsk_mod_run() 推进，若周期任务尚未接线，
//   get_state() 永远不会回到 IDLE，没兜底就会把握手卡死在这里。

// PRE_LINKED 子阶段枚举已随主状态折叠迁移到 app_scan_listen.h 的 listen_phase_t：
//   LISTEN_PHASE_SELECT_FREQ / LISTEN_PHASE_QUIET_OBSERVE /
//   LISTEN_PHASE_REPLY_1010 / LISTEN_PHASE_WAIT_ASK_FREQ_PAIR / LISTEN_PHASE_SEND_ASK_FREQ_PAIR

// SCAN_WAIT_REPLY 子阶段枚举已随主状态折叠迁移到 app_scan.h 的 scan_phase_t：
//   SCAN_PHASE_SWEEP / SCAN_PHASE_WAIT_1010 / SCAN_PHASE_SEND_ASK_FREQ_PAIR
//   / SCAN_PHASE_WAIT_ASK_FREQ_PAIR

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
 * @brief 判断节点是否为中继
 * @return true = 中继节点（启用完整收/发方向翻转状态机），false = 端点节点
 */
bool app_node_fsm_is_relay(void);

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

// ============================================================================
// 事件注入 API - 扫频相关
// ============================================================================

/**
 * @brief 扫频检测事件注入
 * @param f_dhz 检测到的频率（0.1Hz 单位）
 * @param amplitude 信号幅度
 * @param now_tick 当前时刻（ms）
 *
 * @details
 *  当 ADC 检测到有效频率时调用，用于：
 *  - SCAN_LISTEN 状态：累积幅度表
 *  - SCAN_WAIT_REPLY 状态：检测 1010 波形
 */
void app_node_fsm_on_sweep_detected(uint16_t f_dhz, uint16_t amplitude, uint32_t now_tick);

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
 * @brief 一次性清除全部 4 个事务标志
 * @details 上行转发标志置位且四标志全 1（一次完整事务闭环）后立即调用，
 *          避免逐位清零造成中间态。
 */
void app_node_fsm_flag_clear_all(void);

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
 *  收到 FREQ_PAIR 帧后（频点已由 app_frame_handler 写入 app_msg_freq 权威源），
 *  调用此接口通知状态机，由状态机决定是否转换状态。
 *
 *  职责分离：
 *  - app_frame_handler: 负责解析与频点写入
 *  - app_node_fsm: 负责方向刷新、落盘与状态转换
 *
 *  状态转换规则（三次握手精简后，LINKED 不再由收到 FREQ_PAIR 直接触发）：
 *  - SCAN_LISTEN + 收到上级频点 → 落盘上行/方向，保持 SCAN_LISTEN
 *    （LINKED 由 SEND_FREQ_PAIR 发完后上报 SCAN_LISTEN_EVENT_LINKED 触发）
 *  - SCAN + 收到下级频点 → 刷新方向（落盘在 app_frame_handler 内完成）
 *  - LINKED + 收到任意频点 → 保持 LINKED（刷新方向 + 落盘）
 *  - 其他状态 → 不转换
 */
void app_node_fsm_on_freq_pair_received(uint8_t peer_addr, uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* APP_NODE_FSM_H */
