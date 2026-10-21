/**
 * @file    app_scan_listen.h
 * @brief   扫频监听模块 - 被动接收上级扫频信号
 * 
 * @details
 * 功能：
 * - SCAN_LISTEN 状态的完整逻辑封装
 * - ADC 频率检测处理
 * - 幅度表管理（19 个频点）
 * - 频率验证（是否在扫频表内，±15Hz 容差）
 * - 频对决选算法（70% 门限 + 最接近原则）
 * - 850ms 超时管理
 * - PRE_LINKED 预链接状态完整初始化
 * 
 * 架构说明：
 * - 从 app_node_fsm 分离出 SCAN_LISTEN 和 PRE_LINKED 状态的业务逻辑
 * - app_node_fsm 负责状态转换协调
 * - app_scan_listen 负责扫频监听和预链接的具体实现
 * 
 * 模块职责：
 * 1. 管理扫频监听过程（启动/停止/超时）
 * 2. 处理 ADC 频率检测事件，更新幅度表
 * 3. 执行频对决选算法
 * 4. 预链接状态初始化（硬件配置 + 子状态机初始化）
 * 
 * 初始化：
 * - app_scan_listen_init() 在系统启动时调用
 * 
 * 使用流程：
 * 1. app_scan_listen_init() 初始化模块
 * 2. 进入 SCAN_LISTEN 状态时调用 app_scan_listen_start()
 * 3. ADC 检测到频率时调用 app_scan_listen_on_freq_detected()
 * 4. 周期调用 app_scan_listen_run() 检查超时
 * 5. 超时后调用 app_scan_listen_select_freq_pair() 决选频对
 * 6. 决选成功后调用 app_scan_listen_enter_pre_linked() 完整初始化预链接状态
 * 7. 预链接子状态数据由本模块持有，app_node_fsm 通过 app_scan_listen_pre_xxx() 访问
 * 8. 退出状态时调用 app_scan_listen_stop()
 */

#ifndef APP_SCAN_LISTEN_H
#define APP_SCAN_LISTEN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "app_node_fsm.h"   /* pre_linked_phase_t */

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
/* PRE_LINKED 预链接子状态机 API                                                */
/* ============================================================================ */

/**
 * @brief 进入预链接状态（PRE_LINKED 状态入口函数）
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 *  1. 启用 ADC 环形缓冲（监测总线）
 *  2. 停止定时器输入捕获
 *  3. 初始化子状态机（PRE_QUIET_OBSERVE、重试计数清零）
 *  4. LED 显示预链接状态
 */
void app_scan_listen_enter_pre_linked(uint32_t now_tick);

/**
 * @brief 获取当前预链接子阶段
 */
pre_linked_phase_t app_scan_listen_pre_get_phase(void);

/**
 * @brief 切换预链接子阶段
 * @param phase 目标子阶段
 * @param now_tick 当前时刻（ms）
 * @details 记录阶段进入时刻；进入 PRE_SELF_REPLY 时从 f0 开始并设置下一码元切换时刻
 */
void app_scan_listen_pre_set_phase(pre_linked_phase_t phase, uint32_t now_tick);

/**
 * @brief 获取当前子阶段已持续时长（ms）
 */
uint32_t app_scan_listen_pre_phase_elapsed(uint32_t now_tick);

/**
 * @brief 判断是否到达总线检测周期（到达时自动更新检测时刻）
 * @return true = 本次需要检测总线
 */
bool app_scan_listen_pre_bus_check_due(uint32_t now_tick);

/**
 * @brief 判断是否到达下一个码元切换时刻
 */
bool app_scan_listen_pre_bit_toggle_due(uint32_t now_tick);

/**
 * @brief 切换当前码元（f0 ↔ f1），并更新下一码元切换时刻
 * @return true = 切换后为 f0，false = 切换后为 f1
 */
bool app_scan_listen_pre_toggle_bit(uint32_t now_tick);

/**
 * @brief 尝试消耗一次 ACK 重试机会
 * @return true = 还有重试机会（计数已 +1），false = 重试次数已用尽
 */
bool app_scan_listen_pre_try_retry(void);

/* ============================================================================ */
/* PRE_LINKED 事件驱动接口                                                      */
/* ============================================================================ */

/**
 * @brief 预链接事件类型
 */
typedef enum {
    PRE_EVENT_NONE,              /*!< 继续等待，无需状态转移 */
    PRE_EVENT_DETECTED_OTHERS,   /*!< 检测到他人应答，需要转移到 SCAN_LISTEN */
    PRE_EVENT_SLOT_REACHED,      /*!< 自己的时间槽到了，开始回发（内部已切换到 PRE_SELF_REPLY） */
    PRE_EVENT_SEND_COMPLETE,     /*!< 2s 发送完毕，等待 ACK（内部已切换到 PRE_WAIT_ACK） */
    PRE_EVENT_ACK_RECEIVED,      /*!< 收到 ACK，转移到 LINKED */
    PRE_EVENT_ACK_TIMEOUT_RETRY, /*!< ACK 超时，已重发频对（内部已切换到 PRE_SELF_REPLY） */
    PRE_EVENT_ACK_TIMEOUT_GIVEUP,/*!< ACK 超时且重试用尽，转移到 SCAN_LISTEN */
} PreLinkedEvent_t;

/**
 * @brief SCAN_LISTEN 状态事件
 */
typedef enum {
    SCAN_LISTEN_EVENT_NONE = 0,     /*!< 继续监听 */
    SCAN_LISTEN_EVENT_PAIR_SELECTED,/*!< 会话超时且决选成功，频对已通过输出参数带出 */
    SCAN_LISTEN_EVENT_SELECT_FAILED,/*!< 会话超时但决选失败（有效频点不足或间隔不够） */
} ScanListenEvent_t;

/**
 * @brief 运行预链接 QUIET_OBSERVE 子阶段（完整逻辑）
 * @param now_tick 当前时刻（ms）
 * @param f0_hz    待回发的上行频点 0（Hz）
 * @param f1_hz    待回发的上行频点 1（Hz）
 * @return 事件类型
 * 
 * @details
 *  1. 周期性检测总线信号（40ms 一次），检测到他人应答 → PRE_EVENT_DETECTED_OTHERS
 *  2. 未到自己的时间槽 → PRE_EVENT_NONE
 *  3. 时间槽到达 → 内部完成关 ADC、配置 AD9833、切换到 PRE_SELF_REPLY
 *     → PRE_EVENT_SLOT_REACHED
 *
 * @note 状态跳转与频对清除由调用方（app_node_fsm）根据返回事件处理
 */
PreLinkedEvent_t app_scan_listen_pre_run_quiet_observe(uint32_t now_tick,
                                                       uint16_t f0_hz,
                                                       uint16_t f1_hz);

/**
 * @brief 运行预链接 SELF_REPLY 子阶段（完整逻辑）
 * @param now_tick 当前时刻（ms）
 * @param f0_hz    发送的上行频点 0（Hz），发送完成后用于启动解调器
 * @param f1_hz    发送的上行频点 1（Hz），发送完成后用于启动解调器
 * @param hard_id  节点硬件地址，用于启动解调器
 * @return 事件类型
 * 
 * @details
 *  1. 未到发送时长 → 到码元切换时刻则切换 AD9833 通道，返回 PRE_EVENT_NONE
 *  2. 发送时长到 → 停止发射，启动 BFSK 解调器，切换到 PRE_WAIT_ACK，
 *     返回 PRE_EVENT_SEND_COMPLETE
 *
 * @note AD9833 与解调器的操作均在本函数内完成，调用方无需处理该事件
 */
PreLinkedEvent_t app_scan_listen_pre_run_self_reply(uint32_t now_tick,
                                                    uint16_t f0_hz,
                                                    uint16_t f1_hz,
                                                    uint8_t  hard_id);

/**
 * @brief 运行预链接 WAIT_ACK 子阶段（完整逻辑）
 * @param now_tick 当前时刻（ms）
 * @param f0_hz    上行频点 0（Hz），重试时使用
 * @param f1_hz    上行频点 1（Hz），重试时使用
 * @return 事件类型
 * 
 * @details
 *  1. 解调器返回 DONE_OK：解析 ACK 帧
 *     - 帧类型匹配且频对匹配 → PRE_EVENT_ACK_RECEIVED
 *     - 否则继续等待 → PRE_EVENT_NONE
 *  2. 解调器超时 → 判断是否还有重试机会
 *     - 还有重试 → 重新配置发射机，切换回 PRE_SELF_REPLY，返回 PRE_EVENT_ACK_TIMEOUT_RETRY
 *     - 重试用尽 → 返回 PRE_EVENT_ACK_TIMEOUT_GIVEUP
 *  3. 解调器其他状态 → PRE_EVENT_NONE
 *
 * @note 协议解析（proto_rx_*）在本函数内完成
 */
PreLinkedEvent_t app_scan_listen_pre_run_wait_ack(uint32_t now_tick,
                                                  uint16_t f0_hz,
                                                  uint16_t f1_hz);

/* ============================================================================ */
/* SCAN_LISTEN 状态运行接口                                                     */
/* ============================================================================ */

/**
 * @brief 运行 SCAN_LISTEN 状态（850ms 会话超时 + 频对决选）
 * @param now_tick   当前时刻（ms）
 * @param[out] p_f0_hz 决选出的低频点（仅 PAIR_SELECTED 时有效，不可为 NULL）
 * @param[out] p_f1_hz 决选出的高频点（仅 PAIR_SELECTED 时有效，不可为 NULL）
 * @return 事件类型
 * 
 * @details
 *  1. 会话未启动或未到 850ms → SCAN_LISTEN_EVENT_NONE
 *  2. 到达 850ms → 复位会话计时，执行频对决选
 *  3. 决选成功 → SCAN_LISTEN_EVENT_PAIR_SELECTED；失败 → SCAN_LISTEN_EVENT_SELECT_FAILED
 * 
 * @note 状态转移与频对写入上下文由调用方（app_node_fsm）负责
 */
ScanListenEvent_t app_scan_listen_run(uint32_t now_tick,
                                      uint16_t *p_f0_hz,
                                      uint16_t *p_f1_hz);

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
