/**
 * @file    app_link.h
 * @brief   应用层链路管理头文件
 * 
 * @details
 * 负责管理 LINKED 状态的生命周期：
 * - 进入 LINKED 状态的初始化
 * - 链路运行期间的周期处理
 * - 链路事件处理
 */

#ifndef APP_LINK_H
#define APP_LINK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================ */
/* 事件类型                                                                      */
/* ============================================================================ */

/**
 * @brief LINKED 状态运行事件
 * @details 由 app_link_run() 返回，供 app_node_fsm 决定是否做状态转移
 */
typedef enum {
    LINK_EVENT_NONE = 0,      /*!< 链路正常，无需状态转移 */
    LINK_EVENT_NEED_LISTEN,   /*!< 与上级通信疑似断裂，转 SCAN_LISTEN 等待上级重新扫频 */
} LinkEvent_t;

/**
 * @brief LINKED 状态进入函数（供状态机函数表直接调用）
 * @param now_tick 当前时刻（ms）
 * 
 * @details
 * 链接状态：正常通信模式
 * - 禁用 ADC 环形缓冲（使用 BFSK 解调）
 * - 启动定时器输入捕获（BFSK 解调）
 * - 初始化协议接收器
 * - 启动 BFSK 解调器
 * - LED 显示链接状态
 * 
 * 频点有效性校验：
 * - 无效频点 → 跳转到 SCAN_LISTEN（双保险）
 * - 井上节点无频点时保持 LINKED（等待上位机命令）
 */
void app_link_enter(uint32_t now_tick);

/**
 * @brief 初始化链路管理模块
 */
void app_link_init(void);

/**
 * @brief LINKED 状态运行函数（周期调用）
 * @param now_tick 当前时刻（ms）
 * @return 链路事件，供 app_node_fsm 决定是否做状态转移
 * 
 * @details
 *  1. 处理解调结果（bit 流 → 帧 → 业务）
 *  2. 上行断链检测（基于四个事务标志 + 静默超时）
 *  节点不主动进入 SCAN（扫频，仅由上级 PROTO_CONTROL_SCAN 命令触发），
 *  但可在与上级通信断裂时主动进入 SCAN_LISTEN。
 */
LinkEvent_t app_link_run(uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* APP_LINK_H */
