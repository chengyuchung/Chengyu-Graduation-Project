/**
 * @file    app_link.h
 * @brief   应用层链路管理模块接口（LINKED 状态）
 *
 * @details
 * 负责 LINKED 状态的生命周期与收发流水线，内部拆成四个子阶段：
 * - LINK_PHASE_DEMOD    ：解调，接收 BFSK 帧并还原为协议帧
 * - LINK_PHASE_PROCESS  ：处理，识别帧类型并完成业务逻辑（含转发/回复）
 * - LINK_PHASE_MOD      ：调制，等待发射机发完回复/转发帧
 * - LINK_PHASE_TX_GUARD ：发送前总线能量静默检测（井上下发命令前）
 *
 * 子阶段推进全部由本模块内部完成，对外只上报 LinkEvent_t（主状态迁移）。
 * - app_link_run() 由 app_node_fsm 周期调用
 * - app_link_get_phase() 供 app_frame_handler 查询当前子阶段
 */

#ifndef APP_LINK_H
#define APP_LINK_H

#include <stdint.h>
#include <stdbool.h>
#include "bsw_proto.h"
#include "app_msg_freq.h"   /* app_freq_dir_t：跟随帧发送方向 */

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================ */
/* 子阶段定义                                                                    */
/* ============================================================================ */

/**
 * @brief LINKED 状态内部子阶段：解调 → 处理 → 调制 →（发送前静默检测）
 */
typedef enum {
    LINK_PHASE_DEMOD = 0,   /*!< 解调：接收并校验 BFSK 帧 */
    LINK_PHASE_PROCESS,     /*!< 处理：帧业务分发（含转发/回复） */
    LINK_PHASE_MOD,         /*!< 调制：等待发射机回到 IDLE */
    LINK_PHASE_TX_GUARD,    /*!< 发送前总线能量静默检测 */
} link_phase_t;

/* ============================================================================ */
/* 对外事件                                                                      */
/* ============================================================================ */

/**
 * @brief LINKED 子状态机对外上报的事件
 * @details 由 app_link_run() 返回，供 app_node_fsm 决定主状态迁移
 */
typedef enum {
    LINK_EVENT_NONE = 0,      /*!< 无事件，继续保持 LINKED */
    LINK_EVENT_NEED_LISTEN,   /*!< 上行长时间静默，需转入 SCAN_LISTEN */
} LinkEvent_t;

/**
 * @brief 进入 LINKED 状态
 * @param now_tick 当前系统毫秒节拍
 *
 * @details
 * 进入时依次完成：
 * - 解除 SCAN 阶段的发送冻结，保留帧断点续传
 * - 恢复发前监听（LINKED 常规通信）
 * - 复位子状态机上下文，回到 LINK_PHASE_DEMOD
 * - 刷新 LED 指示
 *
 * @note 若存在待上报的断链恢复，由内部触发 ALARM_LINK_RESTORE 上行。
 */
void app_link_enter(uint32_t now_tick);

/**
 * @brief 链路模块初始化（预留）
 */
void app_link_init(void);

/**
 * @brief LINKED 状态周期推进
 * @param now_tick 当前系统毫秒节拍
 * @return 需要主状态迁移时返回事件，否则 LINK_EVENT_NONE
 *
 * @details
 * 内部三阶段循环：
 *  1. LINK_PHASE_DEMOD   ：等待并收全一帧，转 PROCESS
 *  2. LINK_PHASE_PROCESS ：帧业务处理（含转发/回复），转 MOD
 *  3. LINK_PHASE_MOD     ：等待发完，再回 DEMOD
 * 同时处理：SCAN 命令下发、上行静默超时、逐跳存活超时。
 */
LinkEvent_t app_link_run(uint32_t now_tick);

/* ============================================================================ */
/* 状态查询与主动发送                                                            */
/* ============================================================================ */

/**
 * @brief 获取当前子阶段
 * @details 供 app_frame_handler 判断是否处于可发送窗口；
 *          子阶段本身只在 app_link.c 内部推进。
 */
link_phase_t app_link_get_phase(void);

/**
 * @brief 井上节点主动发起一帧下行查询/控制
 * @param frame    待发送帧（dst 为端到端目标）
 * @param now_tick 当前系统毫秒节拍
 * @return true = 已受理并暂存；false = 非井上/不在 LINKED/发送缓冲忙/在途命令未解锁
 *
 * @details
 * 仅 LINK_PHASE_DEMOD 窗口可受理，受理后帧进入单槽发送缓冲，
 * 由 MOD 阶段的 pump 发出；发射机回到 IDLE 后恢复解调。
 */
bool app_link_request_tx(const proto_frame_t *frame, uint32_t now_tick);

/* ============================================================================ */
/* 心跳巡检：逐跳存活确认、跟随帧与故障缓存                                       */
/* ============================================================================ */

/**
 * @brief 暂存"当前帧发完后紧接着发送"的跟随帧
 * @param frame            跟随帧（按值拷贝）
 * @param tx_dir           跟随帧发送时使用的方向
 * @param arm_alive_after  true = 跟随帧暂存后武装逐跳存活定时器（心跳下转场景）
 *
 * @details 心跳逐跳存活：单槽发送缓冲一次只能容纳一帧，但中继必须连发两帧——
 *          先向上级回 RESPOND_HEARTBEAT_ALIVE，再发下转的 QUERY_HEARTBEAT
 *          （或 ALARM_LINK_FAIL 告警）。第二帧暂存在此处，由 MOD 子阶段在
 *          第一帧发完后派发。重复调用会覆盖尚未发出的跟随帧（每个收帧周期
 *          最多只产生一个跟随帧）。
 */
void app_link_queue_followup(const proto_frame_t *frame,
                             app_freq_dir_t tx_dir,
                             bool arm_alive_after);

/**
 * @brief 通知 SCAN 状态机刚刚重建了下行链路
 * @details 由 app_scan 在 FREQ_PAIR 握手完成时调用；
 *          app_link_enter() 消费该标志并触发 ALARM_LINK_RESTORE 上报。
 */
void app_link_notify_downstream_relinked(void);

/**
 * @brief 通知：SCAN 小循环用尽放弃建链（app_scan 在 GIVEUP 前调用）
 *
 * @details 进 NODE_LINKED 时 app_link_enter 消费标志，向上报 ALARM_LINK_FAIL[本机][下级]。
 */
void app_link_notify_scan_gave_up(void);

/**
 * @brief 缓存下游故障对（自检发现或从告警中学习）
 * @param node_addr 检测到故障的节点地址（告警载荷字节 0）
 * @param down_addr 其失效的直接下级地址（告警载荷字节 1）
 */
void app_link_fault_cache_set(uint8_t node_addr, uint8_t down_addr);

/**
 * @brief 读取缓存的故障对
 * @param p_node_addr 输出：故障检测节点地址（可为 NULL）
 * @param p_down_addr 输出：失效下级地址（可为 NULL）
 * @return true = 缓存有效
 */
bool app_link_fault_cache_get(uint8_t *p_node_addr, uint8_t *p_down_addr);

/**
 * @brief 判断缓存故障是否会阻断指定的心跳目标
 * @param target_addr 心跳目标节点地址
 * @return true = 目标位于已知断链之后，不可达
 */
bool app_link_fault_cache_blocks(uint8_t target_addr);

/**
 * @brief 当缓存故障与给定故障对匹配时清除缓存
 */
void app_link_fault_cache_clear_match(uint8_t node_addr, uint8_t down_addr);

#ifdef __cplusplus
}
#endif

#endif /* APP_LINK_H */
