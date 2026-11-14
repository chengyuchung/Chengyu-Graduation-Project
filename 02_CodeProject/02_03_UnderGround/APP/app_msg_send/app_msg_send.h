/**
 * @file    app_msg_send.h
 * @brief   消息发送模块 - 即发即忘的单帧暂存发送
 *
 * 职责：
 *   - 管理单帧暂存缓冲（先打包，待调制器空闲时泵发）
 *   - 握手回复直发通道（ASK_FREQ_PAIR）
 *   - 链路告警组装（ALARM_LINK_FAIL / ALARM_LINK_RESTORE）
 *   - NODE_SCAN 期间的发送冻结（hold/permit，暂存帧保留可续传）
 *
 * 无链路层 ACK/NACK/重传：业务帧即发即忘（fire-and-forget）。
 * 端到端监督由井上主机通过 QUERY_HEARTBEAT / RESPOND_HEARTBEAT
 * 以及逐跳下游存活定时器完成。
 *
 * 分层：
 *   app_frame_handler / app_link / app_remote_cmd
 *       |
 *   app_msg_send（本模块：打包 + 暂存 + 泵发）
 *       | proto_frame_pack
 *   bsw_proto
 *       | bsw_bfsk_mod_send
 *   bsw_bfsk_mod -> AD9833
 *
 * 用法：
 *   1. app_msg_send_init()      - 启动时调用一次
 *   2. app_msg_send_frame()     - 打包并暂存一帧
 *   3. app_msg_send_pump(now)   - 周期性调用（Tx 任务），泵发暂存帧
 */

#ifndef APP_MSG_SEND_H
#define APP_MSG_SEND_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "bsw_proto.h"

/* ========== 返回码 ========== */

/**
 * @brief 消息发送模块返回码
 */
typedef enum
{
    MSG_SEND_OK             = 0,    /* 成功 */
    MSG_SEND_ERR_BUSY       = -1,   /* 暂存缓冲已被另一帧占用 */
    MSG_SEND_ERR_TIMEOUT    = -2,   /* 遗留错误码，未使用（重传机制已移除） */
    MSG_SEND_ERR_MOD_FAIL   = -3,   /* 调制器拒绝 / 频点未锁定 */
    MSG_SEND_ERR_NOT_INIT   = -4,   /* 模块未初始化 */
    MSG_SEND_ERR_PARAM      = -5,   /* 参数错误 / 无上报路径 */
} msg_send_ret_t;

/* ========== 对外接口 ========== */

/**
 * @brief 初始化消息发送模块（启动时调用一次）
 */
void app_msg_send_init(void);

/**
 * @brief 打包并暂存一个协议帧（即发即忘）
 * @param p_frame 待发送帧
 * @return MSG_SEND_OK = 已暂存；物理发送在 app_msg_send_pump() 中完成
 *
 * @details
 * - 仅打包进内部暂存缓冲（不触碰调制器）。
 * - 不等 ACK、不重传：帧一旦泵出即不再管理。
 *
 * 失败情形：
 * - MSG_SEND_ERR_BUSY：已有暂存帧等待泵发
 * - MSG_SEND_ERR_NOT_INIT：模块未初始化
 * - MSG_SEND_ERR_PARAM：p_frame == NULL 或打包失败
 *
 * 线程安全：仅主任务调用
 */
msg_send_ret_t app_msg_send_frame(const proto_frame_t *p_frame);

/**
 * @brief 握手回复直发通道（不暂存、不重传）
 * @param p_frame 立即发出的帧（ASK_FREQ_PAIR）
 * @return MSG_SEND_OK = 已交给调制器
 *
 * @details
 * - 打包后立即发出，绕过暂存缓冲与发送前监听。
 * - 仅供扫频/握手路径使用（对端正以紧凑超时等待）；
 *   业务帧必须走 app_msg_send_frame()。
 *
 * 线程安全：仅主任务调用
 */
msg_send_ret_t app_msg_send_ack(const proto_frame_t *p_frame);

/**
 * @brief 周期性泵发：调制器空闲时物理发出暂存帧
 * @param now_tick 当前时刻（ms）
 *
 * @details
 * 由 Tx 任务在 bsw_bfsk_mod_run() 之后调用。处于冻结（NODE_SCAN）、
 * 调制器忙或频点未锁定状态时，暂存帧保留等待。
 * 成功交给调制器后清空缓冲（即发即忘）。
 */
void app_msg_send_pump(uint32_t now_tick);

/**
 * @brief 上报下行链路故障告警（ALARM_LINK_FAIL）
 * @param down_addr 坏死的下游邻居地址（4 位）
 * @return MSG_SEND_OK = 已暂存等待上行发出
 *
 * @details
 * 载荷打包故障对 (本机节点 << 4) | down_addr。由 app_link 在下游存活
 * 定时器超时、或下行命令被拦截且无可用下行链路时调用。
 * 无上游节点时静默丢弃。
 *
 * 线程安全：仅主任务调用
 */
msg_send_ret_t app_msg_send_report_downlink_fail(uint8_t down_addr);

/**
 * @brief 以显式故障对重报缓存的下行链路故障
 * @param node_addr 最初检出故障的节点（载荷高 4 位）
 * @param down_addr 其坏死的下游邻居（载荷低 4 位）
 * @return MSG_SEND_OK = 已暂存等待上行发出
 *
 * @details
 * 用于 QUERY_HEARTBEAT 到达已缓存下游故障（学自转发的 ALARM_LINK_FAIL）
 * 的中继时：该中继不再继续下转心跳，而是把原始故障对直接重报井上。
 */
msg_send_ret_t app_msg_send_report_downlink_fail_pair(uint8_t node_addr,
                                                      uint8_t down_addr);

/**
 * @brief 上报下行链路恢复告警（ALARM_LINK_RESTORE）
 * @param down_addr 刚重建链路的下游邻居地址（4 位）
 * @return MSG_SEND_OK = 已暂存等待上行发出
 *
 * @details
 * 载荷打包 (本机节点 << 4) | down_addr。节点与此前报死的下游邻居
 * 重建链路后发送；上游中继逐跳转发并清除各自的缓存故障项。
 */
msg_send_ret_t app_msg_send_report_downlink_restore(uint8_t down_addr);

/**
 * @brief 查询是否有暂存帧等待泵发
 * @return true = 有暂存帧
 */
bool app_msg_send_has_pending(void);

/**
 * @brief 丢弃暂存帧（如尚未泵发）
 * @note 在调制器兜底超时/复位路径前调用，避免泵出过期帧
 */
void app_msg_send_flush(void);

/**
 * @brief 冻结物理发送（暂存帧保留，可断点续传）
 *
 * @details
 * 冻结期间泵发停止，但缓冲内容保留至 app_msg_send_permit() 解冻
 * （重建链路后）。直发通道 app_msg_send_ack()（握手帧）不受冻结影响。
 *
 * 调用时机：进入 NODE_SCAN（"禁止发出波形"状态）。
 */
void app_msg_send_hold(void);

/**
 * @brief 解冻发送（与 app_msg_send_hold 成对使用）
 * @note 进入 NODE_LINKED 时调用
 */
void app_msg_send_permit(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MSG_SEND_H */
