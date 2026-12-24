/**
 * @file    app_msg_send.h
 * @brief   消息发送模块 - 即发即忘的单帧暂存 + 同步发送服务
 *
 * 职责：
 *   - 管理单帧暂存缓冲（先打包，由调用方显式启动物理发送）
 *   - ASK_FREQ_PAIR 握手帧覆盖式暂存通道（扫频方广播请求和监听方单播回复）
 *   - 链路告警组装（ALARM_LINK_FAIL / ALARM_LINK_RESTORE）
 *   - 按最终逐跳帧头解析每帧发送方向：DST<本机=UPLINK，DST>本机=DOWNLINK；
 *     方向随 pending 帧保存，try_start 不依赖其他路径留下的历史方向。
 *   - 中央互锁：try_start() 内先停解调再 mod_send（半双工由构造保证）
 *
 * 无链路层 ACK/NACK/重传：业务帧即发即忘（fire-and-forget）。
 * 端到端监督由井上主机通过 QUERY_HEARTBEAT / RESPOND_HEARTBEAT
 * 以及逐跳下游存活定时器完成。
 *
 * 分层：
 *   app_link / app_scan / app_scan_listen（FSM 的 TX 相位）
 *       |
 *   app_msg_send（本模块：打包 + 暂存 + 同步发送）
 *       | proto_frame_pack / app_msg_receive_stop / bsw_bfsk_mod_send
 *   bsw_proto / app_msg_receive / bsw_bfsk_mod -> DAC
 *
 * 用法：
 *   1. app_msg_send_init()        - 启动时调用一次
 *   2. app_msg_send_frame()       - 打包并暂存一帧
 *   3. app_msg_send_try_start()   - TX 相位显式启动物理发送（先停解调）
 *   4. app_msg_send_run(now)      - Fsm 任务每 tick 推进调制器
 *   5. 发完判据：mod IDLE && !app_msg_send_has_pending()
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
 * @return MSG_SEND_OK = 已暂存；物理发送由 app_msg_send_try_start() 启动
 *
 * @details
 * - 打包进内部暂存缓冲（不触碰调制器），同时按最终帧头 DST 解析并保存方向。
 * - 单播 DST<本机选 UPLINK，DST>本机选 DOWNLINK；payload 不参与选频。
 * - 不等 ACK、不重传：帧一旦发出即不再管理。
 *
 * 失败情形：
 * - MSG_SEND_ERR_BUSY：已有暂存帧等待发送
 * - MSG_SEND_ERR_NOT_INIT：模块未初始化
 * - MSG_SEND_ERR_PARAM：空指针、打包失败、本机/SRC/DST 地址非法或非法广播
 *
 * 线程安全：仅 Fsm 任务调用
 */
msg_send_ret_t app_msg_send_frame(const proto_frame_t *p_frame);

/**
 * @brief ASK_FREQ_PAIR 握手帧覆盖式暂存通道（不重传，跳过 LBT）
 * @param p_frame 扫频方广播请求或监听方单播回复
 * @return MSG_SEND_OK = 已暂存，由调用方显式 try_start() 物理发出
 *
 * @details
 * - 覆盖式打包进暂存缓冲，字节流、长度和方向一起替换。
 * - 广播仅允许 ASK_FREQ_PAIR 并选 DOWNLINK；单播回复按 DST 大小选频。
 * - 任何失败均清旧 pending，调用方不得把旧帧当成新握手帧发出。
 * - 业务帧必须走 app_msg_send_frame()。
 *
 * 线程安全：仅 Fsm 任务调用
 */
msg_send_ret_t app_msg_send_ack(const proto_frame_t *p_frame);

/**
 * @brief 尝试启动物理发送（唯一发送启动点，中央互锁）
 * @return true = 已启动发送（暂存缓冲已清空）；false = 未启动（暂存保留）
 *
 * @details
 * 条件：有暂存帧 && 调制器 IDLE && pending 方向对应频对已锁定。
 * 内部顺序：按 pending.tx_dir 覆盖历史方向 → msg_send_load_freq
 *           → app_msg_receive_stop → bsw_bfsk_mod_send。
 * 失败（调制器忙 / 频点未锁定 / mod 拒绝）时暂存及其方向保留，稍后重试；
 * 不会退用另一侧频对。LBT 由 app_link 在调用前编排，握手路径直接调用。
 *
 * 线程安全：仅 Fsm 任务调用
 */
bool app_msg_send_try_start(void);

/**
 * @brief 周期驱动：推进调制器状态机（= bsw_bfsk_mod_run）
 * @param now_tick 当前时刻（ms）
 *
 * @details 由 Fsm 任务每 tick 调用（WARMUP → SENDING → COOLDOWN → IDLE）。
 */
void app_msg_send_run(uint32_t now_tick);

/**
 * @brief 上报下行链路故障告警（ALARM_LINK_FAIL）
 * @param down_addr 坏死的下游邻居地址（8 位，载荷字节 1）
 * @return MSG_SEND_OK = 已暂存等待上行发出
 *
 * @details
 * 载荷打包故障对为 2 字节：字节 0 = 本机节点地址，字节 1 = down_addr。由 app_link 在下游存活
 * 定时器超时、或下行命令被拦截且无可用下行链路时调用。
 * 无上游节点时静默丢弃。
 *
 * 线程安全：仅主任务调用
 */
msg_send_ret_t app_msg_send_report_downlink_fail(uint8_t down_addr);

/**
 * @brief 上报下行链路恢复告警（ALARM_LINK_RESTORE）
 * @param down_addr 刚重建链路的下游邻居地址（8 位，载荷字节 1）
 * @return MSG_SEND_OK = 已暂存等待上行发出
 *
 * @details
 * 载荷打包为 2 字节：字节 0 = 本机节点地址，字节 1 = down_addr。节点与此前报死的下游邻居
 * 重建链路后发送；上游中继逐跳转发并清除各自的缓存故障项。
 */
msg_send_ret_t app_msg_send_report_downlink_restore(uint8_t down_addr);

/**
 * @brief 查询是否有暂存帧等待发送
 * @return true = 有暂存帧
 */
bool app_msg_send_has_pending(void);

/**
 * @brief 丢弃暂存帧（如尚未发出）
 * @note 在调制器兜底超时/复位路径前调用，避免发出过期帧
 */
void app_msg_send_flush(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MSG_SEND_H */
