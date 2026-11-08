/**
 * @file    app_msg_send.h
 * @brief   消息发送模块 - 管理发送缓冲、重传和 ACK 处理
 *
 * 职责描述：
 *   ? 管理待发送帧的缓冲（带重传保护）
 *   ? 记录帧的序列号、发送时间、重试次数
 *   ? 处理 ACK/NACK 通知和超时重传
 *   ? 提供发送状态查询接口
 *   ? 周期检测超时和自动重传
 *
 * 分层关系：
 *   app_frame_handler（帧业务处理）
 *       ↓ 调用
 *   app_msg_send（本模块）← 消息发送管理（包含协议打包 + 调制调用）
 *       ↓ 调用 proto_frame_pack
 *   bsw_proto（协议层打包）
 *       ↓ 调用 bsw_bfsk_mod_send
 *   bsw_bfsk_mod（调制发送）
 *       ↓ 调用硬件
 *   AD9833（调制芯片）
 *
 * 使用流程：
 *   1. app_msg_send_init()           - 初始化模块
 *   2. app_msg_send_frame()          - 发送帧（自动保存）
 *   3. app_msg_send_notify_ack()     - 收到 ACK 时调用
 *   4. app_msg_send_notify_nack()    - 收到 NACK 时调用
 *   5. app_msg_send_tick()           - 周期调用（检测超时）
 *
 * @dependency  bsw_proto.h          (帧结构定义 + 打包函数)
 *              bsw_bfsk_mod.h       (调制发送)
 *
 * @example
 *   // 初始化
 *   app_msg_send_init();
 *
 *   // 发送一个帧（内部使用 5 秒超时）
 *   proto_frame_t frame = {...};
 *   app_msg_send_frame(&frame);
 *
 *   // 在定时器中周期调用（例如每 10ms）
 *   void timer_callback(void) {
 *       app_msg_send_tick(get_tick_count());
 *   }
 */

#ifndef APP_MSG_SEND_H
#define APP_MSG_SEND_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "bsw_proto.h"

/* ========== 返回码定义 ========== */

/**
 * @brief 消息发送模块返回码
 */
typedef enum
{
    MSG_SEND_OK             = 0,    /* 操作成功 */
    MSG_SEND_ERR_BUSY       = -1,   /* 上一个帧还在等待 ACK，缓冲区忙 */
    MSG_SEND_ERR_TIMEOUT    = -2,   /* 重传超时（达到最大重试次数） */
    MSG_SEND_ERR_MOD_FAIL   = -3,   /* 调制器发送失败 */
    MSG_SEND_ERR_NOT_INIT   = -4,   /* 模块未初始化 */
    MSG_SEND_ERR_PARAM      = -5,   /* 参数错误 */
} msg_send_ret_t;

/* ========== 配置常量 ========== */

/**
 * @brief ACK / ALIVE 等待统一超时（毫秒）
 * @details 三种等待共用：等业务帧 ACK、等心跳 ALIVE、ALIVE 后重传的 ACK。
 * @value 4000ms（4 秒）- ACK/ALIVE 帧约 7~9 字节 ≈ 2.26~2.90s（40ms/bit），
 *        留约 1s 余量覆盖对方处理时间、功放预热/冷却与时钟漂移
 */
#define MSG_SEND_DEFAULT_TIMEOUT_MS (4000U)

/* ========== 公共 API ========== */

/**
 * @brief 初始化消息发送模块
 * @return void
 * @note  系统启动时调用一次
 *
 * @details
 * 初始化内容：
 * - 清空缓冲区
 * - 设置模块为就绪状态
 */
void app_msg_send_init(void);

/**
 * @brief 发送一个协议帧（心跳确认制投递保障）
 * @param p_frame 待发送的帧指针
 * @return msg_send_ret_t - 成功返回 MSG_SEND_OK
 *
 * @pre   app_msg_send_init() 已调用
 * @pre   p_frame 指向有效的 proto_frame_t 结构体
 *
 * @details
 * 功能：
 * - 打包帧到内部缓冲区（只暂存，物理发送由 pump 执行）
 * - 进入确认流程（等 ACK，超时时间固定为 MSG_SEND_DEFAULT_TIMEOUT_MS）
 *
 * 超时计时：
 * - 起点：调制器把波形发完回到 IDLE 之后
 * - 等待对象：ACK 或 NACK 回复
 * - 超时处理：发心跳探测 → 无 ALIVE 上报链路故障；
 *   有 ALIVE 重发一次，仍无 ACK 再上报（详见 tick 文档）
 *
 * 失败情况：
 * - MSG_SEND_ERR_BUSY：上一个帧还在确认流程中
 * - MSG_SEND_ERR_NOT_INIT：模块未初始化
 * - MSG_SEND_ERR_PARAM：参数无效（p_frame==NULL）或打包失败
 *
 * 线程安全：仅从主任务调用，不支持中断或多任务并发
 */
msg_send_ret_t app_msg_send_frame(const proto_frame_t *p_frame);

/**
 * @brief 发送 ACK/NACK 帧（无需等待对方的 ACK，不重传）
 * @param p_frame 待发送的 ACK/NACK 帧指针
 * @return msg_send_ret_t - 成功返回 MSG_SEND_OK
 *
 * @pre   app_msg_send_init() 已调用
 * @pre   p_frame 指向有效的 proto_frame_t 结构体
 *
 * @details
 * 功能：
 * - 打包帧并立即发送
 * - 不保存到缓冲区，不等待 ACK
 * - 适用于 ACK/NACK 帧（确认帧本身不需要确认）
 *
 * 与 app_msg_send_frame() 的区别：
 * - 本函数：发完即走，不重传
 * - app_msg_send_frame()：带 ACK 等待和重传保障
 *
 * 失败情况：
 * - MSG_SEND_ERR_MOD_FAIL：调制器拒绝发送
 * - MSG_SEND_ERR_NOT_INIT：模块未初始化
 * - MSG_SEND_ERR_PARAM：参数无效（p_frame==NULL）
 *
 * 线程安全：仅从主任务调用，不支持中断或多任务并发
 */
msg_send_ret_t app_msg_send_ack(const proto_frame_t *p_frame);

/**
 * @brief 通知模块收到了 ACK
 * @return void
 *
 * @details
 * 功能：
 * - 清空缓冲区，重置状态，标记本次传输成功
 *
 * 为什么不带序列号参数：
 * 本模块是停等式（stop-and-wait）单帧缓冲——is_waiting_ack 为真时新的
 * app_msg_send_frame() 直接返回 MSG_SEND_ERR_BUSY，所以任意时刻最多只有
 * 一帧在等 ACK，“这个 ACK 是给谁的”没有歧义。原先用 seq 做匹配，但重传
 * 时 packed_buf 原样重发、seq 不变，迟到的 ACK 与本次的 ACK 在 seq 上本就
 * 无法区分，该检查并不提供实际保护；随线缆帧删除 SEQ 字段一并移除。
 *
 * 何时调用：
 * - app_frame_handler 收到 ACK 帧后调用
 */
void app_msg_send_notify_ack(void);

/**
 * @brief 通知发送模块收到 NACK
 * @details NACK = 帧到达对端但被噪声打坏（CRC 校验失败）：
 *          最多按 2 次 NACK 重传业务帧，封顶后不再重传并丢弃事务
 *          （封顶后的处理逻辑待讨论）。
 */
void app_msg_send_notify_nack(void);

/**
 * @brief 通知发送模块收到心跳 ALIVE 应答
 * @details 仅在"业务帧 ACK 超时 → 已发心跳探测"阶段有效：
 *          发送模块在下一个 tick 重发业务帧一次，若仍无 ACK 则上报链路故障。
 */
void app_msg_send_notify_alive(void);

/**
 * @brief 周期调用此函数检测超时并推进确认流程
 * @param now_tick 当前时刻（毫秒计数）
 * @return void
 *
 * @details
 * 确认流程（无盲重传，心跳确认制）：
 * - 等业务帧 ACK 超时 → 发 ASK_HEARTBEAT 探测，转等 ALIVE
 * - 等 ALIVE 超时 → 确认断链，上报 ALARM_LINK_FAIL
 * - 等 ALIVE 期间收到 ALIVE → 重发业务帧一次，再等 ACK
 * - 重发后仍超时 → 上报 ALARM_LINK_FAIL
 *
 * 调用频率：
 * - 建议每 10-50ms 调用一次
 * - 可从定时器中断或周期任务调用
 * - 不从 ISR 调用（过于耗时）
 *
 * 线程安全：仅从主任务调用
 */
void app_msg_send_tick(uint32_t now_tick);

/**
 * @brief 查询模块是否在等待 ACK
 * @return bool - true 表示缓冲区有帧在等待 ACK，false 表示空闲
 *
 * @details
 * 用途：
 * - 判断是否可以发送下一个帧
 * - 在发送前检查：if (!app_msg_send_is_busy()) { ... }
 *
 * 线程安全：原子读
 */
bool app_msg_send_is_busy(void);

/**
 * @brief 周期驱动暂存帧的物理发送（单帧串行）
 * @param now_tick 当前时刻（ms）
 *
 * @details
 * app_msg_send_frame() 只打包暂存，不立即发送；本函数在调制器回到 IDLE 后
 * 把暂存帧真正发出去，避免背靠背多帧（ACK + 数据/转发）在同一 tick 连续
 * mod_send() 撞调制器忙。由通信周期任务在 bsw_bfsk_mod_run() 之后调用。
 */
void app_msg_send_pump(uint32_t now_tick);

/**
 * @brief 主动上报下游链路失效告警（ALARM_LINK_FAIL）
 * @param down_addr 断裂的下级地址（4bit；地址未知时按 UNKNOWN 低 4 位填充）
 * @return msg_send_ret_t - MSG_SEND_OK = 已暂存等待可靠发出
 *
 * @details
 * 透传拦截场景专用：中继收到需向下转发但下行链路不完整的命令帧，回 ACK 后
 * 经 app_link 观察窗口确认 ACK 已送达，再调用本接口向上级上报断点位置。
 * 与 msg_send_report_link_fail()（发送缓冲 ACK/ALIVE 超时路径）互补。
 *
 * 线程安全：仅从主任务调用
 */
msg_send_ret_t app_msg_send_report_downlink_fail(uint8_t down_addr);

/**
 * @brief 查询是否存在“已打包暂存但尚未物理发出”的帧
 * @return bool - true = 有暂存帧待发送
 */
bool app_msg_send_has_pending(void);

/**
 * @brief 丢弃尚未发出的暂存帧
 * @note 调制器兜底超时 / 复位前调用，避免残留 staged 帧被误发
 */
void app_msg_send_flush(void);

/**
 * @brief 冻结物理发送（暂存帧与等 ACK 帧均保留）
 *
 * @details
 * 冻结后 pump / tick 停止一切物理发送与重传，但缓冲内容保留，
 * 待链路重建后由 app_msg_send_permit() 解冻续传（断点续传）。
 * app_msg_send_ack() 即时通道（ASK_FREQ_PAIR 等握手帧）不受冻结影响。
 *
 * 何时调用：进入 NODE_SCAN 等"绝不可向总线发波形"的状态时
 * （与 bsw_bfsk_mod_stop() 配套使用）。
 */
void app_msg_send_hold(void);

/**
 * @brief 解除冻结，恢复 pump / 重传
 * @note 进入 NODE_LINKED 时调用，与 app_msg_send_hold() 配对
 */
void app_msg_send_permit(void);

/**
 * @brief 获取当前缓冲区中的帧副本（已废弃）
 * @param p_frame 输出指针（未使用）
 * @return msg_send_ret_t - 总是返回 MSG_SEND_ERR_PARAM
 *
 * @deprecated 优化内存后不再保存原始帧，仅保存打包后的字节流
 * @note 此接口已不可用，保留以兼容旧代码
 */
msg_send_ret_t app_msg_send_get_buffered_frame(proto_frame_t *p_frame);

#ifdef __cplusplus
}
#endif

#endif /* APP_MSG_SEND_H */
