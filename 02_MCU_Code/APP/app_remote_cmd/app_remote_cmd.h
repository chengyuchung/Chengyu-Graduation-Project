/**
 * @file    app_remote_cmd.h
 * @brief   节点串口命令控制台
 *
 * @details
 * 任意节点都可通过调试串口（USART1）触发本机下行扫频；井上节点还可把查询和
 * 指定远程目标的扫频命令映射成下行 BFSK 帧，并把上行回复/告警格式化回显。
 *
 * 命令集（换行结束，大小写不敏感）：
 *   v       回显本机固件版本号（全节点版本一致，不下发查询帧）
 *   t [n]   查询温压数据（PROTO_QUERY_TEMP_PRESS），n 为目标节点 0~49，缺省=井下底节
 *   b [n]   查询电池电压（PROTO_QUERY_BATTERY），n 同上
 *   f [n]   查询通信频点（PROTO_QUERY_FREQ，上/下行频对），n 同上
 *   s       本机主动扫下行并学习未知下级（任意非底节节点可用）
 *   s <n>   n=本机地址时同上；n 为其他节点时，仅井上可远程下发 PROTO_CONTROL_SCAN
 *   id <n>  设置本机地址 n（1~49，0 为井上保留；写入 Flash，重启生效）
 *   h       全链路心跳巡检（PROTO_QUERY_HEARTBEAT，逐跳 ALIVE 回执）
 *   n       总线噪声监听开关（打印当前能量快照）
 *   ?       打印帮助
 *
 * 查询帧载荷尾部携带 CMD 路由头（kind+目标节点），中继逐跳转发不改写，
 * 回包携带 DATA 路由头（kind+真实来源节点），回显 src 取自路由头。
 *
 * 分层职责：
 *   - mcal_uart 提供字节流接收原语（rx_getc）
 *   - app_remote_cmd 负责行缓冲、命令解析、帧构造/触发
 *   - app_link_request_tx 负责实际的下行发送编排（停解调→发→重启解调）
 *   - app_frame_handler 把上行回包/告警帧回调 app_remote_cmd_on_frame 回显
 *
 * 角色权限：
 *   - id / v / s（本机扫频）命令所有节点均可使用；底节没有下行方向，会明确拒绝本机扫频；
 *   - t / b 查询命令和指定其他节点的远程扫频仅井上节点（NODE_ROLE_SURFACE）可用。
 */

#ifndef APP_REMOTE_CMD_H
#define APP_REMOTE_CMD_H

#include <stdint.h>
#include "bsw_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 控制台初始化（复位行缓冲）
 */
void app_remote_cmd_init(void);

/**
 * @brief 控制台周期驱动
 * @param now_tick 当前时刻（ms）
 * @details 从 mcal_uart RX 环形缓冲取字节累积成行，遇换行解析并触发下行查询。
 *          由通信周期任务调用，每个 tick 把所有已到字节一次性取走。
 */
void app_remote_cmd_run(uint32_t now_tick);

/**
 * @brief 上行回包 / 告警帧回显入口
 * @param p_frame 收到的帧
 * @details 由 app_frame_handler 在井上节点消费上行业务帧时回调，
 *          把帧内容格式化为可读文本经 bsw_log 输出到串口。
 */
void app_remote_cmd_on_frame(const proto_frame_t *p_frame);

#ifdef __cplusplus
}
#endif

#endif /* APP_REMOTE_CMD_H */

