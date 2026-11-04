/**
 * @file    app_remote_cmd.h
 * @brief   井上节点串口命令控制台
 *
 * @details
 * 井上节点通过调试串口（USART1）接收上位机 ASCII 命令，映射成下行 BFSK 查询帧
 * 发给井下节点；并把井下回传的查询回复 / 告警帧格式化回显到串口。
 *
 * 命令集（换行结束，大小写不敏感）：
 *   v       查询软件/硬件版本号（PROTO_QUERY_VERSION）
 *   t       查询温压数据（PROTO_QUERY_TEMP_PRESS）
 *   b       查询电池电压（PROTO_QUERY_BATTERY）
 *   id <n>  设置本机地址 n（0~14，写入 Flash，重启生效）
 *   h / ?   打印帮助
 *
 * 分层职责：
 *   - mcal_uart 提供字节流接收原语（rx_getc）
 *   - app_remote_cmd 负责行缓冲、命令解析、帧构造/触发
 *   - app_link_request_tx 负责实际的下行发送编排（停解调→发→重启解调）
 *   - app_frame_handler 把上行回包/告警帧回调 app_remote_cmd_on_frame 回显
 *
 * 角色权限：
 *   - id 命令所有节点（井上/中继/井下）均可用，用于现场配置本机地址；
 *   - v / t / b 查询命令仅井上节点（NODE_ROLE_SURFACE）可用。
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

