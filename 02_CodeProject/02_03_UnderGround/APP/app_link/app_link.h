/**
 * @file    app_link.h
 * @brief   应用层链路管理头文件
 * 
 * @details
 * 负责管理 LINKED 状态的生命周期，并把一帧数据的完整处理拆成三阶段子状态机：
 * - LINK_PHASE_DEMOD   ：解调，接收 BFSK 帧并还原成协议帧
 * - LINK_PHASE_PROCESS ：处理，识别帧类型、业务逻辑处理（含转发/回复）
 * - LINK_PHASE_MOD     ：调制，等待发射机发完回复/转发帧后，重启解调
 * 
 * 架构说明：
 * - 子阶段推进全部在 app_link.c 内部完成，对外只上报 LinkEvent_t（主状态转移）
 * - app_link_get_phase() 只读，供 app_frame_handler 等模块做帧过滤门禁
 */

#ifndef APP_LINK_H
#define APP_LINK_H

#include <stdint.h>
#include <stdbool.h>
#include "bsw_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================ */
/* 子状态定义                                                                     */
/* ============================================================================ */

/**
 * @brief LINKED 状态子阶段（解调 → 处理 → 调制 三阶段流水线）
 */
typedef enum {
    LINK_PHASE_DEMOD = 0,   /*!< 解调：接收 BFSK 帧并还原成协议帧 */
    LINK_PHASE_PROCESS,     /*!< 处理：识别帧类型、业务逻辑处理（含转发/回复） */
    LINK_PHASE_MOD,         /*!< 调制：等发射机发完回到 IDLE，再重启解调 */
    LINK_PHASE_TX_GUARD,    /*!< 发前检测：井上临时开 ADC 测总线能量，静默才允许发送 */
} link_phase_t;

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
 * - 缓存收侧频对与本机地址，启动 BFSK 解调器
 * - 子阶段复位到 LINK_PHASE_DEMOD
 * - LED 显示链接状态
 * 
 * 频点有效性校验：
 * - 无效频点 → 不启动解调器，由 app_link_run() 上报 LINK_EVENT_NEED_LISTEN，
 *   清频点与转 SCAN_LISTEN 由状态机统一执行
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
 *  按子阶段分派（解调 → 处理 → 调制 流水线），跨子阶段执行上行断链检测：
 *  1. LINK_PHASE_DEMOD   ：取解调结果 → 喂协议层 → 还原成帧 → 转 PROCESS
 *  2. LINK_PHASE_PROCESS ：帧业务处理 + 置上行接收标志 → 转 MOD
 *  3. LINK_PHASE_MOD     ：等发射机发完回复/转发帧 → 重启解调 → 转 DEMOD
 *  节点不主动进入 SCAN（扫频，仅由上级 PROTO_CONTROL_SCAN 命令触发），
 *  但可在与上级通信断裂时主动进入 SCAN_LISTEN。
 */
LinkEvent_t app_link_run(uint32_t now_tick);

/* ============================================================================ */
/* 子阶段查询（只读）                                                             */
/* ============================================================================ */

/**
 * @brief 获取当前子阶段
 * @details 供 app_frame_handler 等模块做帧过滤门禁。子阶段推进全部在
 *          app_link.c 内部完成，外部只读
 */
link_phase_t app_link_get_phase(void);

/**
 * @brief 井上节点主动发起一条下行帧（串口命令 → 查询/控制帧）
 * @param frame    待发送帧（dst 应为下级邻居地址）
 * @param now_tick 当前时刻（ms）
 * @return true = 已暂存进入调制阶段；false = 拒绝（非井上/非 LINKED/链路忙/参数空）
 *
 * @details
 * 仅在“解调空闲子阶段（LINK_PHASE_DEMOD）”接纳新下行帧，内部：
 *   停解调（释放 DDS）→ 固定下行发送方向 → app_msg_send_frame 暂存 →
 *   切到 LINK_PHASE_MOD；随后 pump 发出、等调制器回 IDLE、重启解调收上行回包。
 */
bool app_link_request_tx(const proto_frame_t *frame, uint32_t now_tick);

#ifdef __cplusplus
}
#endif

#endif /* APP_LINK_H */
