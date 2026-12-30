/**
 * @file    app_frame_handler.h
 * @brief   帧业务处理层 - 独立处理各类协议帧
 *
 * 处理流程（单一职责）：
 *   接收帧 → 判断类型 → 执行业务逻辑 → 组装回复帧 → 调制发送 → 返回结果
 *
 * 职责分工：
 *   - 接收协议层解析好的帧对象（proto_frame_t）
 *   - 根据帧类型分发到对应的处理函数
 *   - 处理具体业务逻辑（版本查询、温压查询、控制命令等）
 *   - 构造所有回复帧
 *   - 内部调用调制器发送所有回复帧
 *   - 返回处理结果
 *
 * 分层关系：
 *   app_node_fsm（状态机）
 *       ↓ 调用
 *   app_frame_handler（帧业务处理）← 本模块
 *       ↓ 使用
 *   bsw_proto（协议帧打包/解包）
 *   bsw_bfsk_mod（调制发送）
 *
 * @dependency  bsw_proto.h        (帧结构定义)
 *              bsw_version.h      (版本信息)
 *              bsw_node_id.h      (节点地址)
 *              bsw_bfsk_mod.h     (调制发送)
 *
 * @usage
 *   // 初始化
 *   app_frame_handler_init();
 *   
 *   // 在 app_node_fsm 中接收到帧后调用
 *   // 此函数内部完成：业务处理 → 组装回复帧 → 发送 → 返回
 *   proto_frame_t frame;
 *   proto_rx_take_frame(&frame);
 *   frame_handler_ret_t ret = app_frame_handler_dispatch(&frame, now_tick, NULL);
 */

#ifndef APP_FRAME_HANDLER_H
#define APP_FRAME_HANDLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "bsw_proto.h"

/* ========== 返回码 ========== */

typedef enum {
    FRAME_HANDLER_OK                = 0,   /* 处理成功 */
    FRAME_HANDLER_ERR_ADDR_MISMATCH = -1,  /* 地址不匹配 */
    FRAME_HANDLER_ERR_UNKNOWN_TYPE  = -2,  /* 未知帧类型 */
    FRAME_HANDLER_ERR_SEND_FAIL     = -3,  /* 发送失败 */
    FRAME_HANDLER_ERR_PARAM         = -4,  /* 参数错误 */
    FRAME_HANDLER_ERR_ROLE_MISMATCH = -5,  /* 角色与帧类型不匹配（业务帧被错误节点类型受理） */
} frame_handler_ret_t;

/* ========== 路由信息 ========== */

/**
 * @brief 帧路由信息（供 app_link 做业务路由与下行存活判定）
 * @details 由 app_frame_handler_dispatch 依据帧地址填写：
 *  - from_uplink：来源是否上行（src < local）
 *  - to_uplink  ：发送去向是否上行（发出去的帧 dst < local）
 *  地址越小越靠井上。实际物理发送频对由 app_msg_send 按最终帧头再次解析，
 *  并随 pending 帧保存；本结构不再承担发送方向切换的最终保证。
 */
typedef struct {
    uint8_t from_uplink;  /*!< 1 = 来自上行（上级），0 = 来自下行（下级） */
    uint8_t to_uplink;    /*!< 1 = 发往上行（上级），0 = 发往下行（下级） */
    uint8_t forwarded;    /*!< 1 = 本帧做了跨侧透传（业务路由记录；接收侧始终双通道） */
    uint8_t link_fail_down; /*!< 1 = 下行断链拦截：需 app_link 观察后向上回 ALARM_LINK_FAIL */
} frame_handler_route_t;

/* ========== 公共 API ========== */

/**
 * @brief   初始化帧处理器
 * @note    在系统启动时调用
 */
void app_frame_handler_init(void);

/**
 * @brief   分发帧到对应处理函数
 * @param   frame     待处理的帧对象
 * @param   now_tick  当前系统时刻（ms）
 * @param   p_route   输出：帧路由信息（可为 NULL，不填则不关心路由）
 * @return  处理结果
 * @note    根据 frame->type_info.type 分发到具体处理函数
 * @note    为什么时刻由调用方传入：全工程统一约定时基由最外层注入，
 *          这样 HAL_GetTick 与 FreeRTOS xTaskGetTickCount 可以一处切换，
 *          帧处理器内部不得自行取时基
 */
frame_handler_ret_t app_frame_handler_dispatch(const proto_frame_t *frame,
                                              uint32_t now_tick,
                                              frame_handler_route_t *p_route);

/**
 * @brief   本地查询回显：目标为本机时复用查询处理表，从本机传感器/频对组 RESPOND
 * @param   msg_num       查询子类型（proto_query_msg_t）
 * @param   p_reply_buf   输出：RESPOND 帧缓冲（至少 1 帧容量）
 * @param   p_reply_count 输出：回复帧数（0 = 数据无效不回复，与远端查询门禁一致）
 * @return  FRAME_HANDLER_OK / FRAME_HANDLER_ERR_PARAM / FRAME_HANDLER_ERR_UNKNOWN_TYPE
 * @note    仅组帧不发送、不经总线，由调用方本地回显（井上 t/b/f 0 查自身温压/电量/频点）。
 *          数据有效性门禁与远端查询完全一致（复用同一查询处理表）。
 */
frame_handler_ret_t app_frame_handler_local_query(uint8_t msg_num,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count);

#ifdef __cplusplus
}
#endif

#endif /* APP_FRAME_HANDLER_H */
