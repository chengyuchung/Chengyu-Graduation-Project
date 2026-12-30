/**
 * @file    app_frame_handler.c
 * @brief   帧业务处理层 - 实现
 *
 * 处理流程（单一流程）：
 *   接收帧 → 判断类型 → 执行业务逻辑 → 组装回复帧 → 调制发送 → 返回结果
 *
 * 架构设计：
 *   - 顶层分发：使用 switch 按帧类型（4 种稳定类型）分发
 *   - 子类型处理：使用函数表模式，便于扩展和单元测试
 *   - 每个子类型处理函数独立，职责清晰
 *
 * 当前实现状态：
 *   - _handle_query_frame()    QUERY 类型查询处理（函数表，4 项）
 *     - PROTO_QUERY_TEMP_PRESS 温压查询（已完成）
 *     - PROTO_QUERY_BATTERY    电池查询（已完成：INA226 采集 + 快照门禁）
 *     - PROTO_QUERY_FREQ       通信频点查询（已完成）
 *     - PROTO_QUERY_HEARTBEAT  心跳巡检（已完成：目标节点回 RESPOND_HEARTBEAT）
 *     - 原 PROTO_QUERY_FAULT 故障查询已废弃（帧 ID 0x2 不得复用）
 *
 *   - _handle_control_frame()  CONTROL 类型控制帧（函数表，1 项）
 *     - PROTO_CONTROL_SCAN             无线远程命令目标本机进入扫频（串口另有本机入口）
 *     - 原 SET_SLEEP_DUR/SLEEP/WAKE/SET_TEMP_THRESH/SET_PRESS_THRESH 已废弃
 *       （帧 ID 0x0~0x4 不得复用）
 *
 *   - _handle_ask_frame()      ASK 类型握手帧（函数表，1 项）
 *     - PROTO_ASK_FREQ_PAIR    频点确认（已完成）
 *     - 旧 HEARTBEAT/ALIVE/ACK/NACK 已随链路层重传机制移除（业务帧 fire-and-forget）
 *
 *   - RESPOND 类型（含 RESPOND_HEARTBEAT）无本地处理函数：
 *     - 中继在 dispatch 透传分支逐跳上行转发
 *     - 井上经角色门控交 app_remote_cmd 显示
 *
 *   - _handle_alarm_frame()    ALARM 类型警报帧（函数表，2 项）
 *     - PROTO_ALARM_LINK_FAIL    链路失败告警（断点上报）
 *     - PROTO_ALARM_LINK_RESTORE 链路恢复告警（断链重建后上报）
 *     - 原 LOW_BATT/TEMP_OVER/PRESS_OVER/SENSOR_FAULT 主动告警已废弃
 *       （节点未切上行频点时无法主动上行，改由井上按需查询）
 *
 * @dependency  app_frame_handler.h
 *              bsw_proto.h
 *              bsw_node_id.h
 *              app_sensor.h
 *              bsw_bfsk_mod.h
 */

#include "app_frame_handler.h"

#include <string.h>
#include "main.h"
#include "bsw_proto.h"
#include "bsw_node_id.h"
#include "bsw_log.h"
#include "app_sensor.h"
#include "app_msg_send.h"
#include "app_msg_freq.h"
#include "app_link.h"
#include "app_node_fsm.h"
#include "app_scan_listen.h"
#include "app_scan.h"
#include "app_remote_cmd.h"

/* ========== 配置宏定义 ========== */

/** 温压数据有效性检查 - 至少一个传感器有效 */
#define APP_SENSOR_MIN_VALID_COUNT          (1U)

/** 单次调度最多组装的回复帧数（数据回复帧） */
#define APP_FRAME_HANDLER_MAX_REPLY_FRAMES  (2U)

/** ASK_FREQ_PAIR 载荷长度：无载荷（半周期法用扫频确认频点解调，解出合法帧即频点正确） */
#define APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE    (0U)

/* ========== 内部类型定义 ========== */

/**
 * @brief QUERY 子类型处理函数原型
 * @param frame 接收到的查询帧
 * @param p_reply_buf 回复帧缓冲区（可能需要1-2个帧）
 * @param p_reply_count 输出：实际需要回复的帧数量
 * @return 处理结果
 */
typedef frame_handler_ret_t (*query_handler_t)(const proto_frame_t *frame,
                                               proto_frame_t *p_reply_buf,
                                               uint8_t *p_reply_count);

/**
 * @brief QUERY 处理表项
 */
typedef struct
{
    uint8_t msg_num;                /**< 子类型编号（proto_query_msg_t）*/
    query_handler_t handler;        /**< 处理函数 */
    const char *p_name;             /**< 名称（调试用）*/
} QueryHandlerEntry_t;

/**
 * @brief ASK 子类型处理函数原型
 * @param frame 接收到的 ASK 帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：实际需要回复的帧数量
 * @return 处理结果
 */
typedef frame_handler_ret_t (*ask_handler_t)(const proto_frame_t *frame,
                                             proto_frame_t *p_reply_buf,
                                             uint8_t *p_reply_count);

/**
 * @brief ASK 处理表项
 */
typedef struct
{
    uint8_t msg_num;                /**< 子类型编号（proto_ask_msg_t）*/
    ask_handler_t handler;          /**< 处理函数 */
    const char *p_name;             /**< 名称（调试用）*/
} AskHandlerEntry_t;

/**
 * @brief CONTROL 子类型处理函数原型
 * @param frame 接收到的控制帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：实际需要回复的帧数量
 * @return 处理结果
 */
typedef frame_handler_ret_t (*control_handler_t)(const proto_frame_t *frame,
                                                 proto_frame_t *p_reply_buf,
                                                 uint8_t *p_reply_count);

/**
 * @brief CONTROL 处理表项
 */
typedef struct
{
    uint8_t msg_num;                /**< 子类型编号（proto_control_msg_t）*/
    control_handler_t handler;      /**< 处理函数 */
    const char *p_name;             /**< 名称（调试用）*/
} ControlHandlerEntry_t;

/**
 * @brief ALARM 子类型处理函数原型
 * @param frame 接收到的警报帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：实际需要回复的帧数量
 * @return 处理结果
 */
typedef frame_handler_ret_t (*alarm_handler_t)(const proto_frame_t *frame,
                                               proto_frame_t *p_reply_buf,
                                               uint8_t *p_reply_count);

/**
 * @brief ALARM 处理表项
 */
typedef struct
{
    uint8_t msg_num;                /**< 子类型编号（proto_alarm_msg_t）*/
    alarm_handler_t handler;        /**< 处理函数 */
    const char *p_name;             /**< 名称（调试用）*/
} AlarmHandlerEntry_t;

/* ========== 内部函数声明 ========== */

static frame_handler_ret_t _handle_query_frame(const proto_frame_t *frame,
                                               proto_frame_t *p_reply_buf,
                                               uint8_t *p_reply_count);
static frame_handler_ret_t _handle_control_frame(const proto_frame_t *frame,
                                                 proto_frame_t *p_reply_buf,
                                                 uint8_t *p_reply_count);
static frame_handler_ret_t _handle_ask_frame(const proto_frame_t *frame,
                                             proto_frame_t *p_reply_buf,
                                             uint8_t *p_reply_count);
static frame_handler_ret_t _handle_alarm_frame(const proto_frame_t *frame,
                                               proto_frame_t *p_reply_buf,
                                               uint8_t *p_reply_count);

/* QUERY 子类型处理 */
static frame_handler_ret_t _handle_query_temp_press(const proto_frame_t *frame,
                                                    proto_frame_t *p_reply_buf,
                                                    uint8_t *p_reply_count);
static frame_handler_ret_t _handle_query_battery(const proto_frame_t *frame,
                                                 proto_frame_t *p_reply_buf,
                                                 uint8_t *p_reply_count);
static frame_handler_ret_t _handle_query_freq(const proto_frame_t *frame,
                                              proto_frame_t *p_reply_buf,
                                              uint8_t *p_reply_count);
static frame_handler_ret_t _handle_query_heartbeat(const proto_frame_t *frame,
                                                   proto_frame_t *p_reply_buf,
                                                   uint8_t *p_reply_count);

/* ASK 子类型处理 */
static frame_handler_ret_t _handle_ask_freq_pair(const proto_frame_t *frame,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count);

/* CONTROL 子类型处理 */
static frame_handler_ret_t _handle_control_scan(const proto_frame_t *frame,
                                                proto_frame_t *p_reply_buf,
                                                uint8_t *p_reply_count);

/* ALARM 子类型处理 */
static frame_handler_ret_t _handle_alarm_link_fail(const proto_frame_t *frame,
                                                    proto_frame_t *p_reply_buf,
                                                    uint8_t *p_reply_count);
static frame_handler_ret_t _handle_alarm_link_restore(const proto_frame_t *frame,
                                                      proto_frame_t *p_reply_buf,
                                                      uint8_t *p_reply_count);

/* 通用辅助函数 */
static bool _is_handshake_reply_frame(const proto_frame_t *p_frame);
static bool _is_forwardable_frame(const proto_frame_t *p_frame);
static frame_handler_ret_t _send_frames(const proto_frame_t *p_frames, uint8_t count);

/* 心跳逐跳 alive（中继分支） */
static frame_handler_ret_t _handle_relay_heartbeat(const proto_frame_t *p_frame,
                                                   uint8_t local_addr,
                                                   frame_handler_route_t *p_route);
static void _build_link_fail_alarm(proto_frame_t *p_alarm, uint8_t dst_addr,
                                   uint8_t src_addr, uint8_t node_addr,
                                   uint8_t down_addr);

/* ========== QUERY 处理函数表 ========== */

/**
 * @brief QUERY 子类型处理表
 * @note 新增 QUERY 子类型时，在此表添加一项即可，无需修改 _handle_query_frame()
 */
static const QueryHandlerEntry_t s_query_handler_table[] =
{
    /* 消息号, 处理函数, 名称 */
    { PROTO_QUERY_TEMP_PRESS,  _handle_query_temp_press,       "TEMP_PRESS" },
    { PROTO_QUERY_BATTERY,     _handle_query_battery,          "BATTERY" },
    { PROTO_QUERY_FREQ,        _handle_query_freq,             "FREQ" },
    { PROTO_QUERY_HEARTBEAT,   _handle_query_heartbeat,        "HEARTBEAT" },
};

#define QUERY_HANDLER_TABLE_SIZE  (sizeof(s_query_handler_table) / sizeof(s_query_handler_table[0]))

/* ========== ASK 处理函数表 ========== */

/**
 * @brief ASK 子类型处理表
 * @note 仅保留握手帧 FREQ_PAIR；旧心跳/ACK/NACK 已随链路层重传机制移除
 */
static const AskHandlerEntry_t s_ask_handler_table[] =
{
    /* 消息号, 处理函数, 名称 */
    { PROTO_ASK_FREQ_PAIR,    _handle_ask_freq_pair, "FREQ_PAIR" },
};

#define ASK_HANDLER_TABLE_SIZE  (sizeof(s_ask_handler_table) / sizeof(s_ask_handler_table[0]))

/* ========== CONTROL 处理函数表 ========== */

/**
 * @brief CONTROL 子类型处理表
 * @note 新增 CONTROL 子类型时，在此表添加一项即可，无需修改 _handle_control_frame()
 */
static const ControlHandlerEntry_t s_control_handler_table[] =
{
    /* 消息号, 处理函数, 名称 */
    { PROTO_CONTROL_SCAN,               _handle_control_scan,               "SCAN" },
};

#define CONTROL_HANDLER_TABLE_SIZE  (sizeof(s_control_handler_table) / sizeof(s_control_handler_table[0]))

/* ========== ALARM 处理函数表 ========== */

/**
 * @brief ALARM 子类型处理表
 * @note 新增 ALARM 子类型时，在此表添加一项即可，无需修改 _handle_alarm_frame()
 */
static const AlarmHandlerEntry_t s_alarm_handler_table[] =
{
    /* 消息号, 处理函数, 名称 */
    { PROTO_ALARM_LINK_FAIL,     _handle_alarm_link_fail,        "LINK_FAIL" },
    { PROTO_ALARM_LINK_RESTORE,  _handle_alarm_link_restore,     "LINK_RESTORE" },
};

#define ALARM_HANDLER_TABLE_SIZE  (sizeof(s_alarm_handler_table) / sizeof(s_alarm_handler_table[0]))

/* ========== 模块私有状态 ========== */

/**
 * @brief 本次 dispatch 的系统时刻（ms）
 * @details 由各处理函数共享读取。之所以不逐个加 now_tick 形参：
 *          处理函数走函数表分发，签名必须统一，改一个就要改全部。
 */
static uint32_t s_now_tick = 0;

/* ========== 公共 API 实现 ========== */

void app_frame_handler_init(void)
{
    /* 当前无需要初始化的内容（各 BSW 模块自己负责 init）*/
}

frame_handler_ret_t app_frame_handler_local_query(uint8_t msg_num,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count)
{
    if ((p_reply_buf == NULL) || (p_reply_count == NULL))
    {
        return FRAME_HANDLER_ERR_PARAM;
    }
    *p_reply_count = 0;

    /* 构造一条"发往本机"的查询帧，复用查询处理表从本机数据组 RESPOND。
     * 处理函数以 frame->addr.src 作回复 dst、bsw_node_id_get() 作来源，
     * 本机查询两者皆本机地址。仅组帧不发送，由调用方本地回显（AUD-023）。 */
    proto_frame_t query;
    memset(&query, 0, sizeof(query));
    query.addr.dst          = bsw_node_id_get();
    query.addr.src          = bsw_node_id_get();
    query.type_info.type    = PROTO_TYPE_QUERY;
    query.type_info.msg_num = msg_num;
    query.payload_len       = PROTO_CMD_PAYLOAD_SIZE;
    query.payload[0]        = bsw_node_id_get();

    return _handle_query_frame(&query, p_reply_buf, p_reply_count);
}

frame_handler_ret_t app_frame_handler_dispatch(const proto_frame_t *frame,
                                              uint32_t now_tick,
                                              frame_handler_route_t *p_route)
{
    if (frame == NULL)
    {
        return FRAME_HANDLER_ERR_PARAM;
    }

    /* 路由信息默认清零；仅当调用方传入非 NULL 时才填充，
     * 避免 app_scan / app_scan_listen 等不关心路由的调用点误读 */
    if (p_route != NULL)
    {
        p_route->from_uplink    = 0U;
        p_route->to_uplink      = 0U;
        p_route->forwarded      = 0U;
        p_route->link_fail_down = 0U;
    }

    /* 记录本次分发时刻，供各处理函数读取 */
    s_now_tick = now_tick;
    
    /* 地址过滤：
     * 1. 目的地址 == 本机地址（单播）
     * 2. 目的地址 == 广播地址（0x7F）且本机正处于握手期（NODE_SCAN / NODE_SCAN_LISTEN）
     * 
     * 为什么按主状态而不是“邻居地址是否已知”判定：广播只用于握手期的
     * ASK_FREQ_PAIR（扫频方此时还不知道对端地址），建链后一律单播；用状态做
     * 门禁语义明确，也避免中继某一侧邻居未学到时长期敞开广播口子
     */
    uint8_t local_addr = bsw_node_id_get();
    bool accept = (frame->addr.dst == local_addr);
    
    if (!accept && (frame->addr.dst == BSW_NODE_ADDR_BROADCAST))
    {
        node_state_t gate_state = app_node_fsm_get_state();
        accept = (gate_state == NODE_SCAN) || (gate_state == NODE_SCAN_LISTEN);
    }
    
    if (!accept)
    {
        return FRAME_HANDLER_ERR_ADDR_MISMATCH;
    }

    /* 过滤通过：记录来源方向（地址越小越靠井上） */
    if (p_route != NULL)
    {
        p_route->from_uplink = (frame->addr.src < local_addr) ? 1U : 0U;
    }
    
    /* 中继跨侧分支：仅中继、且为业务帧（QUERY/CONTROL/RESPOND/ALARM）时进入。
     * 命令帧（QUERY/CONTROL）用载荷首字节判定：payload[0]=本机 → 本地业务处理
     * （落到下方分发）；其余（目标非本机 / RESPOND / ALARM）→ 跨侧透传，
     * 帧头 dst/src 逐跳改写，payload[0]（端到端地址）原样保留不丢失。
     * 端点节点不进入此分支。 */
    if (app_node_fsm_is_relay() && _is_forwardable_frame(frame))
    {
        bool is_local_cmd = false;
        if ((frame->type_info.type == PROTO_TYPE_QUERY)
            || (frame->type_info.type == PROTO_TYPE_CONTROL))
        {
            is_local_cmd = (frame->payload_len > 0U)
                        && (frame->payload[0] == local_addr);
        }

        if (!is_local_cmd)
        {
            bool from_up = (frame->addr.src < local_addr);

            /* 逐跳存活确认帧：逐跳消费，不再继续上行。
             * 该帧 dst 即直接上级（本机），收到即完成本跳存活证明
             * （存活定时器取消由 app_link 依据 src 方向统一处理） */
            if ((frame->type_info.type == PROTO_TYPE_RESPOND)
                && (frame->type_info.msg_num == PROTO_RESPOND_HEARTBEAT_ALIVE))
            {
                return FRAME_HANDLER_OK;
            }

            /* 心跳巡检（逐跳 alive）：先回 ALIVE 给上级，再决定下转。
             * 必须先于 ① 判定：下行不可用 / 故障缓存命中时 ALIVE 仍要回
             * （确认"上级<->本机"一跳正常），故障改由跟随帧上报 */
            if (from_up
                && (frame->type_info.type == PROTO_TYPE_QUERY)
                && (frame->type_info.msg_num == PROTO_QUERY_HEARTBEAT)
                && (frame->payload_len >= PROTO_CMD_PAYLOAD_SIZE))
            {
                return _handle_relay_heartbeat(frame, local_addr, p_route);
            }

            /* ① 下行断链拦截：命令来自上游、需要向下转发，但下行链路不完整
             *    （下级地址未知 或 下行频点未锁定）→ 不能下发（下发必失败静默丢帧），
             *    通过路由标记让 app_link 立即向上报 ALARM_LINK_FAIL（fire-and-forget） */
            if (from_up
                && (!bsw_node_id_has_downstream()
                    || !app_msg_freq_is_locked(app_msg_freq_downlink())))
            {
                if (p_route != NULL)
                {
                    p_route->link_fail_down = 1U;
                }
                return FRAME_HANDLER_OK;
            }

            /* ② 转发到对侧邻居：dst=对侧地址、src=本机（fire-and-forget，无 ACK） */
            bool has_peer = from_up ? bsw_node_id_has_downstream() : bsw_node_id_has_upstream();
            if (has_peer)
            {
                /* 向上转发的 ALARM：学习/清除故障缓存（供后续心跳捷径使用） */
                if ((!from_up)
                    && (frame->type_info.type == PROTO_TYPE_ALARM)
                    && (frame->payload_len >= PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE))
                {
                    uint8_t f_node = frame->payload[0];
                    uint8_t f_down = frame->payload[1];

                    if (frame->type_info.msg_num == PROTO_ALARM_LINK_FAIL)
                    {
                        /* UNKNOWN 表示扫描方未发现新下级：结果仍恢复偷看，但不能把
                         * [node,0xFF] 学成普通节点故障缓存，否则后续真实 RESTORE 无法匹配。 */
                        if (f_down != BSW_NODE_ADDR_UNKNOWN)
                        {
                            app_link_fault_cache_set(f_node, f_down);
                        }
                        app_link_peek_resume();
                    }
                    else if (frame->type_info.msg_num == PROTO_ALARM_LINK_RESTORE)
                    {
                        app_link_fault_cache_clear_match(f_node, f_down);
                        app_link_peek_resume();  /* 下行扫频结果帧经过：恢复 ADC 偷看 */
                    }
                }

                proto_frame_t fwd_frame = *frame;

                fwd_frame.addr.dst = from_up ? bsw_node_id_get_downstream()
                                             : bsw_node_id_get_upstream();
                fwd_frame.addr.src = local_addr;

                app_msg_freq_set_tx_dir(from_up ? APP_FREQ_DIR_DOWNLINK : APP_FREQ_DIR_UPLINK);
                if (app_msg_send_frame(&fwd_frame) != MSG_SEND_OK)
                {
                    return FRAME_HANDLER_ERR_SEND_FAIL;
                }

                if (p_route != NULL)
                {
                    p_route->to_uplink = from_up ? 0U : 1U;  /* 转发侧（与来源相反） */
                    p_route->forwarded = 1U;
                }

                /* 向下转发扫频命令成功：抑制本机 ADC 偷看，防把下级受命扫频
                 * 误判为上级扫频而抢先回落 SCAN_LISTEN（ABCD 链型误触发）。
                 * 结果帧上行经过本机时恢复（见上方 ALARM 分支）；丢失则超时自动恢复。 */
                if (from_up
                    && (frame->type_info.type == PROTO_TYPE_CONTROL)
                    && (frame->type_info.msg_num == PROTO_CONTROL_SCAN))
                {
                    app_link_peek_suppress(now_tick);
                }
            }

            return FRAME_HANDLER_OK;
        }
        /* is_local_cmd：落到下方本地业务处理（与井下同一路径） */
    }

    /* 端点路由保护：命令帧（QUERY/CONTROL）目标非本机的帧不应到达端点，丢弃 */
    {
        if (((frame->type_info.type == PROTO_TYPE_QUERY)
             || (frame->type_info.type == PROTO_TYPE_CONTROL))
            && (frame->payload_len > 0U)
            && (frame->payload[0] != local_addr))
        {
            return FRAME_HANDLER_ERR_ADDR_MISMATCH;
        }
    }

    /* 角色门禁：业务帧只允许对应端点节点受理（中继已在上方透传分支 return）。 */
    node_role_t role = app_node_fsm_get_role();

    if (role == NODE_ROLE_SURFACE)
    {
        /* 井上端点消费上行回包/告警；目标是本机的 CONTROL_SCAN 也允许落到
         * 业务分发，使无线与串口本机扫频入口行为一致。其他 QUERY/CONTROL 拒绝。 */
        if ((frame->type_info.type == PROTO_TYPE_RESPOND)
            || (frame->type_info.type == PROTO_TYPE_ALARM))
        {
            app_remote_cmd_on_frame(frame);
            return FRAME_HANDLER_OK;
        }

        if ((frame->type_info.type == PROTO_TYPE_QUERY)
            || ((frame->type_info.type == PROTO_TYPE_CONTROL)
                && (frame->type_info.msg_num != PROTO_CONTROL_SCAN)))
        {
            return FRAME_HANDLER_ERR_ROLE_MISMATCH;
        }
        /* CONTROL_SCAN 与 ASK 帧继续走下方正常分发 */
    }
    else if (role == NODE_ROLE_UNDERGROUND)
    {
        /* 井下端点：QUERY/CONTROL 生成本机业务数据回包，ALARM 不应收到 */
        if (frame->type_info.type == PROTO_TYPE_ALARM)
        {
            return FRAME_HANDLER_ERR_ROLE_MISMATCH;
        }
        /* QUERY/CONTROL/ASK 继续走下方正常分发 */
    }
    else
    {
        /* 中继本地命令（CMD 路由头目标=本机，透传分支已放行）：
         * 与井下同路径进入业务分发；ALARM 不应由查询链路收到 */
        if (frame->type_info.type == PROTO_TYPE_ALARM)
        {
            return FRAME_HANDLER_ERR_ROLE_MISMATCH;
        }
        /* QUERY/CONTROL/ASK 继续走下方正常分发 */
    }

    /* 准备回复帧缓冲区 */
    proto_frame_t reply_buf[APP_FRAME_HANDLER_MAX_REPLY_FRAMES];
    uint8_t reply_count = 0;
    frame_handler_ret_t ret;
    
    /* 根据帧类型分发 */
    switch (frame->type_info.type)
    {
        case PROTO_TYPE_QUERY:
            ret = _handle_query_frame(frame, reply_buf, &reply_count);
            break;
            
        case PROTO_TYPE_CONTROL:
            ret = _handle_control_frame(frame, reply_buf, &reply_count);
            break;
            
        case PROTO_TYPE_ASK:
            ret = _handle_ask_frame(frame, reply_buf, &reply_count);
            break;
            
        case PROTO_TYPE_ALARM:
            ret = _handle_alarm_frame(frame, reply_buf, &reply_count);
            break;
            
        default:
            return FRAME_HANDLER_ERR_UNKNOWN_TYPE;
    }
    
    /* 如果业务处理成功且有需要发送的回复帧，则发送 */
    if (ret == FRAME_HANDLER_OK && reply_count > 0)
    {
        ret = _send_frames(reply_buf, reply_count);

        /* 发送后记录去向方向（按实际发出去的帧 dst 判定） */
        if (p_route != NULL)
        {
            p_route->to_uplink = (reply_buf[0].addr.dst < local_addr) ? 1U : 0U;
        }
    }
    
    return ret;
}

/* ========== QUERY 类型帧处理 ========== */

/**
 * @brief 处理 QUERY 类型帧 - 使用函数表模式
 * @param frame 查询帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 为什么用函数表：
 * 1. 添加新 QUERY 子类型时只需在表中添加，无需修改此函数
 * 2. 每个子类型处理逻辑独立，便于单元测试
 * 3. 表项集中管理，便于查看所有支持的查询类型
 */
static frame_handler_ret_t _handle_query_frame(const proto_frame_t *frame,
                                               proto_frame_t *p_reply_buf,
                                               uint8_t *p_reply_count)
{
    /* 在处理表中查找对应的处理函数 */
    for (uint16_t i = 0; i < QUERY_HANDLER_TABLE_SIZE; i++)
    {
        if (s_query_handler_table[i].msg_num == frame->type_info.msg_num)
        {
            return s_query_handler_table[i].handler(frame, p_reply_buf, p_reply_count);
        }
    }
    
    /* 未找到对应的处理函数 */
    return FRAME_HANDLER_ERR_UNKNOWN_TYPE;
}

/**
 * @brief 处理温压查询
 * @param frame 查询帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 流程（fire-and-forget）：
 * 1. 读取传感器数据
 * 2. 检查有效性（至少一个传感器有效）
 * 3. 组装温压数据帧（无 ACK，井上由查询超时兜底）
 */
static frame_handler_ret_t _handle_query_temp_press(const proto_frame_t *frame,
                                                    proto_frame_t *p_reply_buf,
                                                    uint8_t *p_reply_count)
{
    /* 读取传感器数据 */
    app_sensor_data_t sensor_data;
    if (app_sensor_get_data(&sensor_data) != 0)
    {
        return FRAME_HANDLER_ERR_PARAM;
    }
    
    /* 检查数据有效性：至少温度或气压之一有效才回复 */
    if (!sensor_data.temp_valid && !sensor_data.press_valid)
    {
        /* 两个传感器都失败：fire-and-forget 下不回复任何帧（无 NACK），
         * 井上由查询超时兜底感知 */
        bsw_log("[FRAME_HANDLER] WARN temp/press query: all sensors invalid, no reply\r\n");
        *p_reply_count = 0;
        return FRAME_HANDLER_OK;
    }
    
    /* 温压数据帧（RESPOND 类型，payload 首字节=真实来源）*/
    proto_frame_t *p_data_frame = &p_reply_buf[0];
    p_data_frame->addr.dst = frame->addr.src;  /* 回复给查询方（下一跳）*/
    p_data_frame->addr.src = bsw_node_id_get();
    p_data_frame->type_info.type = PROTO_TYPE_RESPOND;
    p_data_frame->type_info.msg_num = PROTO_RESPOND_TEMP_PRESS;
    p_data_frame->payload_len = PROTO_RESPOND_TEMP_PRESS_PAYLOAD_SIZE;  /* 5 */
    
    /* 打包温压数据（小端格式）*/
    int16_t  temp = sensor_data.temp_valid ? sensor_data.temperature_centi_c : 0;
    uint16_t pkpa = sensor_data.press_valid ? sensor_data.pressure_kpa : 0u;

    p_data_frame->payload[0] = bsw_node_id_get();   /* 真实来源节点 */
    p_data_frame->payload[1] = (uint8_t)((temp >> 0) & 0xFFU);
    p_data_frame->payload[2] = (uint8_t)((temp >> 8) & 0xFFU);
    p_data_frame->payload[3] = (uint8_t)(pkpa & 0xFFU);
    p_data_frame->payload[4] = (uint8_t)((pkpa >> 8) & 0xFFU);

    *p_reply_count = 1;  /* 仅数据帧 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理电池查询（INA226 采集，快照门禁）
 * @param frame 查询帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 *
 * @details
 * 处理流程（与温压查询同模式）：
 * 1. 读取传感器快照（app_sensor 周期采集 INA226，V→pct 线性换算已在采集侧完成）
 * 2. 检查 batt_valid：无效时不回复任何帧（fire-and-forget，井上由查询超时兜底），
 *    避免上报虚假电量误导上位机
 * 3. 组装 RESPOND_BATTERY 数据帧 [source(1)][batt_pct(1)]（无 ACK）
 */
static frame_handler_ret_t _handle_query_battery(const proto_frame_t *frame,
                                                 proto_frame_t *p_reply_buf,
                                                 uint8_t *p_reply_count)
{
    /* 读取传感器数据 */
    app_sensor_data_t sensor_data;
    if (app_sensor_get_data(&sensor_data) != 0)
    {
        return FRAME_HANDLER_ERR_PARAM;
    }

    /* 电池数据无效：不回复任何帧（无 NACK），井上由查询超时兜底感知 */
    if (!sensor_data.batt_valid)
    {
        bsw_log("[FRAME_HANDLER] WARN battery query: INA226 invalid, no reply\r\n");
        *p_reply_count = 0;
        return FRAME_HANDLER_OK;
    }

    /* 电池数据帧（RESPOND 类型，payload 首字节=真实来源）*/
    proto_frame_t *p_data_frame = &p_reply_buf[0];
    p_data_frame->addr.dst = frame->addr.src;  /* 回复给查询方（下一跳）*/
    p_data_frame->addr.src = bsw_node_id_get();
    p_data_frame->type_info.type = PROTO_TYPE_RESPOND;
    p_data_frame->type_info.msg_num = PROTO_RESPOND_BATTERY;
    p_data_frame->payload_len = PROTO_RESPOND_BATTERY_PAYLOAD_SIZE;  /* 2 */

    p_data_frame->payload[0] = bsw_node_id_get();   /* 真实来源节点 */
    p_data_frame->payload[1] = sensor_data.batt_pct;

    *p_reply_count = 1;  /* 仅数据帧 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理通信频点查询
 * @param frame 查询帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 *
 * @details
 * 流程（fire-and-forget）：
 * 1. 从 app_msg_freq 读取本机上/下行频对（唯一权威源）
 * 2. 组装频点数据帧（RESPOND 类型，载荷 source(1) + 频对 8 字节，无 ACK）
 * 未锁定的频对字段按 0 上报（APP_FREQ_NOT_LOCKED）。
 */
static frame_handler_ret_t _handle_query_freq(const proto_frame_t *frame,
                                              proto_frame_t *p_reply_buf,
                                              uint8_t *p_reply_count)
{
    const app_freq_pair_t *p_up = app_msg_freq_uplink();
    const app_freq_pair_t *p_dn = app_msg_freq_downlink();

    /* 频点数据帧（RESPOND 类型，payload 首字节=真实来源）*/
    proto_frame_t *p_data_frame = &p_reply_buf[0];
    p_data_frame->addr.dst = frame->addr.src;  /* 回复给查询方（下一跳）*/
    p_data_frame->addr.src = bsw_node_id_get();
    p_data_frame->type_info.type = PROTO_TYPE_RESPOND;
    p_data_frame->type_info.msg_num = PROTO_RESPOND_FREQ;
    p_data_frame->payload_len = PROTO_RESPOND_FREQ_PAYLOAD_SIZE;  /* 9 */

    /* 打包频对（小端）：[source(1)][up_f0][up_f1][dn_f0][dn_f1] */
    p_data_frame->payload[0] = bsw_node_id_get();   /* 真实来源节点 */
    p_data_frame->payload[1] = (uint8_t)((p_up->f0_dhz >> 0) & 0xFFU);
    p_data_frame->payload[2] = (uint8_t)((p_up->f0_dhz >> 8) & 0xFFU);
    p_data_frame->payload[3] = (uint8_t)((p_up->f1_dhz >> 0) & 0xFFU);
    p_data_frame->payload[4] = (uint8_t)((p_up->f1_dhz >> 8) & 0xFFU);
    p_data_frame->payload[5] = (uint8_t)((p_dn->f0_dhz >> 0) & 0xFFU);
    p_data_frame->payload[6] = (uint8_t)((p_dn->f0_dhz >> 8) & 0xFFU);
    p_data_frame->payload[7] = (uint8_t)((p_dn->f1_dhz >> 0) & 0xFFU);
    p_data_frame->payload[8] = (uint8_t)((p_dn->f1_dhz >> 8) & 0xFFU);

    *p_reply_count = 1;  /* 仅数据帧 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理心跳巡检查询（目标节点语义）
 * @param frame 心跳查询帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 *
 * @details 仅当本机是心跳目标时进入本函数（中继在透传分支已转发或重报缓存故障）。
 *          回复 RESPOND_HEARTBEAT 逐跳上行回井上，证明全链路通畅。
 */
static frame_handler_ret_t _handle_query_heartbeat(const proto_frame_t *frame,
                                                   proto_frame_t *p_reply_buf,
                                                   uint8_t *p_reply_count)
{
    uint8_t self = bsw_node_id_get();

    proto_frame_t *p_data_frame = &p_reply_buf[0];
    p_data_frame->addr.dst = frame->addr.src;   /* 沿来路逐跳上行 */
    p_data_frame->addr.src = self;
    p_data_frame->type_info.type = PROTO_TYPE_RESPOND;
    p_data_frame->type_info.msg_num = PROTO_RESPOND_HEARTBEAT;
    p_data_frame->payload_len = PROTO_RESPOND_HEARTBEAT_PAYLOAD_SIZE;  /* 1 */

    p_data_frame->payload[0] = self;   /* 端到端来源 = 心跳目标 */

    *p_reply_count = 1;

    bsw_log("[FRAME_HANDLER] QUERY_HEARTBEAT: target reached, node=%u\r\n", (unsigned)self);
    return FRAME_HANDLER_OK;
}

/* ========== CONTROL 类型帧处理 ========== */

/**
 * @brief 处理 CONTROL 类型帧 - 使用函数表模式
 * @param frame 控制帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 为什么用函数表：
 * 1. 添加新 CONTROL 子类型时只需在表中添加，无需修改此函数
 * 2. 每个子类型处理逻辑独立，便于单元测试
 * 3. 表项集中管理，便于查看所有支持的控制命令
 */
static frame_handler_ret_t _handle_control_frame(const proto_frame_t *frame,
                                                 proto_frame_t *p_reply_buf,
                                                 uint8_t *p_reply_count)
{
    /* 在处理表中查找对应的处理函数 */
    for (size_t i = 0; i < CONTROL_HANDLER_TABLE_SIZE; i++)
    {
        if (s_control_handler_table[i].msg_num == frame->type_info.msg_num)
        {
            return s_control_handler_table[i].handler(frame, p_reply_buf, p_reply_count);
        }
    }
    
    /* 未找到对应的处理函数 */
    return FRAME_HANDLER_ERR_UNKNOWN_TYPE;
}

/**
 * @brief 处理扫频命令（中心化扫频控制的唯一帧入口）
 * @param frame 控制帧（PROTO_CONTROL_SCAN，payload[0]=目标节点地址）
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 *
 * @details
 * 节点禁止自发周期重扫；无线 CONTROL_SCAN 与串口本机请求均可触发扫频。
 * 本函数是无线帧入口，流程（fire-and-forget，不回 ACK）：
 * 1. 调用 app_node_fsm_on_scan_order() 注入扫频事件，方向按本机拓扑角色选择：
 *    - 非底节（井上/中继）：direction=1 → NODE_SCAN，主动扫未知下级；
 *      此处只判断本机是否具备下行方向，不读取、也不要求已学习的下级地址；
 *    - 底节：direction=0 → NODE_SCAN_LISTEN，等待上级扫频。
 */
static frame_handler_ret_t _handle_control_scan(const proto_frame_t *frame,
                                                proto_frame_t *p_reply_buf,
                                                uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;

    /* ① fire-and-forget：不回 ACK */
    *p_reply_count = 0;

    /* ② 注入扫频事件（状态跳转由 fsm 统一负责） */
    if (app_node_fsm_has_downlink())
    {
        app_node_fsm_on_scan_order(1U, s_now_tick);
    }
    else if (app_node_fsm_has_uplink())
    {
        app_node_fsm_on_scan_order(0U, s_now_tick);
    }
    else
    {
        bsw_log("[FRAME_HANDLER] WARN scan order ignored: no linked neighbor\r\n");
    }

    return FRAME_HANDLER_OK;
}

/* ========== ASK 类型帧处理 ========== */

/**
 * @brief 处理 ASK 类型帧 - 使用函数表模式
 * @param frame 握手帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 为什么用函数表：
 * 1. ASK 现仅保留握手帧 FREQ_PAIR（旧心跳/ACK/NACK 已随重传机制移除）
 * 2. 添加新 ASK 子类型时只需在表中添加，无需修改此函数
 * 3. 每个子类型处理逻辑独立，便于单元测试
 */
static frame_handler_ret_t _handle_ask_frame(const proto_frame_t *frame,
                                             proto_frame_t *p_reply_buf,
                                             uint8_t *p_reply_count)
{
    /* 在处理表中查找对应的处理函数 */
    for (size_t i = 0; i < ASK_HANDLER_TABLE_SIZE; i++)
    {
        if (s_ask_handler_table[i].msg_num == frame->type_info.msg_num)
        {
            return s_ask_handler_table[i].handler(frame, p_reply_buf, p_reply_count);
        }
    }
    
    /* 未找到对应的处理函数 */
    return FRAME_HANDLER_ERR_UNKNOWN_TYPE;
}

/**
 * @brief 处理频点确认帧（FREQ_PAIR）- LINKED 一致性确认 + 握手期频对落定
 * @param frame 接收到的帧
 * @param p_reply_buf 回复帧缓冲区（LINKED 分支不回复；SCAN_LISTEN 握手分支暂存 FREQ_PAIR 回复）
 * @param p_reply_count 回复帧数量（LINKED 恒 0；SCAN_LISTEN 握手分支为 1）
 * @return 处理结果
 * 
 * @design 校验顺序（任一步不过即丢帧，不做任何写入）：
 * 1. 载荷长度 == 0（无载荷：半周期法用扫频确认频点解调，解出合法帧即频点正确）
 * 2. SRC 是表内单播地址（0x0~0x31）且非本机；广播地址 0x7F 只允许出现在 DST
 * 3. 状态门禁：NODE_LINKED 直接受理；NODE_SCAN / NODE_SCAN_LISTEN 须处于
 *    握手收帧子阶段（WAIT_ASK_FREQ_PAIR）才受理；子阶段推进与发帧收尾计时
 *    仍由 app_scan / app_scan_listen 内部完成
 * 4. 方向校验 + 地址刷新（地址越小越靠井上）：
 *    - peer > 本机（下级）：本机须允许有下级 → 刷新下级地址
 *    - peer < 本机（上级）：本机须有上级 → 刷新上级地址
 *    频点已由本地检测锁定，本帧不再携带/改写频对；解调成功（CRC 通过）即频点正确。
 *    换频必须走显式控制命令，不能由 ASK_FREQ_PAIR 隐式完成。
 * 5. LINKED 不回复（避免总线往复）；SCAN_LISTEN 握手分支回 FREQ_PAIR
 *    （ack 覆盖式暂存，由调用方 try_start 发出）
 *
 * @note 校验通过后由尾部的 app_node_fsm_on_freq_pair_received() 刷新活动方向并落盘
 */
static frame_handler_ret_t _handle_ask_freq_pair(const proto_frame_t *frame,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count)
{
    /* LINKED 分支不回复：频点与地址已协商完成，只做一致性确认与地址刷新；
     * 握手 SCAN_LISTEN 分支在尾部另行暂存 FREQ_PAIR 回复 */
    *p_reply_count = 0;

    /* 1. 载荷长度校验：必须为 0（无载荷） */
    if (frame->payload_len != APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE)
    {
        return FRAME_HANDLER_ERR_PARAM;
    }

    /* 2. 源地址校验：SRC 必须是地址表内的单播地址（0x0~0x31）。
     *    广播地址 0x7F 只允许出现在 DST；本机地址未初始化（0xFF）时一律拒收 */
    uint8_t peer_addr  = frame->addr.src;
    uint8_t local_addr = bsw_node_id_get();

    if ((peer_addr > BSW_NODE_ADDR_UNDERGROUND) || (local_addr > BSW_NODE_ADDR_UNDERGROUND))
    {
        return FRAME_HANDLER_ERR_ADDR_MISMATCH;
    }
    if (peer_addr == local_addr)
    {
        return FRAME_HANDLER_ERR_ADDR_MISMATCH;  /* 自环帧 */
    }

    /* 3. 方向校验 + 状态/子阶段门禁：地址越小越靠井上（上级地址 < 下级地址） */
    node_state_t current_state = app_node_fsm_get_state();
    
    if (current_state == NODE_SCAN_LISTEN)
    {
        /* SCAN_LISTEN 含握手子阶段（原 NODE_PRE_LINKED 已折叠进来）：
         * 只有 LISTEN_PHASE_WAIT_ASK_FREQ_PAIR 才接收上级 FREQ_PAIR。
         * 其他阶段本机要么在扫频、要么在避让、要么正在发 1010，
         * 此时收到的频对帧与本轮握手无关，一律拒绝。*/
        listen_phase_t phase = app_scan_listen_get_phase();
        if (phase != LISTEN_PHASE_WAIT_ASK_FREQ_PAIR)
        {
            return FRAME_HANDLER_ERR_ADDR_MISMATCH;  /* 当前子阶段不接收 FREQ_PAIR */
        }

        /* 方向校验：首帧由扫频方（上级）发出，监听方（下级）收到时
         * SRC 必须比本机地址小，否则不是发给本机方向的帧 */
        if (peer_addr >= local_addr)
        {
            return FRAME_HANDLER_ERR_ADDR_MISMATCH;
        }

        /* 半周期法用扫频确认频点解调，解出合法帧即频点正确；
         * 广播帧靠子阶段 + 方向门禁认领，无需比对载荷频对（帧已无载荷）。*/
        bsw_node_id_set_upstream(peer_addr);

        /* 注：不在此处落盘！监听方落盘由 app_node_fsm_on_freq_pair_received() 的
         * NODE_SCAN_LISTEN 分支统一完成（回传 FREQ_PAIR 即视为握手完成）。 */
    }
    else if (current_state == NODE_SCAN)
    {
        /* SCAN（含等待回应子阶段）：本机在扫频，只在 WAIT_FREQ_PAIR 阶段收下级的 FREQ_PAIR 回复
         * SCAN_PHASE_SWEEP           : 正在发射，忽略接收
         * SCAN_PHASE_WAIT_1010      : 等待下级的 1010 回应（ADC 检测，不是帧接收）
         * SCAN_PHASE_SEND_ASK_FREQ_PAIR: 尚未发出/正在发 ASK_FREQ_PAIR，还没开解调收
         * SCAN_PHASE_WAIT_ASK_FREQ_PAIR  : 已发 ASK_FREQ_PAIR 确认，现在等下级的 FREQ_PAIR 回复 */
        scan_phase_t phase = app_scan_get_phase();
        if (phase != SCAN_PHASE_WAIT_ASK_FREQ_PAIR)
        {
            return FRAME_HANDLER_ERR_ADDR_MISMATCH;  /* 当前子阶段不接收 FREQ_PAIR */
        }

        /* 方向校验：回复方是下级，SRC 必须比本机地址大 */
        if (peer_addr <= local_addr)
        {
            return FRAME_HANDLER_ERR_ADDR_MISMATCH;
        }
        /* 频对已在 WAIT_REPLY 阶段通过 ADC 检测到并写入内存（app_scan_on_freq_detected），
         * 现在接收到下级的 FREQ_PAIR 帧回复，确认握手成功。
         * 
         * 为什么现在还不能保存到 Flash：
         * - app_msg_freq_persist() 要求一次性保存上行+下行+两个地址
         * - 握手中途只有部分信息（这里只有下行频对）
         * - 如果现在 persist()，会把上行频对写成 APP_FREQ_NOT_LOCKED，抹掉可能之前
         *   已保存的上级通信配置
         * - 正确的做法是只在双向握手都完成后，进入 LINKED 状态时才统一保存
         * 
         * 现在要做的就是记录下级地址，状态转移交由状态机处理 */
        bsw_node_id_set_downstream(peer_addr);
    }
    else if (current_state == NODE_LINKED)
    {
        /* LINKED：已链接，根据方向刷新地址（频点已由本地检测锁定） */
        if (peer_addr > local_addr)
        {
            /* peer 是下级 */
            if (!app_node_fsm_has_downlink())
                return FRAME_HANDLER_ERR_ADDR_MISMATCH;
            bsw_node_id_set_downstream(peer_addr);
        }
        else
        {
            /* peer 是上级 */
            if (!app_node_fsm_has_uplink())
                return FRAME_HANDLER_ERR_ADDR_MISMATCH;
            bsw_node_id_set_upstream(peer_addr);
        }
    }
    else
    {
        return FRAME_HANDLER_ERR_ADDR_MISMATCH;  /* 其他状态拒绝 */
    }

    /* 是否回复：完全由状态机当前状态（含子阶段）决定
     *
     * SCAN_LISTEN + LISTEN_PHASE_WAIT_ASK_FREQ_PAIR → 回复 FREQ_PAIR。本机是被动监听方，
     *               上级扫频后广播 ASK_FREQ_PAIR，但它还不知道本机地址，必须靠这帧
     *               回传 SRC 才能完成寻址。回复帧同样无载荷。
     * SCAN_LISTEN + 其他子阶段 → 已在上方入口被拒（只 WAIT_ASK_FREQ_PAIR 接收），走不到这里。
     * SCAN + WAIT_FREQ_PAIR → 不回复。三次握手精简后扫频方收到 FREQ_PAIR 即完成建链，
     *               无需再回 ACK；此处落盘下行并通告 app_scan 置建链完成标志。
     * LINKED / 其他 → 不回复。握手期该帧是广播，所有 LINKED 节点都回复会撞车；
     *               此时频点与地址已协商完成，本函数只做刷新。
     */
    if ((app_node_fsm_get_state() == NODE_SCAN_LISTEN)
        && (app_scan_listen_get_phase() == LISTEN_PHASE_WAIT_ASK_FREQ_PAIR))
    {
        proto_frame_t *p_reply = &p_reply_buf[0];
        p_reply->addr.dst          = peer_addr;      /* 回给发送方 */
        p_reply->addr.src          = local_addr;     /* 对方靠这个字段学到本机地址 */
        p_reply->type_info.type    = PROTO_TYPE_ASK;
        p_reply->type_info.msg_num = PROTO_ASK_FREQ_PAIR;
        p_reply->payload_len       = APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE;  /* 无载荷 */

        *p_reply_count = 1;
    }
    else if ((app_node_fsm_get_state() == NODE_SCAN)
             && (app_scan_get_phase() == SCAN_PHASE_WAIT_ASK_FREQ_PAIR))
    {
        /* 扫频方在 WAIT_FREQ_PAIR 阶段收到监听方的 FREQ_PAIR 回复，握手数据收集完成。
         * 下行频点由 WAIT_REPLY 阶段 ADC 检测到、地址由本帧学到，此时下行完整。
         * 三次握手精简：不再回 ACK，落盘并通告 app_scan 置建链完成标志，
         * 由 app_scan 上报 SCAN_EVENT_LINKED 完成转移。 */
        if (app_msg_freq_persist(s_now_tick) != 0)
        {
            bsw_log("[FRAME] FREQ_PAIR config is RAM only\r\n");
        }

        /* Flash 失败只进入 RAM_ONLY 降级，不得造成两侧建链状态分裂。 */
        app_scan_on_freq_pair_accepted(s_now_tick);
    }

    /* 通知状态机：频点已刷新（仅刷方向/地址）。
     * NODE_SCAN 的 LINKED 转移由 app_scan 在收到 FREQ_PAIR 后上报 SCAN_EVENT_LINKED
     * 触发；NODE_SCAN_LISTEN 的落盘由本函数下方该分支完成，LINKED 由 SEND_FREQ_PAIR
     * 发完上报 SCAN_LISTEN_EVENT_LINKED 触发。*/
    app_node_fsm_on_freq_pair_received(peer_addr, s_now_tick);
    
    return FRAME_HANDLER_OK;
}


/* ========== ALARM 类型帧处理 ========== */

/**
 * @brief 处理 ALARM 类型帧 - 使用函数表模式
 * @param frame 警报帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 为什么用函数表：
 * 1. 添加新 ALARM 子类型时只需在表中添加，无需修改此函数
 * 2. 每个子类型处理逻辑独立，便于单元测试
 * 3. 表项集中管理，便于查看所有支持的告警类型
 */
static frame_handler_ret_t _handle_alarm_frame(const proto_frame_t *frame,
                                               proto_frame_t *p_reply_buf,
                                               uint8_t *p_reply_count)
{
    /* 在处理表中查找对应的处理函数 */
    for (size_t i = 0; i < ALARM_HANDLER_TABLE_SIZE; i++)
    {
        if (s_alarm_handler_table[i].msg_num == frame->type_info.msg_num)
        {
            return s_alarm_handler_table[i].handler(frame, p_reply_buf, p_reply_count);
        }
    }
    
    /* 未找到对应的处理函数 */
    return FRAME_HANDLER_ERR_UNKNOWN_TYPE;
}

/**
 * @brief 处理链路失败告警
 * @param frame 告警帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 载荷格式：2 字节 [上报节点(1)][其下级节点(1)]
 *
 * 主路径说明：ALARM 帧通常不经本函数——中继由跨侧透传分支逐跳转发
 * （fire-and-forget），井上由角色门禁交 app_remote_cmd_on_frame 回显。
 * 本实现为兜底：解析断点位置并记录日志。
 */
static frame_handler_ret_t _handle_alarm_link_fail(const proto_frame_t *frame,
                                                    proto_frame_t *p_reply_buf,
                                                    uint8_t *p_reply_count)
{
    (void)p_reply_buf;

    /* 无需回复 */
    *p_reply_count = 0;

    if (frame->payload_len >= PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE)
    {
        unsigned node_addr = (unsigned)frame->payload[0];
        unsigned dn_addr   = (unsigned)frame->payload[1];
        bsw_log("[FRAME_HANDLER] LINK_FAIL: between node %u and %u\r\n", node_addr, dn_addr);
    }

    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理链路恢复告警
 * @param frame 告警帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 载荷格式：2 字节 [重建节点(1)][其重建的下游节点(1)]
 *
 * 主路径说明：中继在透传分支向上转发并清除本地故障缓存，井上经角色门禁
 * 交 app_remote_cmd_on_frame 回显。本实现为兜底：解析并记录日志。
 */
static frame_handler_ret_t _handle_alarm_link_restore(const proto_frame_t *frame,
                                                      proto_frame_t *p_reply_buf,
                                                      uint8_t *p_reply_count)
{
    (void)p_reply_buf;

    /* 无需回复 */
    *p_reply_count = 0;

    if (frame->payload_len >= PROTO_ALARM_LINK_RESTORE_PAYLOAD_SIZE)
    {
        unsigned node_addr = (unsigned)frame->payload[0];
        unsigned dn_addr   = (unsigned)frame->payload[1];
        bsw_log("[FRAME_HANDLER] LINK_RESTORE: between node %u and %u\r\n", node_addr, dn_addr);
    }

    return FRAME_HANDLER_OK;
}

/* ========== 通用辅助函数 ========== */

/**
 * @brief 判断是否为建链握手回复帧（ASK_FREQ_PAIR）
 * @param p_frame 待判断的帧
 * @return true = 握手回复帧，应走 ack() 覆盖暂存通道
 *
 * @details
 * 为什么握手回复帧必须走 ack() 覆盖通道：
 * 1. 扫频方收到回复后只学地址、不再回 ACK，所以这帧永远等不到确认；
 * 2. 握手帧优先级高于残留业务帧：覆盖暂存保证握手回复不被旧帧阻塞，
 *    调用方跳过 LBT 直接 try_start() 发出。
 */
static bool _is_handshake_reply_frame(const proto_frame_t *p_frame)
{
    if (p_frame == NULL)
    {
        return false;
    }

    return (p_frame->type_info.type == PROTO_TYPE_ASK)
           && (p_frame->type_info.msg_num == PROTO_ASK_FREQ_PAIR);
}

/**
 * @brief 判断是否为可跨侧透传的业务帧
 * @param p_frame 待判断的帧
 * @return true = 业务帧（QUERY/CONTROL/ALARM），false = 其他（ASK 握手/确认、保留）
 *
 * @details
 * 为什么只有这四种会被中继透传：
 * 这四个 TYPE 是"端到端业务"，中继只负责把它从一侧搬运到另一侧；
 * ASK 属建链握手（FREQ_PAIR），逐跳使用，不参与工作态跨侧透传。
 */
static bool _is_forwardable_frame(const proto_frame_t *p_frame)
{
    if (p_frame == NULL)
    {
        return false;
    }

    return (p_frame->type_info.type == PROTO_TYPE_QUERY)
        || (p_frame->type_info.type == PROTO_TYPE_CONTROL)
        || (p_frame->type_info.type == PROTO_TYPE_RESPOND)
        || (p_frame->type_info.type == PROTO_TYPE_ALARM);
}

/**
 * @brief 构造链路故障告警帧（ALARM_LINK_FAIL）
 * @param p_alarm 输出：帧对象
 * @param dst_addr 发送目标（直接上级）
 * @param src_addr 本机地址
 * @param node_addr 判死发起节点（载荷字节 0）
 * @param down_addr 其坏死的直接下级（载荷字节 1）
 */
static void _build_link_fail_alarm(proto_frame_t *p_alarm, uint8_t dst_addr,
                                   uint8_t src_addr, uint8_t node_addr,
                                   uint8_t down_addr)
{
    p_alarm->addr.dst = dst_addr;
    p_alarm->addr.src = src_addr;
    p_alarm->type_info.type = PROTO_TYPE_ALARM;
    p_alarm->type_info.msg_num = PROTO_ALARM_LINK_FAIL;
    p_alarm->payload_len = PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE;
    p_alarm->payload[0] = node_addr;
    p_alarm->payload[1] = down_addr;
}

/**
 * @brief 中继处理心跳巡检（逐跳 alive 确认）
 * @param frame 心跳查询帧（来自上级、目标非本机）
 * @param local_addr 本机地址
 * @param p_route 路由信息输出（可空）
 * @return 处理结果
 *
 * @details 时序（半双工，先回后转）：
 *  1. 先向直接上级回 RESPOND_HEARTBEAT_ALIVE，确认"上级<->本机"一跳正常。
 *     必须先回再转：若先下转，下游的 ALIVE 回复将与本机未结束的发射窗
 *     在半双工信道上自撞。
 *  2. 再三分支处理心跳本体：
 *     a. 下行不可用：不转发；下级地址已知则向上报故障并缓存；
 *     b. 故障缓存命中：不转发；直接向上重报缓存的故障对；
 *     c. 正常：向下转发并武装逐跳存活定时器（等下游 ALIVE）。
 *  单帧暂存缓冲一次只容一帧：ALIVE 先行暂存，第二帧以跟随帧入队
 *  （app_link_queue_followup），由 MOD 阶段在 ALIVE 发完后接力派发。
 */
static frame_handler_ret_t _handle_relay_heartbeat(const proto_frame_t *frame,
                                                   uint8_t local_addr,
                                                   frame_handler_route_t *p_route)
{
    /* 1. 先回 ALIVE 给直接上级（逐跳消费，不会继续上行） */
    proto_frame_t alive;
    alive.addr.dst = frame->addr.src;   /* 原路回给上级 */
    alive.addr.src = local_addr;
    alive.type_info.type = PROTO_TYPE_RESPOND;
    alive.type_info.msg_num = PROTO_RESPOND_HEARTBEAT_ALIVE;
    alive.payload_len = PROTO_RESPOND_HEARTBEAT_ALIVE_PAYLOAD_SIZE;
    alive.payload[0] = local_addr;      /* 端到端来源 = 本机 */

    app_msg_freq_set_tx_dir(APP_FREQ_DIR_UPLINK);
    if (app_msg_send_frame(&alive) != MSG_SEND_OK)
    {
        return FRAME_HANDLER_ERR_SEND_FAIL;
    }

    /* 2a. 下行不可用：不转发。下级地址已知则跟随帧上报故障并缓存；
     *     下级地址未知则放弃上报（与原下行断链拦截语义一致） */
    if (!bsw_node_id_has_downstream()
        || !app_msg_freq_is_locked(app_msg_freq_downlink()))
    {
        if (bsw_node_id_has_downstream())
        {
            uint8_t dn = bsw_node_id_get_downstream();
            proto_frame_t alarm;

            _build_link_fail_alarm(&alarm, frame->addr.src, local_addr, local_addr, dn);
            app_link_fault_cache_set(local_addr, dn);
            app_link_queue_followup(&alarm, APP_FREQ_DIR_UPLINK, false);
        }
        return FRAME_HANDLER_OK;
    }

    /* 2b. 故障缓存命中：心跳需向下穿过已知断链，不转发，
     *     跟随帧直接向上重报缓存的故障对（节约巡检时间） */
    if (app_link_fault_cache_blocks(frame->payload[0]))
    {
        uint8_t f_node = 0U;
        uint8_t f_down = 0U;

        if (app_link_fault_cache_get(&f_node, &f_down))
        {
            proto_frame_t alarm;

            _build_link_fail_alarm(&alarm, frame->addr.src, local_addr, f_node, f_down);
            app_link_queue_followup(&alarm, APP_FREQ_DIR_UPLINK, false);
        }
        return FRAME_HANDLER_OK;
    }

    /* 2c. 正常：心跳作为跟随帧向下转发，暂存后武装逐跳存活定时器
     *     （到期未收到下游 ALIVE 则判下游死，由 app_link 向上报 ALARM_LINK_FAIL） */
    proto_frame_t fwd = *frame;
    fwd.addr.dst = bsw_node_id_get_downstream();
    fwd.addr.src = local_addr;

    app_link_queue_followup(&fwd, APP_FREQ_DIR_DOWNLINK, true);

    if (p_route != NULL)
    {
        p_route->to_uplink = 0U;   /* 转发方向向下 */
        p_route->forwarded = 1U;
    }

    return FRAME_HANDLER_OK;
}

/**
 * @brief 发送多个回复帧（智能选择发送方式）
 * @param p_frames 帧数组
 * @param count 帧数量
 * @return FRAME_HANDLER_OK 表示全部发送成功
 * 
 * @details
 * 发送策略（fire-and-forget）：
 * - 握手回复帧（FREQ_PAIR）：app_msg_send_ack() 覆盖暂存，调用方显式 try_start() 发出
 * - 其他帧（查询应答等）：app_msg_send_frame() 暂存，由 TX 相位 try_start() 发出，不重传
 */
static frame_handler_ret_t _send_frames(const proto_frame_t *p_frames, uint8_t count)
{
    if (p_frames == NULL || count == 0 || count > APP_FRAME_HANDLER_MAX_REPLY_FRAMES)
    {
        return FRAME_HANDLER_ERR_PARAM;
    }
    
    for (uint8_t i = 0; i < count; i++)
    {
        msg_send_ret_t send_ret;
        
        if (_is_handshake_reply_frame(&p_frames[i]))
        {
            /* 握手回复帧：覆盖暂存，调用方跳过 LBT 显式 try_start() 发出 */
            send_ret = app_msg_send_ack(&p_frames[i]);
        }
        else
        {
            /* 业务回复帧：暂存后由 TX 相位 try_start() 发出（fire-and-forget，无重传） */
            send_ret = app_msg_send_frame(&p_frames[i]);
        }
        
        if (send_ret != MSG_SEND_OK)
        {
            return FRAME_HANDLER_ERR_SEND_FAIL;
        }
    }
    
    return FRAME_HANDLER_OK;
}
