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
 *     - PROTO_QUERY_TEMP_PRESS 温压查询（? 已完成）
 *     - PROTO_QUERY_BATTERY    电池查询（? 预留，采集未接线暂回 NACK）
 *     - PROTO_QUERY_FREQ       通信频点查询（? 已完成）
 *     - PROTO_QUERY_FAULT      故障查询（? 待实现）
 *
 *   - _handle_control_frame()  CONTROL 类型控制帧（函数表，6 项）
 *     - PROTO_CONTROL_SET_SLEEP_DUR    设置休眠时长（? 待实现）
 *     - PROTO_CONTROL_SLEEP            立刻休眠（? 待实现）
 *     - PROTO_CONTROL_WAKE             强制唤醒（? 待实现）
 *     - PROTO_CONTROL_SET_TEMP_THRESH  设置温度阈值（? 待实现）
 *     - PROTO_CONTROL_SET_PRESS_THRESH 设置气压阈值（? 待实现）
 *     - PROTO_CONTROL_SCAN             命令本机进入扫频（? 已完成，中心化扫频唯一入口）
 *
 *   - _handle_ask_frame()      ASK 类型询问/应答帧（函数表，5 项）
 *     - PROTO_ASK_HEARTBEAT    心跳查询（? 已完成）
 *     - PROTO_ASK_ALIVE        心跳应答（? 已完成）
 *     - PROTO_ASK_ACK          确认应答（? 已完成）
 *     - PROTO_ASK_NACK         否定应答（? 已完成）
 *     - PROTO_ASK_FREQ_PAIR    频点确认（? 已完成）
 *
 *   - _handle_alarm_frame()    ALARM 类型警报帧（函数表，5 项）
 *     - PROTO_ALARM_LOW_BATT    电池低电告警（? 待实现）
 *     - PROTO_ALARM_TEMP_OVER   温度超限告警（? 待实现）
 *     - PROTO_ALARM_PRESS_OVER  气压超限告警（? 待实现）
 *     - PROTO_ALARM_SENSOR_FAULT 传感器故障告警（? 待实现）
 *     - PROTO_ALARM_LINK_FAIL   链路失败告警（? 待实现）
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

/** 单次调度最多组装的回复帧数（ACK + 数据帧） */
#define APP_FRAME_HANDLER_MAX_REPLY_FRAMES  (2U)

/** ASK_FREQ_PAIR 载荷长度：f0_hz(2) + f1_hz(2)，小端 */
#define APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE    (4U)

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
static frame_handler_ret_t _handle_query_fault(const proto_frame_t *frame,
                                               proto_frame_t *p_reply_buf,
                                               uint8_t *p_reply_count);

/* ASK 子类型处理 */
static frame_handler_ret_t _handle_ask_heartbeat(const proto_frame_t *frame,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count);
static frame_handler_ret_t _handle_ask_alive(const proto_frame_t *frame,
                                              proto_frame_t *p_reply_buf,
                                              uint8_t *p_reply_count);
static frame_handler_ret_t _handle_ask_ack(const proto_frame_t *frame,
                                            proto_frame_t *p_reply_buf,
                                            uint8_t *p_reply_count);
static frame_handler_ret_t _handle_ask_nack(const proto_frame_t *frame,
                                             proto_frame_t *p_reply_buf,
                                             uint8_t *p_reply_count);
static frame_handler_ret_t _handle_ask_freq_pair(const proto_frame_t *frame,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count);

/* CONTROL 子类型处理 */
static frame_handler_ret_t _handle_control_set_sleep_dur(const proto_frame_t *frame,
                                                          proto_frame_t *p_reply_buf,
                                                          uint8_t *p_reply_count);
static frame_handler_ret_t _handle_control_sleep(const proto_frame_t *frame,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count);
static frame_handler_ret_t _handle_control_wake(const proto_frame_t *frame,
                                                 proto_frame_t *p_reply_buf,
                                                 uint8_t *p_reply_count);
static frame_handler_ret_t _handle_control_set_temp_thresh(const proto_frame_t *frame,
                                                            proto_frame_t *p_reply_buf,
                                                            uint8_t *p_reply_count);
static frame_handler_ret_t _handle_control_set_press_thresh(const proto_frame_t *frame,
                                                            proto_frame_t *p_reply_buf,
                                                            uint8_t *p_reply_count);
static frame_handler_ret_t _handle_control_scan(const proto_frame_t *frame,
                                                proto_frame_t *p_reply_buf,
                                                uint8_t *p_reply_count);

/* ALARM 子类型处理 */
static frame_handler_ret_t _handle_alarm_low_batt(const proto_frame_t *frame,
                                                   proto_frame_t *p_reply_buf,
                                                   uint8_t *p_reply_count);
static frame_handler_ret_t _handle_alarm_temp_over(const proto_frame_t *frame,
                                                    proto_frame_t *p_reply_buf,
                                                    uint8_t *p_reply_count);
static frame_handler_ret_t _handle_alarm_press_over(const proto_frame_t *frame,
                                                     proto_frame_t *p_reply_buf,
                                                     uint8_t *p_reply_count);
static frame_handler_ret_t _handle_alarm_sensor_fault(const proto_frame_t *frame,
                                                       proto_frame_t *p_reply_buf,
                                                       uint8_t *p_reply_count);
static frame_handler_ret_t _handle_alarm_link_fail(const proto_frame_t *frame,
                                                    proto_frame_t *p_reply_buf,
                                                    uint8_t *p_reply_count);

/* 通用辅助函数 */
static bool _is_ack_frame(const proto_frame_t *p_frame);
static bool _is_handshake_reply_frame(const proto_frame_t *p_frame);
static bool _is_forwardable_frame(const proto_frame_t *p_frame);
static frame_handler_ret_t _send_frames(const proto_frame_t *p_frames, uint8_t count);
static void _make_ack_frame(const proto_frame_t *req_frame, proto_frame_t *p_ack_frame);
static void _make_nack_frame(const proto_frame_t *req_frame,
                             proto_frame_t *p_nack_frame);

/* ========== QUERY 处理函数表 ========== */

/**
 * @brief QUERY 子类型处理表
 * @note 新增 QUERY 子类型时，在此表添加一项即可，无需修改 _handle_query_frame()
 */
static const QueryHandlerEntry_t s_query_handler_table[] =
{
    /* msg_num,                handler,                        name */
    { PROTO_QUERY_TEMP_PRESS,  _handle_query_temp_press,       "TEMP_PRESS" },
    { PROTO_QUERY_BATTERY,     _handle_query_battery,          "BATTERY" },
    { PROTO_QUERY_FREQ,        _handle_query_freq,             "FREQ" },
    { PROTO_QUERY_FAULT,       _handle_query_fault,            "FAULT" },
};

#define QUERY_HANDLER_TABLE_SIZE  (sizeof(s_query_handler_table) / sizeof(s_query_handler_table[0]))

/* ========== ASK 处理函数表 ========== */

/**
 * @brief ASK 子类型处理表
 * @note 新增 ASK 子类型时，在此表添加一项即可，无需修改 _handle_ask_frame()
 */
static const AskHandlerEntry_t s_ask_handler_table[] =
{
    /* msg_num,              handler,                name */
    { PROTO_ASK_HEARTBEAT,    _handle_ask_heartbeat, "HEARTBEAT" },
    { PROTO_ASK_ALIVE,        _handle_ask_alive,     "ALIVE" },
    { PROTO_ASK_ACK,          _handle_ask_ack,       "ACK" },
    { PROTO_ASK_NACK,         _handle_ask_nack,      "NACK" },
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
    /* msg_num,                          handler,                            name */
    { PROTO_CONTROL_SET_SLEEP_DUR,      _handle_control_set_sleep_dur,      "SET_SLEEP_DUR" },
    { PROTO_CONTROL_SLEEP,              _handle_control_sleep,              "SLEEP" },
    { PROTO_CONTROL_WAKE,               _handle_control_wake,               "WAKE" },
    { PROTO_CONTROL_SET_TEMP_THRESH,    _handle_control_set_temp_thresh,    "SET_TEMP_THRESH" },
    { PROTO_CONTROL_SET_PRESS_THRESH,   _handle_control_set_press_thresh,   "SET_PRESS_THRESH" },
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
    /* msg_num,                  handler,                        name */
    { PROTO_ALARM_LOW_BATT,      _handle_alarm_low_batt,         "LOW_BATT" },
    { PROTO_ALARM_TEMP_OVER,     _handle_alarm_temp_over,        "TEMP_OVER" },
    { PROTO_ALARM_PRESS_OVER,    _handle_alarm_press_over,       "PRESS_OVER" },
    { PROTO_ALARM_SENSOR_FAULT,  _handle_alarm_sensor_fault,     "SENSOR_FAULT" },
    { PROTO_ALARM_LINK_FAIL,     _handle_alarm_link_fail,        "LINK_FAIL" },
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
        p_route->from_uplink = 0U;
        p_route->to_uplink   = 0U;
        p_route->forwarded   = 0U;
    }

    /* 记录本次分发时刻，供各处理函数读取 */
    s_now_tick = now_tick;
    
    /* 地址过滤：
     * 1. 目的地址 == 本机地址（单播）
     * 2. 目的地址 == 广播地址（0xF）且本机正处于握手期（NODE_SCAN / NODE_SCAN_LISTEN）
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

            /* ① 回 ACK 给来源：把发送方向切到来源侧，发完即走（不等待二次确认） */
            proto_frame_t ack_frame;
            _make_ack_frame(frame, &ack_frame);
            app_msg_freq_set_tx_dir(from_up ? APP_FREQ_DIR_UPLINK : APP_FREQ_DIR_DOWNLINK);
            if (app_msg_send_ack(&ack_frame) != MSG_SEND_OK)
            {
                return FRAME_HANDLER_ERR_SEND_FAIL;
            }

            /* ② 转发到对侧邻居：dst=对侧地址、src=本机，把发送方向切到对侧，
             *    走等待 ACK 通道（app_msg_send_frame），对端 ACK 由 app_link 置 fwd 标志 */
            bool has_peer = from_up ? bsw_node_id_has_downstream() : bsw_node_id_has_upstream();
            if (has_peer)
            {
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
        /* 井上端点只消费上行回包/告警，不生成业务回包（井上主动发起查询）：
         * - RESPOND = 查询回复，ALARM = 告警 → 回显串口
         * - QUERY / CONTROL = 命令帧，井上不应收到请求 → 拒绝
         * - ASK（ACK/NACK/心跳/频对）落到下方正常分发 */
        if ((frame->type_info.type == PROTO_TYPE_RESPOND)
            || (frame->type_info.type == PROTO_TYPE_ALARM))
        {
            app_remote_cmd_on_frame(frame);

            /* 端点终接 ACK：端到端回包/告警逐跳可靠传输到最后一跳后，末级中继的
             * app_msg_send_frame 仍停在"等待 ACK"；井上是终点，不回 ACK 会让其按
             * 5s×3 空转重传并重复回显。此处回一句下一跳 ACK 闭环放行。 */
            proto_frame_t ack_frame;
            _make_ack_frame(frame, &ack_frame);
            if (app_msg_send_ack(&ack_frame) != MSG_SEND_OK)
            {
                return FRAME_HANDLER_ERR_SEND_FAIL;
            }

            return FRAME_HANDLER_OK;
        }

        if ((frame->type_info.type == PROTO_TYPE_QUERY)
            || (frame->type_info.type == PROTO_TYPE_CONTROL))
        {
            return FRAME_HANDLER_ERR_ROLE_MISMATCH;
        }
        /* ASK 帧继续走下方正常分发 */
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
 * 流程：
 * 1. 读取传感器数据
 * 2. 检查有效性（至少一个传感器有效）
 * 3. 先组装 ACK 确认帧
 * 4. 再组装温压数据帧
 * 5. 返回2个帧（由上层统一发送）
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
        /* 两个传感器都失败，组装 NACK */
        _make_nack_frame(frame, &p_reply_buf[0]);
        *p_reply_count = 1;
        return FRAME_HANDLER_OK;
    }
    
    /* 第1个帧：ACK 确认收到 */
    _make_ack_frame(frame, &p_reply_buf[0]);
    
    /* 第2个帧：温压数据帧（RESPOND 类型，payload 首字节=真实来源）*/
    proto_frame_t *p_data_frame = &p_reply_buf[1];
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

    *p_reply_count = 2;  /* 回复 ACK + 数据帧 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理电池查询（预留接口，电池采集未接线暂回 NACK）
 * @param frame 查询帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 *
 * @details
 * 电池电压采集通道与放电曲线尚未标定，本函数暂以 NACK 兜底，
 * 避免上报虚假电量误导上位机。硬件就绪后在此替换为真实采集链路：
 *   1. 读 VBAT 电压
 *   2. 按电压-放电曲线换算成百分比 batt_pct（0 ~ 100）
 *   3. 组装 ACK + 单字节 [batt_pct(1)] 数据帧（见 proto_battery_payload_t）
 */
static frame_handler_ret_t _handle_query_battery(const proto_frame_t *frame,
                                                 proto_frame_t *p_reply_buf,
                                                 uint8_t *p_reply_count)
{
    bsw_log("WARN battery query: source not wired, reply NACK\r\n");

    _make_nack_frame(frame, &p_reply_buf[0]);
    *p_reply_count = 1;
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
 * 流程：
 * 1. 从 app_msg_freq 读取本机上/下行频对（唯一权威源）
 * 2. 先组装 ACK 确认帧
 * 3. 再组装频点数据帧（RESPOND 类型，载荷 source(1) + 频对 8 字节）
 * 4. 返回 2 个帧（由上层统一发送）
 * 未锁定的频对字段按 0 上报（APP_FREQ_NOT_LOCKED）。
 */
static frame_handler_ret_t _handle_query_freq(const proto_frame_t *frame,
                                              proto_frame_t *p_reply_buf,
                                              uint8_t *p_reply_count)
{
    const app_freq_pair_t *p_up = app_msg_freq_uplink();
    const app_freq_pair_t *p_dn = app_msg_freq_downlink();

    /* 第1个帧：ACK 确认收到 */
    _make_ack_frame(frame, &p_reply_buf[0]);

    /* 第2个帧：频点数据帧（RESPOND 类型，payload 首字节=真实来源）*/
    proto_frame_t *p_data_frame = &p_reply_buf[1];
    p_data_frame->addr.dst = frame->addr.src;  /* 回复给查询方（下一跳）*/
    p_data_frame->addr.src = bsw_node_id_get();
    p_data_frame->type_info.type = PROTO_TYPE_RESPOND;
    p_data_frame->type_info.msg_num = PROTO_RESPOND_FREQ;
    p_data_frame->payload_len = PROTO_RESPOND_FREQ_PAYLOAD_SIZE;  /* 9 */

    /* 打包频对（小端）：[source(1)][up_f0][up_f1][dn_f0][dn_f1] */
    p_data_frame->payload[0] = bsw_node_id_get();   /* 真实来源节点 */
    p_data_frame->payload[1] = (uint8_t)((p_up->f0_hz >> 0) & 0xFFU);
    p_data_frame->payload[2] = (uint8_t)((p_up->f0_hz >> 8) & 0xFFU);
    p_data_frame->payload[3] = (uint8_t)((p_up->f1_hz >> 0) & 0xFFU);
    p_data_frame->payload[4] = (uint8_t)((p_up->f1_hz >> 8) & 0xFFU);
    p_data_frame->payload[5] = (uint8_t)((p_dn->f0_hz >> 0) & 0xFFU);
    p_data_frame->payload[6] = (uint8_t)((p_dn->f0_hz >> 8) & 0xFFU);
    p_data_frame->payload[7] = (uint8_t)((p_dn->f1_hz >> 0) & 0xFFU);
    p_data_frame->payload[8] = (uint8_t)((p_dn->f1_hz >> 8) & 0xFFU);

    *p_reply_count = 2;  /* 回复 ACK + 数据帧 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理故障查询（TODO）
 * @param frame 查询帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 */
static frame_handler_ret_t _handle_query_fault(const proto_frame_t *frame,
                                               proto_frame_t *p_reply_buf,
                                               uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 读取故障状态并组装回复 */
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
 * @brief 处理设置休眠时长控制命令
 * @param frame 控制帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：根据载荷设置下次休眠时长
 */
static frame_handler_ret_t _handle_control_set_sleep_dur(const proto_frame_t *frame,
                                                          proto_frame_t *p_reply_buf,
                                                          uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 实现 SET_SLEEP_DUR 处理 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理立刻进入休眠控制命令
 * @param frame 控制帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：触发系统进入休眠状态
 */
static frame_handler_ret_t _handle_control_sleep(const proto_frame_t *frame,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 实现 SLEEP 处理 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理强制唤醒控制命令
 * @param frame 控制帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：唤醒系统（中继/井上使用）
 */
static frame_handler_ret_t _handle_control_wake(const proto_frame_t *frame,
                                                 proto_frame_t *p_reply_buf,
                                                 uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 实现 WAKE 处理 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理设置温度阈值控制命令
 * @param frame 控制帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：设置温度告警上下限
 */
static frame_handler_ret_t _handle_control_set_temp_thresh(const proto_frame_t *frame,
                                                            proto_frame_t *p_reply_buf,
                                                            uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 实现 SET_TEMP_THRESH 处理 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理设置气压阈值控制命令
 * @param frame 控制帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：设置气压告警上下限
 */
static frame_handler_ret_t _handle_control_set_press_thresh(const proto_frame_t *frame,
                                                             proto_frame_t *p_reply_buf,
                                                             uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 实现 SET_PRESS_THRESH 处理 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理扫频命令（中心化扫频控制的唯一帧入口）
 * @param frame 控制帧（PROTO_CONTROL_SCAN，空载荷）
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 *
 * @details
 * 节点禁止自发进入 NODE_SCAN，唯一入口是上级/终端下发本帧。
 * 流程：
 * 1. 先组装 ACK 回复帧（在状态切换前，保证用当前 LINKED 频对可靠送达）
 * 2. 调用 app_node_fsm_on_scan_order() 注入扫频事件，方向按本机拓扑自选：
 *    - 有下行邻居（中继）：direction=1 → NODE_SCAN（主动扫下级）
 *    - 无下行但有上行（井下底节）：direction=0 → NODE_SCAN_LISTEN（等上级扫频）
 *    - 两者都无（未建链/井上）：忽略，仅回 ACK
 */
static frame_handler_ret_t _handle_control_scan(const proto_frame_t *frame,
                                                proto_frame_t *p_reply_buf,
                                                uint8_t *p_reply_count)
{
    /* ① 先回 ACK：状态切换前发送，走当前活动频对 */
    _make_ack_frame(frame, &p_reply_buf[0]);
    *p_reply_count = 1;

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
        bsw_log("WARN scan order ignored: no linked neighbor\r\n");
    }

    return FRAME_HANDLER_OK;
}

/* ========== ASK 类型帧处理 ========== */

/**
 * @brief 处理 ASK 类型帧 - 使用函数表模式
 * @param frame 询问/应答帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 为什么用函数表：
 * 1. ASK 有 6 个子类型（询问 1 个 + 应答 5 个），用函数表便于管理
 * 2. 添加新 ASK 子类型时只需在表中添加，无需修改此函数
 * 3. 每个子类型处理逻辑独立，便于单元测试
 * 
 * ASK 帧分类：
 * - MSG_NUM < 0x8：询问帧（例如 IDLE_CONFIRM）
 * - MSG_NUM >= 0x8：应答帧（例如 ACK、NACK、READY）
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
 * @brief 处理心跳查询（HEARTBEAT）
 * @param frame 询问帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 流程：
 * 1. 收到心跳查询，说明对方询问"你还活着吗？"
 * 2. 如果能正确解析并执行到这里，说明本机活着且能接收数据
 * 3. 回复 ALIVE 应答
 * 
 * 实现：构造 ALIVE 应答帧（空载荷）
 */
static frame_handler_ret_t _handle_ask_heartbeat(const proto_frame_t *frame,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count)
{
    /* 组装 ALIVE 应答帧 */
    proto_frame_t *p_reply = &p_reply_buf[0];
    p_reply->addr.dst = frame->addr.src;  /* 回复给查询方 */
    p_reply->addr.src = bsw_node_id_get();
    p_reply->type_info.type = PROTO_TYPE_ASK;
    p_reply->type_info.msg_num = PROTO_ASK_ALIVE;
    p_reply->payload_len = 0;  /* 空载荷，收到即说明活着 */
    
    *p_reply_count = 1;  /* 回复 1 个 ALIVE 帧 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理心跳应答（ALIVE）
 * @param frame 应答帧
 * @param p_reply_buf 回复帧缓冲区（本函数不需要回复）
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 流程：
 * 1. 收到 ALIVE 应答，说明对端链路活着
 * 2. 通知发送模块：若正处于"业务帧 ACK 超时 → 已发心跳探测"阶段，
 *    发送模块会在下一 tick 重发业务帧一次
 * 3. 不需要回复
 */
static frame_handler_ret_t _handle_ask_alive(const proto_frame_t *frame,
                                              proto_frame_t *p_reply_buf,
                                              uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    
    /* 无需回复 */
    *p_reply_count = 0;
    
    /* 通知发送模块消费 ALIVE（内部按确认阶段判定是否有效） */
    app_msg_send_notify_alive();
    
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理 ACK 应答
 * @param frame 应答帧
 * @param p_reply_buf 回复帧缓冲区（本函数不需要回复）
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * ACK 帧仅在常规通信期出现（普通数据帧的应答）：
 *    - 通知 app_msg_send 模块"数据帧发送成功"
 *    - app_msg_send 会停止重传
 * 三次握手精简后握手期不再使用 ASK_ACK，本函数只保留常规通信期处理。
 * 
 * 流程：
 * 1. 通知发送模块 ACK 已收到
 * 2. 不需要回复
 */
static frame_handler_ret_t _handle_ask_ack(const proto_frame_t *frame,
                                            proto_frame_t *p_reply_buf,
                                            uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;

    /* 无需回复 */
    *p_reply_count = 0;

    /* 常规通信期 ACK：通知发送模块"ACK 收到，发送成功" */
    app_msg_send_notify_ack();

    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理 NACK 应答
 * @param frame 应答帧
 * @param p_reply_buf 回复帧缓冲区（本函数不需要回复）
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 流程：
 * 1. 收到 NACK，说明对方接收失败（CRC错误、地址不匹配、传感器故障等）
 * 2. 通知 app_msg_send 模块"收到 NACK"
 * 3. app_msg_send 会根据错误码决定是否重传
 * 4. 载荷格式：[err_code(1)]
 * 5. 不需要回复
 */
static frame_handler_ret_t _handle_ask_nack(const proto_frame_t *frame,
                                             proto_frame_t *p_reply_buf,
                                             uint8_t *p_reply_count)
{
    (void)p_reply_buf;
    
    /* 无需回复 */
    *p_reply_count = 0;
    
    /* NACK 不携带错误码（payload_len = 0），直接通知发送模块 */
    app_msg_send_notify_nack();
    
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理重传请求（RETRY_REQ）
 * @param frame 应答帧
 * @param p_reply_buf 回复帧缓冲区（本函数不需要回复）
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：收到 RETRY_REQ，说明对方没收到我们的帧，请求重传
 * 不需要回复，只需要触发重传逻辑
 */
/**
 * @brief 把带传输误差的频点归一到频点表内的标准值
 * @param rx_hz 帧里收到的频点（可能因干扰偏移，如 1020Hz）
 * @param[out] p_out_hz 归一后的标准频点（如 1025Hz）
 * @return true = 在表内容差范围内，false = 超出容差（无效频点）
 *
 * @details 复用监听决选用的同一套容差逻辑（app_msg_freq_to_index 内含
 *          ±APP_MSG_FREQ_TOLERANCE 容差 + 四舍五入），保证“能收下的频点”
 *          与“能决选出的频点”判定标准完全一致，不引入第二份容差真相。
 */
static bool _normalize_freq(uint16_t rx_hz, uint16_t *p_out_hz)
{
    uint8_t idx = app_msg_freq_to_index(rx_hz);

    if (idx == APP_MSG_FREQ_INVALID_INDEX)
    {
        return false;
    }

    *p_out_hz = app_msg_freq_from_index(idx);
    return true;
}

/**
 * @brief 处理频点确认帧（FREQ_PAIR）- 仅服务 NODE_LINKED
 * @param frame 接收到的帧
 * @param p_reply_buf 回复帧缓冲区（本函数不回复，仅为函数表签名统一而保留）
 * @param p_reply_count 回复帧数量（恒为 0）
 * @return 处理结果
 * 
 * @design 校验顺序（任一步不过即丢帧，不做任何写入）：
 * 1. 载荷长度 == 4（f0_hz(2) + f1_hz(2)，小端）
 * 2. SRC 是表内单播地址（0x0~0xE）且非本机；广播地址 0xF 只允许出现在 DST
 * 3. 频点归一：把传输误差消除成表内标准值，后续比较一律用标准值
 * 4. 状态门禁：只受理 NODE_LINKED。握手期（NODE_SCAN / NODE_SCAN_LISTEN）的
 *    FREQ_PAIR 由 app_scan / app_scan_listen 在各自子阶段内联收帧处理，
 *    不走本函数（它们要直接操作自己的握手上下文与发帧收尾计时）
 * 5. 方向校验 + 频对一致性校验（地址越小越靠井上）：
 *    - peer > 本机（下级）：本机须允许有下级，且归一后的频对必须与本机
 *      已锁定的下行频对完全一致 → 刷新下级地址
 *    - peer < 本机（上级）：本机须有上级，且频对必须与已锁定的上行频对
 *      完全一致 → 刷新上级地址
 *    为什么是“比对”而不是“覆盖”：LINKED 期间频对是解调器的调谐依据，
 *    任何一帧杂散频对都不允许静默改写它；频对匹配本身就是认领凭证。
 *    换频必须走显式控制命令，不能由 ASK_FREQ_PAIR 隐式完成。
 * 6. 不回复：避免总线往复；回复只发生在握手内联通道
 *
 * @note 校验通过后由尾部的 app_node_fsm_on_freq_pair_received() 刷新活动方向并落盘
 */
static frame_handler_ret_t _handle_ask_freq_pair(const proto_frame_t *frame,
                                                  proto_frame_t *p_reply_buf,
                                                  uint8_t *p_reply_count)
{
    /* 本帧一律不回复：LINKED 期频点与地址已协商完成，只做一致性确认与地址刷新 */
    *p_reply_count = 0;

    /* 1. 载荷长度校验：必须正好 4 字节（f0_hz(2) + f1_hz(2)） */
    if (frame->payload_len != APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE)
    {
        return FRAME_HANDLER_ERR_PARAM;
    }

    /* 2. 源地址校验：SRC 必须是地址表内的单播地址（0x0~0xE）。
     *    广播地址 0xF 只允许出现在 DST；本机地址未初始化（0xFF）时一律拒收 */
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

    /* 3. 频点归一：小端解析后先消除传输误差（如 1020Hz → 1025Hz），
     *    后续比较与存储一律用表内标准值 */
    uint16_t rx_f0 = (uint16_t)((frame->payload[1] << 8) | frame->payload[0]);
    uint16_t rx_f1 = (uint16_t)((frame->payload[3] << 8) | frame->payload[2]);
    uint16_t f0_hz = APP_FREQ_NOT_LOCKED;
    uint16_t f1_hz = APP_FREQ_NOT_LOCKED;

    if (!_normalize_freq(rx_f0, &f0_hz) || !_normalize_freq(rx_f1, &f1_hz))
    {
        return FRAME_HANDLER_ERR_PARAM;  /* 频点超出容差，不在频点表内 */
    }

    /* 4. 方向校验 + 频点校验：地址越小越靠井上（上级地址 < 下级地址） */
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

        /* 被动监听方决选出频点后，期望与上级广播的频对一致。
         * 比较用归一后的标准值：传输误差（如 1020Hz→1025Hz）已在入口消化。
         * 频对匹配本身就是寻址手段：握手帧是广播，只有频点对得上的节点才认领。*/
        const app_freq_pair_t *p_uplink = app_msg_freq_uplink();
        if (p_uplink->f0_hz != f0_hz || p_uplink->f1_hz != f1_hz)
        {
            return FRAME_HANDLER_ERR_PARAM;  /* 频点不匹配，非当前会话的帧 */
        }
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
        /* LINKED：已链接，根据方向更新频点 */
        if (peer_addr > local_addr)
        {
            /* peer 是下级 */
            if (!app_node_fsm_has_downlink())
                return FRAME_HANDLER_ERR_ADDR_MISMATCH;
            if (app_msg_freq_set_downlink(f0_hz, f1_hz) != 0)
                return FRAME_HANDLER_ERR_PARAM;
            bsw_node_id_set_downstream(peer_addr);
        }
        else
        {
            /* peer 是上级 */
            if (!app_node_fsm_has_uplink())
                return FRAME_HANDLER_ERR_ADDR_MISMATCH;
            if (app_msg_freq_set_uplink(f0_hz, f1_hz) != 0)
                return FRAME_HANDLER_ERR_PARAM;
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
     *               回传 SRC 才能完成寻址。回复频对用归一后的标准值。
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
        p_reply->payload_len       = APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE;
        /* 回传归一后的标准频对（小端）：传输误差已在入口消化，
         * 回标准值可避免把误差二次传播给扫频方 */
        p_reply->payload[0] = (uint8_t)(f0_hz & 0xFFU);
        p_reply->payload[1] = (uint8_t)(f0_hz >> 8);
        p_reply->payload[2] = (uint8_t)(f1_hz & 0xFFU);
        p_reply->payload[3] = (uint8_t)(f1_hz >> 8);

        *p_reply_count = 1;
    }
    else if ((app_node_fsm_get_state() == NODE_SCAN)
             && (app_scan_get_phase() == SCAN_PHASE_WAIT_ASK_FREQ_PAIR))
    {
        /* 扫频方在 WAIT_FREQ_PAIR 阶段收到监听方的 FREQ_PAIR 回复，握手数据收集完成。
         * 下行频点由 WAIT_REPLY 阶段 ADC 检测到、地址由本帧学到，此时下行完整。
         * 三次握手精简：不再回 ACK，落盘并通告 app_scan 置建链完成标志，
         * 由 app_scan 上报 SCAN_EVENT_LINKED 完成转移。 */
        (void)app_msg_freq_persist();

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
 * @brief 处理电池低电告警
 * @param frame 告警帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：收到电池低电告警，响应处理
 * 载荷格式：[batt_pct(1)]
 */
static frame_handler_ret_t _handle_alarm_low_batt(const proto_frame_t *frame,
                                                   proto_frame_t *p_reply_buf,
                                                   uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 实现 LOW_BATT 告警处理 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理温度超限告警
 * @param frame 告警帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：收到温度超限告警，响应处理
 * 载荷格式：[current_temp(2)][limit_type(1)]
 */
static frame_handler_ret_t _handle_alarm_temp_over(const proto_frame_t *frame,
                                                    proto_frame_t *p_reply_buf,
                                                    uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 实现 TEMP_OVER 告警处理 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理气压超限告警
 * @param frame 告警帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：收到气压超限告警，响应处理
 * 载荷格式：[current_press(2)][limit_type(1)]
 */
static frame_handler_ret_t _handle_alarm_press_over(const proto_frame_t *frame,
                                                     proto_frame_t *p_reply_buf,
                                                     uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 实现 PRESS_OVER 告警处理 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理传感器故障告警
 * @param frame 告警帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 待实现：收到传感器故障告警，响应处理
 * 载荷格式：[fault_code(1)][fault_data(2)]
 */
static frame_handler_ret_t _handle_alarm_sensor_fault(const proto_frame_t *frame,
                                                       proto_frame_t *p_reply_buf,
                                                       uint8_t *p_reply_count)
{
    (void)frame;
    (void)p_reply_buf;
    (void)p_reply_count;
    /* TODO: 实现 SENSOR_FAULT 告警处理 */
    return FRAME_HANDLER_OK;
}

/**
 * @brief 处理链路失败告警
 * @param frame 告警帧
 * @param p_reply_buf 回复帧缓冲区
 * @param p_reply_count 输出：回复帧数量
 * @return 处理结果
 * 
 * @details
 * 载荷格式：1 字节打包双地址 (上报节点<<4)|其下级节点
 *
 * 主路径说明：ALARM 帧通常不经本函数——中继由跨侧透传分支逐跳转发
 * （并回 ACK），井上由角色门禁交 app_remote_cmd_on_frame 回显并回 ACK。
 * 本实现为兜底：解析断点位置并记录日志。
 */
static frame_handler_ret_t _handle_alarm_link_fail(const proto_frame_t *frame,
                                                    proto_frame_t *p_reply_buf,
                                                    uint8_t *p_reply_count)
{
    (void)p_reply_buf;

    /* 无需回复（ACK 由角色门禁/透传分支负责） */
    *p_reply_count = 0;

    if (frame->payload_len >= PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE)
    {
        unsigned node_addr = (unsigned)((frame->payload[0] >> 4) & PROTO_ADDR_NIBBLE_MASK);
        unsigned dn_addr   = (unsigned)(frame->payload[0] & PROTO_ADDR_NIBBLE_MASK);
        bsw_log("LINK_FAIL: between node %u and %u\r\n", node_addr, dn_addr);
    }

    return FRAME_HANDLER_OK;
}

/* ========== 通用辅助函数 ========== */

/**
 * @brief 判断帧是否是 ACK/NACK 确认帧
 * @param p_frame 待判断的帧
 * @return true 表示是 ACK/NACK，false 表示是普通数据帧
 * 
 * @details
 * ACK/NACK 帧特征：
 * - 类型为 PROTO_TYPE_ASK
 * - msg_num 为 PROTO_ASK_ACK 或 PROTO_ASK_NACK
 * 
 * 发送策略的区别：
 * - ACK/NACK：直接发送，不需要等待和重传（确认帧本身不需要确认）
 * - 其他帧：需要等待对方的 ACK 和自动重传保障
 */
static bool _is_ack_frame(const proto_frame_t *p_frame)
{
    if (p_frame == NULL)
    {
        return false;
    }
    
    if (p_frame->type_info.type == PROTO_TYPE_ASK)
    {
        return (p_frame->type_info.msg_num == PROTO_ASK_ACK ||
                p_frame->type_info.msg_num == PROTO_ASK_NACK);
    }
    
    return false;
}

/**
 * @brief 判断是否为建链握手回复帧（ASK_FREQ_PAIR）
 * @param p_frame 待判断的帧
 * @return true = 握手回复帧，应走"发完即走"通道
 *
 * @details
 * 为什么握手回复帧不能走带重传的通道：
 * 1. 扫频方收到回复后只学地址、不再回 ACK，所以这帧永远等不到确认；
 * 2. 走 app_msg_send_frame() 会占着发送缓冲区按 5s 超时重发 3 次，
 *    而此时本节点已经转入 LINKED 开始正常业务，重发会持续干扰链路 15 秒。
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
 * 为什么只有这三种会被中继透传：
 * 这三个 TYPE 是"端到端业务"，中继只负责把它从一侧搬运到另一侧；
 * ASK 属握手/确认（ACK/NACK/FREQ_PAIR/HEARTBEAT/ALIVE），是逐跳或在建链期
 * 使用的，不参与工作态跨侧透传——否则会把 ACK 的确认关系串位。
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
 * @brief 发送多个回复帧（智能选择发送方式）
 * @param p_frames 帧数组
 * @param count 帧数量
 * @return FRAME_HANDLER_OK 表示全部发送成功
 * 
 * @details
 * 智能发送策略：
 * - ACK/NACK 帧：调用 app_msg_send_ack()（直接发送，无需等待）
 * - 其他帧（查询应答、控制应答等）：调用 app_msg_send_frame()（等待 ACK，自动重传）
 * 
 * 为什么分类？
 * 1. ACK/NACK 只是确认收到，不需要二次确认（避免无限往复）
 * 2. 数据帧需要对方的 ACK 确认，才能确保可靠传输（重传保障）
 * 
 * @note 改进：相比旧设计，新增了 _is_ack_frame() 来识别确认帧，
 *       根据帧类型自动选择不同的发送策略，统一在此函数处理。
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
        
        if (_is_ack_frame(&p_frames[i]) || _is_handshake_reply_frame(&p_frames[i]))
        {
            /* ACK/NACK 与握手回复帧：直接发送，不等待对方确认 */
            send_ret = app_msg_send_ack(&p_frames[i]);
        }
        else
        {
            /* 数据帧：需要等待 ACK 和重传保障（内部默认 5000ms 超时） */
            send_ret = app_msg_send_frame(&p_frames[i]);
        }
        
        if (send_ret != MSG_SEND_OK)
        {
            return FRAME_HANDLER_ERR_SEND_FAIL;
        }
    }
    
    return FRAME_HANDLER_OK;
}

/**
 * @brief 组装 ACK 回复帧（通用）
 * @param req_frame 原始请求帧
 * @param p_ack_frame 输出：ACK 帧
 * 
 * @details
 * ACK 帧格式：
 * - DST = 接收帧的 SRC（回复给发送方）
 * - SRC = 本机地址
 * - TYPE = PROTO_TYPE_ASK
 * - MSG_NUM = PROTO_ASK_ACK
 * - SEQ = 接收帧的 SEQ
 * - PAYLOAD = 无
 * 
 * @note 为什么目的地址是 req_frame->addr.src：
 *       ACK 回复必须发给原始发送方，无论是上级、下级还是广播帧
 */
static void _make_ack_frame(const proto_frame_t *req_frame, proto_frame_t *p_ack_frame)
{
    p_ack_frame->addr.dst = req_frame->addr.src;  /* 回复给原始发送方 */
    p_ack_frame->addr.src = bsw_node_id_get();
    p_ack_frame->type_info.type = PROTO_TYPE_ASK;
    p_ack_frame->type_info.msg_num = PROTO_ASK_ACK;
    p_ack_frame->payload_len = 0;  /* ACK 无载荷 */
}

/**
 * @brief 组装 NACK 回复帧
 * @param req_frame 原始请求帧
 * @param err_code 错误码（见 proto_nack_code_t）
 * @param p_nack_frame 输出：NACK 帧
 * 
 * @details
 * NACK 帧格式：
 * - TYPE = PROTO_TYPE_ASK
 * - MSG_NUM = PROTO_ASK_NACK
 * - PAYLOAD[0] = err_code
 */
static void _make_nack_frame(const proto_frame_t *req_frame,
                             proto_frame_t *p_nack_frame)
{
    p_nack_frame->addr.dst = req_frame->addr.src;  /* 回复给发送方 */
    p_nack_frame->addr.src = bsw_node_id_get();
    p_nack_frame->type_info.type = PROTO_TYPE_ASK;
    p_nack_frame->type_info.msg_num = PROTO_ASK_NACK;
    p_nack_frame->payload_len = 0;  /* NACK 不携带错误码 */
}
