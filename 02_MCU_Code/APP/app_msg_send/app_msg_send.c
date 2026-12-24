/**
 * @file    app_msg_send.c
 * @brief   消息发送模块 - 即发即忘的单帧暂存 + 同步发送服务
 *
 * 设计要点：
 * - 单帧暂存缓冲：app_msg_send_frame() / app_msg_send_ack() 只打包暂存；
 *   物理发送由调用方（FSM 的 TX 相位）显式调 app_msg_send_try_start() 启动。
 * - 中央互锁：try_start() 内部先 app_msg_receive_stop() 再 bsw_bfsk_mod_send()，
 *   半双工（要么解调、要么调制）由构造保证，任何调用方无法绕过"先停收"。
 * - app_msg_send_run(now) = bsw_bfsk_mod_run(now)，由 Fsm 任务每 tick 调用，
 *   推进调制器 WARMUP → SENDING → COOLDOWN → IDLE。
 * - 无链路层 ACK/NACK/重传：业务帧即发即忘（fire-and-forget）。
 *   端到端监督由井上主机通过 QUERY_HEARTBEAT / RESPOND_HEARTBEAT
 *   以及逐跳下游存活定时器（ALARM_LINK_FAIL / ALARM_LINK_RESTORE）完成。
 * - app_msg_send_ack() 为 ASK_FREQ_PAIR 握手帧的覆盖式暂存通道：
 *   包含扫频方广播请求和监听方单播回复；失败时清旧 pending，禁止误发。
 * - 线程模型：frame/ack/try_start/run 全部由 Fsm 任务调用（单槽串行化），
 *   无跨任务竞态。
 */

#include "app_msg_send.h"
#include "bsw_proto.h"
#include "bsw_bfsk_mod.h"
#include "app_msg_receive.h" /* 中央互锁：try_start 内先停解调 */
#include "app_msg_freq.h"   /* 频点权威 + APP_MSG_FREQ_BIT_PERIOD_MS */
#include "bsw_node_id.h"    /* 本机/上游地址：告警路由 */
#include <string.h>

/* ========== 内部类型 ========== */

/**
 * @brief 发送暂存缓冲
 * @rationale 单帧串行：任意时刻至多一帧暂存
 */
typedef struct
{
    uint8_t packed_buf[PROTO_FRAME_MAX];    /* 打包后字节流 */
    uint16_t packed_len;                    /* 打包后字节数 */
    app_freq_dir_t tx_dir;                  /* 本帧权威发送方向，随字节流一起暂存 */
    bool is_staged;                         /* 已暂存，尚未物理发出 */
} TxPendingBuffer_t;

/* ========== 模块状态 ========== */

/** 暂存缓冲（单帧串行：Fsm 任务写、try_start 消费） */
static TxPendingBuffer_t s_tx_buffer = {0};

/** 模块初始化标志 */
static bool s_is_initialized = false;

/* ========== 内部辅助 ========== */

/**
 * @brief 复位暂存缓冲至空闲状态
 */
static void msg_send_clear_buffer(void)
{
    s_tx_buffer.is_staged = false;
    s_tx_buffer.packed_len = 0;
    s_tx_buffer.tx_dir = APP_FREQ_DIR_UPLINK;

    /* 擦除缓冲内容，防止过期数据被误用 */
    memset(s_tx_buffer.packed_buf, 0, sizeof(s_tx_buffer.packed_buf));
}

/**
 * @brief 按最终逐跳帧头解析本帧的物理发送方向
 * @param p_frame 已完成路由组帧的待发送帧
 * @param p_out_dir 输出本帧方向
 * @return true = 地址与帧类型合法；false = 拒绝暂存
 *
 * @details 地址从井上到井下严格递增：单播 DST<本机走上行，DST>本机走下行。
 *          SRC 必须为本机；payload 的端到端地址不参与物理选频。
 *          广播仅允许扫频方 ASK_FREQ_PAIR，固定向未知下级发送。
 */
static bool msg_send_resolve_tx_dir(const proto_frame_t *p_frame,
                                    app_freq_dir_t *p_out_dir)
{
    uint8_t local_addr = bsw_node_id_get();
    if ((local_addr > BSW_NODE_ID_ADDR_MAX)
        || (p_frame->addr.src != local_addr))
    {
        return false;
    }

    if (p_frame->addr.dst == BSW_NODE_ADDR_BROADCAST)
    {
        if ((p_frame->type_info.type != PROTO_TYPE_ASK)
            || (p_frame->type_info.msg_num != PROTO_ASK_FREQ_PAIR))
        {
            return false;
        }
        *p_out_dir = APP_FREQ_DIR_DOWNLINK;
        return true;
    }

    if ((p_frame->addr.dst > BSW_NODE_ID_ADDR_MAX)
        || (p_frame->addr.dst == local_addr))
    {
        return false;
    }

    *p_out_dir = (p_frame->addr.dst < local_addr)
               ? APP_FREQ_DIR_UPLINK
               : APP_FREQ_DIR_DOWNLINK;
    return true;
}

/**
 * @brief 把当前发送方向的频对加载进调制器
 * @return 成功返回 MSG_SEND_OK
 *
 * @details
 * 每次物理发送前必须调用：
 * 1. bsw_bfsk_mod_send() 不校验 bit_period_ms；若不先 set_freq，
 *    符号周期为 0，整帧会瞬间发完，产生垃圾波形。
 * 2. app_msg_freq 是唯一频点权威；中继节点上/下行频对不同，
 *    故每次发送前按当前发送方向重新加载。
 */
static msg_send_ret_t msg_send_load_freq(void)
{
    const app_freq_pair_t *p_freq = app_msg_freq_tx_pair();

    /* 频点未锁定：无载波可用，拒绝发送 */
    if (!app_msg_freq_is_locked(p_freq))
    {
        return MSG_SEND_ERR_MOD_FAIL;
    }

    bsw_bfsk_mod_ret_t ret = bsw_bfsk_mod_set_freq(p_freq->f0_dhz,
                                                   p_freq->f1_dhz,
                                                   APP_MSG_FREQ_BIT_PERIOD_MS);

    return (ret == BSW_BFSK_MOD_OK) ? MSG_SEND_OK : MSG_SEND_ERR_MOD_FAIL;
}

/**
 * @brief 组装并暂存链路故障/恢复对的 ALARM 帧
 * @param msg PROTO_ALARM_LINK_FAIL 或 PROTO_ALARM_LINK_RESTORE
 * @param node_addr 检出故障/重建链路的节点（载荷字节 0）
 * @param down_addr 其下游邻居（载荷字节 1）
 * @return MSG_SEND_OK = 已暂存，由 try_start() 发出
 *
 * @details 无上游节点 = 无上报路径：静默丢弃（井上节点不会进入这些路径）。
 *          DST 填直接上级；最终发送方向仍由发送核心按帧头解析。
 */
static msg_send_ret_t msg_send_report_link_alarm(proto_alarm_msg_t msg,
                                                 uint8_t node_addr,
                                                 uint8_t down_addr)
{
    if (!bsw_node_id_has_upstream())
    {
        return MSG_SEND_ERR_PARAM;
    }

    proto_frame_t alarm;
    alarm.addr.dst = bsw_node_id_get_upstream();
    alarm.addr.src = bsw_node_id_get();
    alarm.type_info.type = PROTO_TYPE_ALARM;
    alarm.type_info.msg_num = (uint8_t)msg;
    alarm.payload[0] = node_addr;
    alarm.payload[1] = down_addr;
    alarm.payload_len = PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE;

    /* 告警向上行方向发送 */
    app_msg_freq_set_tx_dir(APP_FREQ_DIR_UPLINK);
    return app_msg_send_frame(&alarm);
}

/* ========== 对外接口 ========== */

void app_msg_send_init(void)
{
    msg_send_clear_buffer();
    s_is_initialized = true;
}

msg_send_ret_t app_msg_send_frame(const proto_frame_t *p_frame)
{
    if (!s_is_initialized)
    {
        return MSG_SEND_ERR_NOT_INIT;
    }

    if (p_frame == NULL)
    {
        return MSG_SEND_ERR_PARAM;
    }

    /* 单帧串行：已有暂存帧占用缓冲时拒绝新帧 */
    if (s_tx_buffer.is_staged)
    {
        return MSG_SEND_ERR_BUSY;
    }

    app_freq_dir_t tx_dir;
    if (!msg_send_resolve_tx_dir(p_frame, &tx_dir))
    {
        return MSG_SEND_ERR_PARAM;
    }

    /* 只打包暂存；物理发送由调用方在 TX 相位显式调
     * app_msg_send_try_start() 启动（调制器 IDLE 时才可发） */
    uint32_t packed_len_tmp = 0U;
    proto_err_t pack_ret = proto_frame_pack(
        s_tx_buffer.packed_buf,
        sizeof(s_tx_buffer.packed_buf),
        p_frame,
        &packed_len_tmp
    );

    if (pack_ret != PROTO_ERR_OK)
    {
        return MSG_SEND_ERR_PARAM;  /* 打包失败 */
    }

    /* pack 保证输出 ≤ 缓冲容量（PROTO_FRAME_MAX），窄化 uint16 安全；
     * 局部 uint32 接收避免 (uint32_t*)&uint16 成员的别名/越界写 */
    s_tx_buffer.packed_len = (uint16_t)packed_len_tmp;
    s_tx_buffer.tx_dir = tx_dir;
    s_tx_buffer.is_staged = true;
    return MSG_SEND_OK;
}

bool app_msg_send_try_start(void)
{
    bsw_bfsk_mod_ret_t mod_ret;

    if (!s_is_initialized)
    {
        return false;
    }

    if (!s_tx_buffer.is_staged)
    {
        return false;
    }

    /* 调制器仍忙（WARMUP/SENDING/COOLDOWN）：保留暂存，稍后重试 */
    if (bsw_bfsk_mod_get_state() != BSW_BFSK_MOD_IDLE)
    {
        return false;
    }

    /* 帧头解析出的 pending 方向最终覆盖任何历史全局方向，保证暂存期间发生
     * 其他路由/状态设置也不会改变本帧实际使用的频对。 */
    app_msg_freq_set_tx_dir(s_tx_buffer.tx_dir);
    if (msg_send_load_freq() != MSG_SEND_OK)
    {
        return false;  /* 频点未锁定：保留暂存，下个节拍重试 */
    }

    /* 中央互锁（半双工由构造保证）：任何物理发送前先停解调，
     * 调用方无法绕过"先停收再发" */
    app_msg_receive_stop();

    mod_ret = bsw_bfsk_mod_send(s_tx_buffer.packed_buf,
                                s_tx_buffer.packed_len);
    if (mod_ret != BSW_BFSK_MOD_OK)
    {
        return false;  /* 调制器拒绝：保留暂存，下个节拍重试 */
    }

    /* 即发即忘：调制器已拷贝字节（memcpy），缓冲可清空 */
    msg_send_clear_buffer();
    return true;
}

void app_msg_send_run(uint32_t now_tick)
{
    /* 推进调制器状态机（WARMUP → SENDING → COOLDOWN → IDLE），
     * 由 Fsm 任务每 tick 调用 */
    bsw_bfsk_mod_run(now_tick);
}

bool app_msg_send_has_pending(void)
{
    if (!s_is_initialized)
    {
        return false;
    }

    return s_tx_buffer.is_staged;
}

void app_msg_send_flush(void)
{
    if (!s_is_initialized)
    {
        return;
    }

    /* 丢弃暂存帧（调制器兜底超时 / 复位路径使用） */
    msg_send_clear_buffer();
}

msg_send_ret_t app_msg_send_ack(const proto_frame_t *p_frame)
{
    if (!s_is_initialized)
    {
        msg_send_clear_buffer();
        return MSG_SEND_ERR_NOT_INIT;
    }

    if (p_frame == NULL)
    {
        msg_send_clear_buffer();
        return MSG_SEND_ERR_PARAM;
    }

    /* 握手回复（ASK_FREQ_PAIR）：覆盖式打包进暂存缓冲，
     * 由调用方显式 try_start() 物理发送（握手路径跳过 LBT）。
     * 覆盖式写入：握手帧优先级高于可能残留的普通业务帧（断点续传的
     * 旧帧在重建链路前本就会被新链路流量替代），故不检查 is_staged。 */
    app_freq_dir_t tx_dir;
    if (!msg_send_resolve_tx_dir(p_frame, &tx_dir))
    {
        /* 覆盖通道失败必须 fail-closed，旧 pending 不得被误当成新握手帧发出。 */
        msg_send_clear_buffer();
        return MSG_SEND_ERR_PARAM;
    }

    uint32_t packed_len_tmp = 0U;
    proto_err_t pack_ret = proto_frame_pack(
        s_tx_buffer.packed_buf,
        sizeof(s_tx_buffer.packed_buf),
        p_frame,
        &packed_len_tmp
    );

    if (pack_ret != PROTO_ERR_OK)
    {
        msg_send_clear_buffer();
        return MSG_SEND_ERR_PARAM;
    }

    s_tx_buffer.packed_len = (uint16_t)packed_len_tmp;
    s_tx_buffer.tx_dir = tx_dir;
    s_tx_buffer.is_staged = true;
    return MSG_SEND_OK;
}

msg_send_ret_t app_msg_send_report_downlink_fail(uint8_t down_addr)
{
    return msg_send_report_link_alarm(PROTO_ALARM_LINK_FAIL,
                                      bsw_node_id_get(), down_addr);
}

msg_send_ret_t app_msg_send_report_downlink_restore(uint8_t down_addr)
{
    return msg_send_report_link_alarm(PROTO_ALARM_LINK_RESTORE,
                                      bsw_node_id_get(), down_addr);
}
