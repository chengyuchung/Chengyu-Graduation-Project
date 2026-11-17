/**
 * @file    app_msg_send.c
 * @brief   消息发送模块 - 即发即忘的单帧暂存发送
 *
 * 设计要点：
 * - 单帧暂存缓冲：app_msg_send_frame() / app_msg_send_ack() 只打包暂存；
 *   app_msg_send_pump() 在调制器 IDLE 时执行物理发送。
 * - 无链路层 ACK/NACK/重传：业务帧即发即忘（fire-and-forget）。
 *   端到端监督由井上主机通过 QUERY_HEARTBEAT / RESPOND_HEARTBEAT
 *   以及逐跳下游存活定时器（ALARM_LINK_FAIL / ALARM_LINK_RESTORE）完成。
 * - app_msg_send_ack() 为握手回复（仅 ASK_FREQ_PAIR）的直发通道：
 *   打包进暂存缓冲并标记 is_direct，由 pump 绕过发送前监听发出。
 * - hold/permit 在 NODE_SCAN 期间冻结普通泵发（直发帧不受冻结）；
 *   暂存帧保留实现断点续传。
 * - 线程模型：唯一的物理发送点收敛在 app_msg_send_pump()（Tx 任务），
 *   消除 Fsm 任务直发 bsw_bfsk_mod_send 造成的跨任务竞态；frame/ack 仅由
 *   Fsm 任务写缓冲，pump 仅由 Tx 任务消费缓冲（单槽 + is_staged 串行化）。
 */

#include "app_msg_send.h"
#include "bsw_proto.h"
#include "bsw_bfsk_mod.h"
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
    bool is_staged;                         /* 已暂存，尚未物理发出 */
    bool is_direct;                         /* true=握手直发（绕过监听）；false=普通帧（走监听） */
} TxPendingBuffer_t;

/* ========== 模块状态 ========== */

/** 暂存缓冲（单帧串行：Fsm 任务写、Tx 任务泵发时消费） */
static TxPendingBuffer_t s_tx_buffer = {0};

/** 模块初始化标志 */
static bool s_is_initialized = false;

/**
 * 发送冻结标志：
 * true = 泵发停止物理发送，但暂存帧保留（断点续传）；
 * 进入 NODE_SCAN 时置位，回到 NODE_LINKED 时清除。
 * 直发通道 app_msg_send_ack()（握手帧）有意不受冻结门控。
 */
static bool s_tx_held = false;

/* ========== 内部辅助 ========== */

/**
 * @brief 复位暂存缓冲至空闲状态
 */
static void msg_send_clear_buffer(void)
{
    s_tx_buffer.is_staged = false;
    s_tx_buffer.is_direct = false;
    s_tx_buffer.packed_len = 0;

    /* 擦除缓冲内容，防止过期数据被误用 */
    memset(s_tx_buffer.packed_buf, 0, sizeof(s_tx_buffer.packed_buf));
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

    bsw_bfsk_mod_ret_t ret = bsw_bfsk_mod_set_freq(p_freq->f0_hz,
                                                   p_freq->f1_hz,
                                                   APP_MSG_FREQ_BIT_PERIOD_MS);

    return (ret == BSW_BFSK_MOD_OK) ? MSG_SEND_OK : MSG_SEND_ERR_MOD_FAIL;
}

static bsw_bfsk_mod_ret_t msg_send_mod_send_direct(const uint8_t *data, uint16_t len);

/**
 * @brief 绕过发送前监听的直发（仅握手回复使用）
 * @details 握手期间对端正以紧凑超时等待；监听等待（最坏 500ms）会吃掉
 *          对端的超时余量。保存/恢复模式保证模块级"禁用监听"状态
 *          （扫频各阶段使用）不受影响。
 */
static bsw_bfsk_mod_ret_t msg_send_mod_send_direct(const uint8_t *data, uint16_t len)
{
    bool listen_saved = bsw_bfsk_mod_listen_enabled();

    bsw_bfsk_mod_enable_listen(false);
    bsw_bfsk_mod_ret_t ret = bsw_bfsk_mod_send(data, len);
    bsw_bfsk_mod_enable_listen(listen_saved);

    return ret;
}

/**
 * @brief 组装并暂存链路故障/恢复对的 ALARM 帧
 * @param msg PROTO_ALARM_LINK_FAIL 或 PROTO_ALARM_LINK_RESTORE
 * @param node_addr 检出故障/重建链路的节点（载荷高 4 位）
 * @param down_addr 其下游邻居（载荷低 4 位）
 * @return MSG_SEND_OK = 已暂存，由泵发发出
 *
 * @details 无上游节点 = 无上报路径：静默丢弃（井上节点不会进入这些路径）。
 *          发送方向强制切为上行。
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
    alarm.payload[0] = (uint8_t)(((uint8_t)(node_addr << 4) & (uint8_t)0xF0u)
                                 | (down_addr & PROTO_ADDR_NIBBLE_MASK));
    alarm.payload_len = PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE;

    /* 告警向上行方向发送 */
    app_msg_freq_set_tx_dir(APP_FREQ_DIR_UPLINK);
    return app_msg_send_frame(&alarm);
}

/* ========== 对外接口 ========== */

void app_msg_send_init(void)
{
    msg_send_clear_buffer();
    s_tx_held = false;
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

    /* 只打包暂存；物理发送在 app_msg_send_pump() 中待调制器回到
     * IDLE 后执行（避免背靠背 mod_send 冲突） */
    proto_err_t pack_ret = proto_frame_pack(
        s_tx_buffer.packed_buf,
        sizeof(s_tx_buffer.packed_buf),
        p_frame,
        (uint32_t *)&s_tx_buffer.packed_len
    );

    if (pack_ret != PROTO_ERR_OK)
    {
        return MSG_SEND_ERR_PARAM;  /* 打包失败 */
    }

    s_tx_buffer.is_direct = false;
    s_tx_buffer.is_staged = true;
    return MSG_SEND_OK;
}

void app_msg_send_pump(uint32_t now_tick)
{
    (void)now_tick;

    if (!s_is_initialized)
    {
        return;
    }

    /* 冻结（NODE_SCAN）只拦普通业务帧；握手直发帧必须发出 */
    if (s_tx_held && !s_tx_buffer.is_direct)
    {
        return;
    }

    if (!s_tx_buffer.is_staged)
    {
        return;
    }

    /* 调制器仍忙（WARMUP/SENDING/COOLDOWN）：保留暂存，稍后重试 */
    if (bsw_bfsk_mod_get_state() != BSW_BFSK_MOD_IDLE)
    {
        return;
    }

    if (msg_send_load_freq() != MSG_SEND_OK)
    {
        return;  /* 频点未锁定：保留暂存，下个节拍重试 */
    }

    /* 唯一物理发送点：普通帧 / 握手帧均在本任务（Tx）串行发出，
     * 消除 Fsm 任务直发 bsw_bfsk_mod_send 造成的跨任务竞态 */
    bsw_bfsk_mod_ret_t mod_ret;
    if (s_tx_buffer.is_direct)
    {
        /* 握手帧：对端正以紧凑超时等待，绕过发送前监听 */
        mod_ret = msg_send_mod_send_direct(s_tx_buffer.packed_buf,
                                           s_tx_buffer.packed_len);
    }
    else
    {
        mod_ret = bsw_bfsk_mod_send(s_tx_buffer.packed_buf,
                                    s_tx_buffer.packed_len);
    }

    if (mod_ret != BSW_BFSK_MOD_OK)
    {
        return;  /* 调制器拒绝：保留暂存，下个节拍重试 */
    }

    /* 即发即忘：调制器已拷贝字节（memcpy），缓冲可清空 */
    msg_send_clear_buffer();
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

void app_msg_send_hold(void)
{
    /* 仅冻结泵发；缓冲保留供断点续传。
     * app_msg_send_ack()（握手帧）有意绕过该门控 */
    s_tx_held = true;
}

void app_msg_send_permit(void)
{
    s_tx_held = false;
}

msg_send_ret_t app_msg_send_ack(const proto_frame_t *p_frame)
{
    if (!s_is_initialized)
    {
        return MSG_SEND_ERR_NOT_INIT;
    }

    if (p_frame == NULL)
    {
        return MSG_SEND_ERR_PARAM;
    }

    /* 握手回复（ASK_FREQ_PAIR）：打包进暂存缓冲并标记直发，
     * 由 app_msg_send_pump() 在 Tx 任务统一物理发送（绕过监听）。
     * 覆盖式写入：握手帧优先级高于可能残留的普通业务帧（断点续传的
     * 旧帧在重建链路前本就会被新链路流量替代），故不检查 is_staged。 */
    proto_err_t pack_ret = proto_frame_pack(
        s_tx_buffer.packed_buf,
        sizeof(s_tx_buffer.packed_buf),
        p_frame,
        (uint32_t *)&s_tx_buffer.packed_len
    );

    if (pack_ret != PROTO_ERR_OK)
    {
        return MSG_SEND_ERR_PARAM;
    }

    s_tx_buffer.is_direct = true;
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
