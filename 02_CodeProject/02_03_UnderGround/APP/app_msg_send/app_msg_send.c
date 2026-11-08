/**
 * @file    app_msg_send.c
 * @brief   消息发送模块实现 - 管理发送缓冲与心跳确认制投递保障
 *
 * 实现说明：
 * - 使用单个缓冲区存储待发送帧
 * - 记录发送时间戳、超时时间与确认阶段
 * - 周期检测超时，推进确认流程
 * - 收到 ACK/NACK/ALIVE 时更新状态
 *
 * 确认流程（无盲重传）：
 *   空闲（is_waiting_ack=false）
 *       ↓ app_msg_send_frame() + pump 物理发出
 *   等 ACK（phase=WAIT_ACK）
 *       ↓ 收到 ACK → 空闲（成功）
 *       ↓ 收到 NACK → 空闲（事务丢弃，链路活着）
 *       ↓ 超时 → 发 ASK_HEARTBEAT 探测
 *   等 ALIVE（phase=WAIT_ALIVE）
 *       ↓ 收到 ALIVE → 重发业务帧一次（phase=WAIT_ACK_FINAL）
 *       ↓ 超时 → 确认断链，上报 ALARM_LINK_FAIL → 空闲
 *   等最终 ACK（phase=WAIT_ACK_FINAL）
 *       ↓ 收到 ACK → 空闲（成功）
 *       ↓ 超时 / NACK → 上报 ALARM_LINK_FAIL → 空闲
 */

#include "app_msg_send.h"
#include "bsw_proto.h"
#include "bsw_bfsk_mod.h"
#include "app_msg_freq.h"   /* 频点唯一权威源 + APP_MSG_FREQ_BIT_PERIOD_MS */
#include "bsw_node_id.h"    /* 本机/上级地址：告警寻址 */
#include "bsw_log.h"        /* 告警无路由时的兜底日志 */
#include <string.h>

/* ========== 私有类型定义 ========== */

/**
 * @brief 发送确认阶段（无盲重传，心跳确认制）
 */
typedef enum
{
    TX_PHASE_WAIT_ACK = 0,      /* 首发，等 ACK；超时 → 发心跳探测 */
    TX_PHASE_WAIT_ALIVE,        /* 已发心跳探测，等 ALIVE；超时 → 上报链路故障 */
    TX_PHASE_WAIT_ACK_FINAL     /* ALIVE 后已重发一次业务帧；超时/NACK → 上报链路故障 */
} tx_phase_t;

/**
 * @brief 发送缓冲区状态结构体
 * @rationale: 集中管理发送状态和打包的字节流，便于维护和扩展
 */
typedef struct
{
    uint8_t packed_buf[PROTO_FRAME_MAX];    /* 打包后的字节流（重发时直接用） */
    uint16_t packed_len;                    /* 打包后的字节数 */
    tx_phase_t phase;                       /* 当前确认阶段 */
    bool alive_received;                    /* WAIT_ALIVE 期收到 ALIVE（由 tick 消费后重发） */
    uint8_t nack_count;                     /* 已收 NACK 次数（封顶 2 次，到达后不再重传） */
    bool nack_retransmit_pending;           /* NACK 触发的重发待执行（由 tick 统一执行） */
    uint32_t last_send_time_ms;             /* 当前阶段计时起点（0 = 波形还没发完） */
    uint32_t timeout_ms;                    /* 超时时间 */
    bool is_waiting_ack;                    /* 是否有帧在确认流程中 */
    bool is_staged;                         /* 是否已打包暂存（尚未物理发出） */
} TxPendingBuffer_t;

/* ========== 模块级静态变量 ========== */

/**
 * @brief 发送缓冲区
 * @rationale: 需要在函数调用间持久化，必须是静态
 * @thread-safe: 仅从主任务访问，无中断或多任务竞争
 */
static TxPendingBuffer_t s_tx_buffer = {0};

/**
 * @brief 模块初始化标志
 * @rationale: 防止未初始化时使用模块
 */
static bool s_is_initialized = false;

/**
 * @brief 发送冻结标志
 * @details true 时 pump / tick 停止一切物理发送与重传，但缓冲保留（断点续传）；
 *          app_msg_send_ack() 即时通道不受影响。
 *          NODE_SCAN 等状态置位，NODE_LINKED 解除。
 */
static bool s_tx_held = false;

/* ========== 私有函数 ========== */

/**
 * @brief 清空发送缓冲区
 * @return void
 *
 * @details
 * 为什么：将缓冲区恢复到初始空闲状态
 * 何时调用：
 * - 初始化时
 * - 收到 ACK 后
 * - 重传超时后
 */
static void msg_send_clear_buffer(void)
{
    s_tx_buffer.is_waiting_ack = false;
    s_tx_buffer.is_staged = false;
    s_tx_buffer.phase = TX_PHASE_WAIT_ACK;
    s_tx_buffer.alive_received = false;
    s_tx_buffer.nack_count = 0;
    s_tx_buffer.nack_retransmit_pending = false;
    s_tx_buffer.last_send_time_ms = 0;
    s_tx_buffer.timeout_ms = 0;
    s_tx_buffer.packed_len = 0;
    
    /* 为什么：清除缓冲区数据，防止误用旧数据 */
    memset(s_tx_buffer.packed_buf, 0, sizeof(s_tx_buffer.packed_buf));
}

/**
 * @brief 装载发送方向频点到调制器
 * @return msg_send_ret_t - MSG_SEND_OK 表示装载成功
 *
 * @details
 * 为什么每次发送前都必须装载：
 * 1. bsw_bfsk_mod_send() 只校验 data/len 和调制器状态，不校验 bit_period_ms。
 *    若从未调用过 set_freq，码元周期为 0，整帧会在一个 tick 内瞬间发完，
 *    空中波形完全错误，对端永远解不出来。
 * 2. 频点唯一权威源是 app_msg_freq；中继节点的上/下行频对不同，
 *    且收/发方向相互独立（可以收下行、发上行），每次发送前按
 *    发送方向重新装载，才不会用错频对。
 */
static msg_send_ret_t msg_send_load_freq(void)
{
    /* 发送用发侧频对 */
    const app_freq_pair_t *p_freq = app_msg_freq_tx_pair();

    /* 频点未锁定：物理层无载波可用，直接拒绍发送 */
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
 * @brief 发送心跳探测帧（ASK_HEARTBEAT，即时通道）
 * @return msg_send_ret_t - MSG_SEND_OK 表示探测帧已交给调制器
 *
 * @details
 * 业务帧等 ACK 超时后发送，用于区分"断链"与"瞬时丢帧"：
 * 目的地址直接取失败帧打包缓冲的 ADDR 高 4 位（DST），频点沿用
 * 当前发送方向频对（心跳与业务帧发往同一对端）。
 */
static msg_send_ret_t msg_send_heartbeat_probe(void)
{
    proto_frame_t hb;
    hb.addr.dst = (uint8_t)((s_tx_buffer.packed_buf[1] >> 4) & PROTO_ADDR_NIBBLE_MASK);
    hb.addr.src = bsw_node_id_get();
    hb.type_info.type = PROTO_TYPE_ASK;
    hb.type_info.msg_num = PROTO_ASK_HEARTBEAT;
    hb.payload_len = 0;

    uint8_t tx_buf[PROTO_FRAME_MAX];
    uint32_t tx_len = 0;
    if (proto_frame_pack(tx_buf, sizeof(tx_buf), &hb, &tx_len) != PROTO_ERR_OK)
    {
        return MSG_SEND_ERR_PARAM;
    }

    if (msg_send_load_freq() != MSG_SEND_OK)
    {
        return MSG_SEND_ERR_MOD_FAIL;
    }

    /* 心跳探测属故障恢复链路，绕过发前监听尽快发出 */
    if (msg_send_mod_send_direct(tx_buf, (uint16_t)tx_len) != BSW_BFSK_MOD_OK)
    {
        return MSG_SEND_ERR_MOD_FAIL;
    }

    return MSG_SEND_OK;
}

/**
 * @brief 上报链路失败告警（ALARM_LINK_FAIL）
 *
 * @details
 * 心跳确认失败（或 ALIVE 后重发仍超时）时调用：
 * - 仅当断的是下行链路且本机有上级时才可能发出告警；
 *   上行断裂时上报通道本身已丢失，只清缓冲并打日志，
 *   上行失联由 app_link 断链流程（转 SCAN_LISTEN）兜底。
 * - 告警载荷 1 字节打包断点位置：(本机地址<<4)|失败帧目的地址（下级）。
 * - 告警本身走 app_msg_send_frame() 可靠发送（暂存 + 等 ACK）。
 */
static void msg_send_report_link_fail(void)
{
    /* 失败帧的目的地址 = 断裂链路的对端（下级），取打包缓冲 ADDR 高 4 位 */
    uint8_t dn_addr = (uint8_t)((s_tx_buffer.packed_buf[1] >> 4) & PROTO_ADDR_NIBBLE_MASK);

    bool can_report = (app_msg_freq_get_tx_dir() == APP_FREQ_DIR_DOWNLINK)
                      && bsw_node_id_has_upstream();

    proto_frame_t alarm;
    if (can_report)
    {
        alarm.addr.dst = bsw_node_id_get_upstream();
        alarm.addr.src = bsw_node_id_get();
        alarm.type_info.type = PROTO_TYPE_ALARM;
        alarm.type_info.msg_num = PROTO_ALARM_LINK_FAIL;
        alarm.payload[0] = (uint8_t)((uint8_t)(bsw_node_id_get() << 4)
                                     | (dn_addr & PROTO_ADDR_NIBBLE_MASK));
        alarm.payload_len = PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE;
    }

    /* 失败业务帧一律清空（无论能否上报） */
    msg_send_clear_buffer();

    if (can_report)
    {
        /* 活动链路切回上行：告警向上发，节点回到"对上监听"常态等扫频命令 */
        app_msg_freq_set_tx_dir(APP_FREQ_DIR_UPLINK);
        (void)app_msg_send_frame(&alarm);
    }
    else
    {
        bsw_log("MSG_SEND: link fail, no report route\r\n");
    }
}

msg_send_ret_t app_msg_send_report_downlink_fail(uint8_t down_addr)
{
    /* 无上级则无上报路由：静默放弃（井上节点不进入透传拦截场景） */
    if (!bsw_node_id_has_upstream())
    {
        return MSG_SEND_ERR_PARAM;
    }

    proto_frame_t alarm;
    alarm.addr.dst = bsw_node_id_get_upstream();
    alarm.addr.src = bsw_node_id_get();
    alarm.type_info.type = PROTO_TYPE_ALARM;
    alarm.type_info.msg_num = PROTO_ALARM_LINK_FAIL;
    alarm.payload[0] = (uint8_t)((uint8_t)(bsw_node_id_get() << 4)
                                 | (down_addr & PROTO_ADDR_NIBBLE_MASK));
    alarm.payload_len = PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE;

    /* 告警向上发：发送方向固定切回上行，走可靠发送（暂存 + 等 ACK） */
    app_msg_freq_set_tx_dir(APP_FREQ_DIR_UPLINK);
    return app_msg_send_frame(&alarm);
}

/**
 * @brief 绕过发前监听直接发送（应答/重传类发送专用）
 * @details 这类发送时对端正掐着 4s 超时等待（等 ACK / 等重传 / 等 ALIVE 后续），
 *          监听等待（最坏 500ms）会蚕食对端超时余量；且此刻网络事务串行，
 *          "总线忙"大概率是刚收完的帧的尾巴，等待无意义。
 *          采用保存/恢复模式，不破坏扫频/握手阶段的模块级关闭状态。
 */
static bsw_bfsk_mod_ret_t msg_send_mod_send_direct(const uint8_t *data, uint16_t len)
{
    bool listen_saved = bsw_bfsk_mod_listen_enabled();

    bsw_bfsk_mod_enable_listen(false);
    bsw_bfsk_mod_ret_t ret = bsw_bfsk_mod_send(data, len);
    bsw_bfsk_mod_enable_listen(listen_saved);

    return ret;
}

/* ========== 公共 API 实现 ========== */

void app_msg_send_init(void)
{
    /* 为什么：初始化缓冲区和标志 */
    msg_send_clear_buffer();
    s_tx_held = false;
    s_is_initialized = true;
}

msg_send_ret_t app_msg_send_frame(const proto_frame_t *p_frame)
{
    /* 参数检查 */
    if (!s_is_initialized)
    {
        return MSG_SEND_ERR_NOT_INIT;
    }
    
    if (p_frame == NULL)
    {
        return MSG_SEND_ERR_PARAM;
    }
    
    /* 单帧串行：缓冲区被暂存帧或等待 ACK 的帧占用时拒绝新帧 */
    if (s_tx_buffer.is_waiting_ack || s_tx_buffer.is_staged)
    {
        return MSG_SEND_ERR_BUSY;
    }
    
    /* 为什么：只打包暂存，不立即物理发送。物理发送由 app_msg_send_pump()
     * 在调制器回到 IDLE 后逐帧执行，避免背靠背多帧（ACK + 数据/转发）在同一
     * tick 连续 mod_send() 撞调制器忙（ERR_STATE）而丢失 */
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
    
    /* 标记为已暂存，等待 pump 发出 */
    s_tx_buffer.is_staged = true;
    s_tx_buffer.phase = TX_PHASE_WAIT_ACK;
    s_tx_buffer.alive_received = false;
    s_tx_buffer.nack_count = 0;
    s_tx_buffer.nack_retransmit_pending = false;
    s_tx_buffer.last_send_time_ms = 0;  /* 由 pump 发出时写入实际时刻 */
    s_tx_buffer.timeout_ms = MSG_SEND_DEFAULT_TIMEOUT_MS;
    
    return MSG_SEND_OK;
}

void app_msg_send_pump(uint32_t now_tick)
{
    if (!s_is_initialized)
    {
        return;
    }
    
    /* 冻结期（NODE_SCAN 等状态）不做物理发送，暂存帧保留供续传 */
    if (s_tx_held)
    {
        return;
    }

    /* 没有暂存帧不做事 */
    if (!s_tx_buffer.is_staged)
    {
        return;
    }
    
    /* 调制器还忙（WARMUP/SENDING/COOLDOWN）时保持暂存，等回 IDLE 再逐帧发 */
    if (bsw_bfsk_mod_get_state() != BSW_BFSK_MOD_IDLE)
    {
        return;
    }
    
    if (msg_send_load_freq() != MSG_SEND_OK)
    {
        return;  /* 频点未锁定/装载失败，保持暂存等下一 tick 重试 */
    }
    
    bsw_bfsk_mod_ret_t mod_ret = bsw_bfsk_mod_send(
        s_tx_buffer.packed_buf,
        s_tx_buffer.packed_len
    );
    
    if (mod_ret != BSW_BFSK_MOD_OK)
    {
        return;  /* 调制器拒绝，保持暂存等下一 tick 重试 */
    }
    
    /* 已物理发出：暂存转等待 ACK */
    s_tx_buffer.is_staged = false;
    s_tx_buffer.is_waiting_ack = true;
    s_tx_buffer.last_send_time_ms = 0;  /* 计时起点延后：等调制器发完回 IDLE 再记 */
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
    
    /* 丢弃尚未发出的暂存帧，避免调制器兜底超时/复位后残留 staged 被误发 */
    s_tx_buffer.is_staged = false;
    s_tx_buffer.packed_len = 0;
    memset(s_tx_buffer.packed_buf, 0, sizeof(s_tx_buffer.packed_buf));
}

void app_msg_send_hold(void)
{
    /* 为什么：只冻结 pump / 重传路径，缓冲保留供断点续传；
     * app_msg_send_ack() 即时通道（握手帧）有意不门禁，扫频期握手照常 */
    s_tx_held = true;
}

void app_msg_send_permit(void)
{
    s_tx_held = false;
}

msg_send_ret_t app_msg_send_ack(const proto_frame_t *p_frame)
{
    /* 参数检查 */
    if (!s_is_initialized)
    {
        return MSG_SEND_ERR_NOT_INIT;
    }
    
    if (p_frame == NULL)
    {
        return MSG_SEND_ERR_PARAM;
    }
    
    /* 为什么：ACK/NACK 帧不需要等待和重传，直接打包发送 */
    uint8_t tx_buf[PROTO_FRAME_MAX];
    uint32_t tx_len = 0;
    
    proto_err_t pack_ret = proto_frame_pack(
        tx_buf,
        sizeof(tx_buf),
        p_frame,
        &tx_len
    );
    
    if (pack_ret != PROTO_ERR_OK)
    {
        return MSG_SEND_ERR_PARAM;
    }
    
    /* 为什么：调用调制器发送，发完即走，不保存到缓冲区 */
    /* 为什么：先装载频点，再发完即走，不保存到缓冲区 */
    if (msg_send_load_freq() != MSG_SEND_OK)
    {
        return MSG_SEND_ERR_MOD_FAIL;
    }

    /* ACK/NACK/ALIVE 等应答帧：对端正掐着超时在等，绕过发前监听直接发 */
    bsw_bfsk_mod_ret_t mod_ret = msg_send_mod_send_direct(tx_buf, (uint16_t)tx_len);
    
    if (mod_ret != BSW_BFSK_MOD_OK)
    {
        return MSG_SEND_ERR_MOD_FAIL;
    }
    
    return MSG_SEND_OK;
}

void app_msg_send_notify_ack(void)
{
    if (!s_is_initialized)
    {
        return;
    }
    
    /* 为什么：只有在等待 ACK 时才处理 */
    if (!s_tx_buffer.is_waiting_ack)
    {
        return;
    }
    
    /* 停等式单帧缓冲：收到的 ACK 必然对应当前帧，直接清空表示成功 */
    msg_send_clear_buffer();
}

void app_msg_send_notify_nack(void)
{
    if (!s_is_initialized)
    {
        return;
    }
    
    /* 为什么：只有在确认流程中才处理 */
    if (!s_tx_buffer.is_waiting_ack)
    {
        return;
    }
    
    /* 语义：NACK = 帧到达对端但被噪声打坏（CRC 校验失败），快速重传有效。
     * 最多按 2 次 NACK 重传；封顶后不再重传（封顶后的处理逻辑待讨论，
     * 当前先丢弃事务）。 */
    if (s_tx_buffer.nack_count == 0)
    {
        s_tx_buffer.nack_count = 1;
        s_tx_buffer.nack_retransmit_pending = true;

        /* NACK 本身证明链路活着：若正在等 ALIVE，取消心跳等待 */
        if (s_tx_buffer.phase == TX_PHASE_WAIT_ALIVE)
        {
            s_tx_buffer.phase = TX_PHASE_WAIT_ACK;
            s_tx_buffer.alive_received = false;
        }
    }
    else
    {
        /* 第 2 次 NACK：不再重传，丢弃事务（后续处理逻辑待讨论） */
        msg_send_clear_buffer();
    }
}

void app_msg_send_notify_alive(void)
{
    if (!s_is_initialized)
    {
        return;
    }

    /* 仅"ACK 超时已发心跳探测"阶段有效，其余阶段忽略 */
    if ((!s_tx_buffer.is_waiting_ack) || (s_tx_buffer.phase != TX_PHASE_WAIT_ALIVE))
    {
        return;
    }

    /* 为什么只置标志：真正的重发由 tick（Tx 任务）统一执行，
     * 避免在 Fsm 任务上下文直接操作调制器造成跨任务竞争 */
    s_tx_buffer.alive_received = true;
}

void app_msg_send_tick(uint32_t now_tick)
{
    if (!s_is_initialized)
    {
        return;
    }
    
    /* 冻结期（NODE_SCAN 等状态）不做超时重传结算，帧保留供续传 */
    if (s_tx_held)
    {
        return;
    }

    /* 为什么：仅在确认流程中做超时检测 */
    if (!s_tx_buffer.is_waiting_ack)
    {
        return;
    }

    /* NACK 触发的重传：帧到达对端但被噪声打坏，尽快重发（最多 2 次 NACK） */
    if (s_tx_buffer.nack_retransmit_pending)
    {
        if (msg_send_load_freq() != MSG_SEND_OK)
        {
            /* 频点丢失（正常流程不应发生）：按链路故障上报 */
            msg_send_report_link_fail();
            return;
        }

        if (msg_send_mod_send_direct(s_tx_buffer.packed_buf, s_tx_buffer.packed_len)
            == BSW_BFSK_MOD_OK)
        {
            s_tx_buffer.nack_retransmit_pending = false;
            s_tx_buffer.phase = TX_PHASE_WAIT_ACK;
            s_tx_buffer.last_send_time_ms = 0;  /* 计时起点延后到波形发完 */
        }
        /* 调制器忙：保持 pending，下一 tick 重试 */
        return;
    }

    /* 等 ALIVE 阶段收到 ALIVE：重发业务帧一次（仅一次） */
    if ((s_tx_buffer.phase == TX_PHASE_WAIT_ALIVE) && s_tx_buffer.alive_received)
    {
        if (msg_send_load_freq() != MSG_SEND_OK)
        {
            /* 频对丢失（正常流程不应发生）：按链路故障上报 */
            msg_send_report_link_fail();
            return;
        }

        if (msg_send_mod_send_direct(s_tx_buffer.packed_buf, s_tx_buffer.packed_len)
            == BSW_BFSK_MOD_OK)
        {
            s_tx_buffer.alive_received = false;
            s_tx_buffer.phase = TX_PHASE_WAIT_ACK_FINAL;
            s_tx_buffer.last_send_time_ms = 0;  /* 计时起点延后到波形发完 */
        }
        /* 调制器忙：保留 alive 标志，下一 tick 重试 */
        return;
    }
    
    /* 为什么：超时计时从“自己发完波形”才开始，而非从发起发送的时刻。
     * 自己的发送时长（packed_len × 8 × 40ms）随帧长变化，若计入超时，
     * 长帧会压缩甚至耗尽等待对端应答的窗口。
     * last_send_time_ms==0 表示“波形还没发完”：等调制器走完
     * SENDING→COOLDOWN→IDLE 回到 IDLE 后，才记录真实计时起点。 */
    if (s_tx_buffer.last_send_time_ms == 0)
    {
        if (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE)
        {
            s_tx_buffer.last_send_time_ms = now_tick;
        }
        return;
    }
    
    /* 为什么：计算已等待时间，检测是否超时 */
    uint32_t elapsed_ms = now_tick - s_tx_buffer.last_send_time_ms;
    
    if (elapsed_ms >= s_tx_buffer.timeout_ms)
    {
        /* 超时：按确认阶段分流（无盲重传） */
        switch (s_tx_buffer.phase)
        {
            case TX_PHASE_WAIT_ACK:
                /* 首发超时：发心跳探测，用对端响应区分断链与瞬时丢帧 */
                if (msg_send_heartbeat_probe() == MSG_SEND_OK)
                {
                    s_tx_buffer.phase = TX_PHASE_WAIT_ALIVE;
                    s_tx_buffer.last_send_time_ms = 0;  /* 等心跳波形发完再计时 */
                }
                /* 发送失败：下一 tick 重试探测 */
                break;

            case TX_PHASE_WAIT_ALIVE:
                /* 心跳无响应：确认断链，上报故障 */
                msg_send_report_link_fail();
                break;

            case TX_PHASE_WAIT_ACK_FINAL:
            default:
                /* ALIVE 后重发仍无 ACK：按约定上报链路故障 */
                msg_send_report_link_fail();
                break;
        }
    }
}

bool app_msg_send_is_busy(void)
{
    if (!s_is_initialized)
    {
        return false;
    }
    
    return s_tx_buffer.is_waiting_ack;
}

msg_send_ret_t app_msg_send_get_buffered_frame(proto_frame_t *p_frame)
{
    if (!s_is_initialized)
    {
        return MSG_SEND_ERR_NOT_INIT;
    }
    
    if (p_frame == NULL)
    {
        return MSG_SEND_ERR_PARAM;
    }
    
    /* 为什么：已不再保存原始帧，仅保存打包后的字节流 */
    /* 此接口已废弃，无法提供原始帧数据 */
    (void)p_frame;  /* 避免编译警告 */
    
    return MSG_SEND_ERR_PARAM;  /* 不支持此操作 */
}
