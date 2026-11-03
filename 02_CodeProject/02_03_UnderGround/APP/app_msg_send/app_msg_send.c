/**
 * @file    app_msg_send.c
 * @brief   消息发送模块实现 - 管理发送缓冲、重传和 ACK 处理
 *
 * 实现说明：
 * - 使用单个缓冲区存储待发送帧
 * - 记录发送时间戳、重试次数、超时时间
 * - 周期检测超时，自动重传
 * - 收到 ACK/NACK 时更新状态
 *
 * 状态机：
 *   空闲（is_waiting_ack=false）
 *       ↓ app_msg_send_frame()
 *   等待 ACK（is_waiting_ack=true, retry_count=0）
 *       ↓ 超时未收到
 *   重传（retry_count++, 重新发送）
 *       ↓ 再次等待 ACK
 *   等待 ACK（is_waiting_ack=true, retry_count>0）
 *       ↓ 收到 ACK 或达到最大重试
 *   空闲（清空缓冲区）
 */

#include "app_msg_send.h"
#include "bsw_proto.h"
#include "bsw_bfsk_mod.h"
#include "app_msg_freq.h"   /* 频点唯一权威源 + APP_MSG_FREQ_BIT_PERIOD_MS */
#include <string.h>

/* ========== 私有类型定义 ========== */

/**
 * @brief 发送缓冲区状态结构体
 * @rationale: 集中管理发送状态和打包的字节流，便于维护和扩展
 */
typedef struct
{
    uint8_t packed_buf[PROTO_FRAME_MAX];    /* 打包后的字节流（重传时直接用） */
    uint16_t packed_len;                    /* 打包后的字节数 */
    uint8_t retry_count;                    /* 重传次数（0 表示首次） */
    uint32_t last_send_time_ms;             /* 上一次发送的时间戳 */
    uint32_t timeout_ms;                    /* 超时时间 */
    bool is_waiting_ack;                    /* 是否在等待 ACK */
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
    s_tx_buffer.retry_count = 0;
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

/* ========== 公共 API 实现 ========== */

void app_msg_send_init(void)
{
    /* 为什么：初始化缓冲区和标志 */
    msg_send_clear_buffer();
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
    s_tx_buffer.retry_count = 0;
    s_tx_buffer.last_send_time_ms = 0;  /* 由 pump 发出时写入实际时刻 */
    s_tx_buffer.timeout_ms = MSG_SEND_DEFAULT_TIMEOUT_MS;  /* 固定为 5 秒 */
    
    return MSG_SEND_OK;
}

void app_msg_send_pump(uint32_t now_tick)
{
    if (!s_is_initialized)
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
    s_tx_buffer.last_send_time_ms = now_tick;  /* ACK 超时计时起点 */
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

    bsw_bfsk_mod_ret_t mod_ret = bsw_bfsk_mod_send(tx_buf, (uint16_t)tx_len);
    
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
    
    /* 为什么：只有在等待 ACK 时才处理 */
    if (!s_tx_buffer.is_waiting_ack)
    {
        return;
    }
    
    /* 停等式单帧缓冲：收到的 NACK 必然对应当前帧，无需序列号匹配 */
    
    /* 匹配 - 触发重传（如未达到最大次数） */
    if (s_tx_buffer.retry_count < MSG_SEND_MAX_RETRY)
    {
        /* 为什么：重传与首发走同一条物理层配置路径 */
        if (msg_send_load_freq() != MSG_SEND_OK)
        {
            return;
        }

        bsw_bfsk_mod_ret_t mod_ret = bsw_bfsk_mod_send(
            s_tx_buffer.packed_buf,
            s_tx_buffer.packed_len
        );
        
        if (mod_ret == BSW_BFSK_MOD_OK)
        {
            s_tx_buffer.retry_count++;
            s_tx_buffer.last_send_time_ms = 0;  /* 标记为刚发送 */
        }
        /* 否则：调制器故障，等待下一个 tick 中的超时处理 */
    }
    else
    {
        /* 为什么：达到最大重试次数，放弃并清空缓冲区 */
        msg_send_clear_buffer();
        
        /* TODO: 可在此处添加警报或日志，通知应用发送失败 */
    }
}

void app_msg_send_tick(uint32_t now_tick)
{
    if (!s_is_initialized)
    {
        return;
    }
    
    /* 为什么：仅在等待 ACK 时进行超时检测 */
    if (!s_tx_buffer.is_waiting_ack)
    {
        return;
    }
    
    /* 为什么：首次发送时记录时间戳 */
    if (s_tx_buffer.last_send_time_ms == 0)
    {
        s_tx_buffer.last_send_time_ms = now_tick;
        return;
    }
    
    /* 为什么：计算已等待时间，检测是否超时 */
    uint32_t elapsed_ms = now_tick - s_tx_buffer.last_send_time_ms;
    
    if (elapsed_ms >= s_tx_buffer.timeout_ms)
    {
        /* 超时 */
        if (s_tx_buffer.retry_count < MSG_SEND_MAX_RETRY)
        {
            /* 为什么：重传前重新装载频点，避免用错链路方向 */
            if (msg_send_load_freq() != MSG_SEND_OK)
            {
                return;
            }

            bsw_bfsk_mod_ret_t mod_ret = bsw_bfsk_mod_send(
                s_tx_buffer.packed_buf,
                s_tx_buffer.packed_len
            );
            
            if (mod_ret == BSW_BFSK_MOD_OK)
            {
                s_tx_buffer.retry_count++;
                s_tx_buffer.last_send_time_ms = now_tick;  /* 更新时间戳 */
                
                /* 可选：日志记录重传信息 */
                /* LOG_INFO("MSG_SEND: Retry %d", s_tx_buffer.retry_count); */
            }
        }
        else
        {
            /* 为什么：达到最大重试次数，放弃 */
            msg_send_clear_buffer();
            
            /* 可选：日志记录失败信息 */
            /* LOG_ERROR("MSG_SEND: Timeout after %d retries", MSG_SEND_MAX_RETRY); */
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
