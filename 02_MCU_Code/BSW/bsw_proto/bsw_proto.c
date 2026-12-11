/**
 * @file    bsw_proto.c
 * @brief   BFSK 链路统一协议帧 - BSW 层实现
 *
 * 依据 01_docs/02_design/统一帧协议.md。
 *
 * 实现要点：
 *   - CRC-16/CCITT-FALSE：poly=0x1021, init=0xFFFF, refin/refout=false, xorout=0x0000
 *     按位计算，0 ROM 开销。
 *   - 转义：仅对 PAYLOAD 和 CRC16 字段做 0xFE / 01/02/03 替换；
 *     HEAD/DST/SRC/TYPE_INFO 直接原样写入。
 *   - pack 顺序：HEAD → DST → SRC → TYPE_INFO → 转义 PAYLOAD → 转义 CRC16(低字节先)
 *     （无 LEN、无 TAIL；PAYLOAD 字节数由 TYPE_INFO 查表定长）
 *   - unpack：校验 HEAD → 读 DST/SRC/TYPE_INFO → 查表得定长 → 按计数解转义
 *             PAYLOAD+CRC16 → 计算 CRC16 校验（CRC 收满即整帧结束）
 *
 * @dependency  bsw_proto.h, bsw_node_id.h
 */

#include "bsw_proto.h"
#include "bsw_node_id.h"
#include "bsw_log.h"

#include <string.h>     /* 当前未使用，预留 */

/* ========== ESC 转义标记字节（仅 pack/unpack 内部用）========== */
/*
 *  0x01 → 0xFF
 *  0x02 → 0x00
 *  0x03 → 0xFE
 */
#define PROTO_ESC_MARK_HEAD  0x01u
#define PROTO_ESC_MARK_ZERO  0x02u
#define PROTO_ESC_MARK_ESC   0x03u

/* ========== CRC-16/CCITT-FALSE（按位计算版）========== */

uint16_t proto_crc_calc(const uint8_t *data, uint32_t len)
{
    /* poly 0x1021, init 0xFFFF, MSB-first, refin=false, refout=false, xorout=0 */
    uint16_t crc = 0xFFFFu;
    if (data == NULL) {
        return crc;
    }
    for (uint32_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t j = 0; j < 8; ++j) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* ========== TYPE_INFO 编码 ========== */
/* DST/SRC 各占 1 字节（8 bit 字段），线缆上直接按字节读写，不再 nibble 打包。 */

uint8_t proto_type_info_pack(const proto_type_info_t *t)
{
    if (t == NULL) {
        return 0;
    }
    return (uint8_t)(((uint8_t)t->type << 4)
                    | (t->msg_num & PROTO_MSG_NUM_MASK));
}

void proto_type_info_unpack(uint8_t packed, proto_type_info_t *t)
{
    if (t == NULL) {
        return;
    }
    t->type    = (proto_type_t)((packed >> 4) & PROTO_MSG_NUM_MASK);
    t->msg_num = (uint8_t)(packed & PROTO_MSG_NUM_MASK);
}

/* ========== TYPE_INFO → PAYLOAD 定长查表 ========== */
/*
 * 删除 LEN 字段后，PAYLOAD 字节数的唯一来源。显式枚举每个合法 (TYPE,MSG_NUM)，
 * 长度全部引用 bsw_proto.h 的 *_PAYLOAD_SIZE 宏（单一事实源）；废弃/未知 ID 拒收。
 * 接收状态机 / unpack / validate / pack 共用此表，确保帧边界一致。
 */
proto_err_t proto_payload_len_lookup(uint8_t type_info, uint8_t *p_len)
{
    proto_type_info_t t;
    uint8_t len;

    if (p_len == NULL) {
        return PROTO_ERR_BUF_TOO_SMALL;
    }
    proto_type_info_unpack(type_info, &t);

    switch (t.type) {
        case PROTO_TYPE_QUERY:
            switch (t.msg_num) {
                case PROTO_QUERY_TEMP_PRESS:
                case PROTO_QUERY_BATTERY:
                case PROTO_QUERY_FREQ:
                case PROTO_QUERY_HEARTBEAT:
                    len = PROTO_CMD_PAYLOAD_SIZE;
                    break;
                default:
                    return PROTO_ERR_UNKNOWN_MSG;
            }
            break;

        case PROTO_TYPE_CONTROL:
            switch (t.msg_num) {
                case PROTO_CONTROL_SCAN:
                    len = PROTO_CONTROL_SCAN_PAYLOAD_SIZE;
                    break;
                default:
                    return PROTO_ERR_UNKNOWN_MSG;
            }
            break;

        case PROTO_TYPE_ASK:
            switch (t.msg_num) {
                case PROTO_ASK_FREQ_PAIR:
                    len = PROTO_ASK_FREQ_PAIR_PAYLOAD_SIZE;
                    break;
                default:
                    return PROTO_ERR_UNKNOWN_MSG;
            }
            break;

        case PROTO_TYPE_RESPOND:
            switch (t.msg_num) {
                case PROTO_RESPOND_TEMP_PRESS:
                    len = PROTO_RESPOND_TEMP_PRESS_PAYLOAD_SIZE;
                    break;
                case PROTO_RESPOND_BATTERY:
                    len = PROTO_RESPOND_BATTERY_PAYLOAD_SIZE;
                    break;
                case PROTO_RESPOND_FREQ:
                    len = PROTO_RESPOND_FREQ_PAYLOAD_SIZE;
                    break;
                case PROTO_RESPOND_HEARTBEAT:
                    len = PROTO_RESPOND_HEARTBEAT_PAYLOAD_SIZE;
                    break;
                case PROTO_RESPOND_HEARTBEAT_ALIVE:
                    len = PROTO_RESPOND_HEARTBEAT_ALIVE_PAYLOAD_SIZE;
                    break;
                default:
                    return PROTO_ERR_UNKNOWN_MSG;
            }
            break;

        case PROTO_TYPE_ALARM:
            switch (t.msg_num) {
                case PROTO_ALARM_LINK_FAIL:
                    len = PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE;
                    break;
                case PROTO_ALARM_LINK_RESTORE:
                    len = PROTO_ALARM_LINK_RESTORE_PAYLOAD_SIZE;
                    break;
                default:
                    return PROTO_ERR_UNKNOWN_MSG;
            }
            break;

        default:
            return PROTO_ERR_UNKNOWN_TYPE;
    }

    *p_len = len;
    return PROTO_ERR_OK;
}

/* ========== 转义（内部）========== */

/**
 * @brief   单字节转义
 * @param[in]  in    原始字节
 * @param[out] out   输出（最多 2 字节）
 * @return 写入字节数（1 或 2）
 */
static uint32_t proto_escape_byte(uint8_t in, uint8_t *out)
{
    switch (in) {
        case PROTO_HEAD:                                    /* 0xFF */
            out[0] = PROTO_ESC;
            out[1] = PROTO_ESC_MARK_HEAD;
            return 2u;
        case 0x00u:                                         /* 0x00（数据字节，仍转义）*/
            out[0] = PROTO_ESC;
            out[1] = PROTO_ESC_MARK_ZERO;
            return 2u;
        case PROTO_ESC:                                     /* 0xFE */
            out[0] = PROTO_ESC;
            out[1] = PROTO_ESC_MARK_ESC;
            return 2u;
        default:
            out[0] = in;
            return 1u;
    }
}

/**
 * @brief   单字节去转义（需已知当前字节是 ESC 之后的引导字节）
 * @retval PROTO_ERR_OK / PROTO_ERR_BAD_ESCAPE
 */
static proto_err_t proto_unescape_byte(uint8_t marker, uint8_t *out)
{
    switch (marker) {
        case PROTO_ESC_MARK_HEAD: *out = PROTO_HEAD; return PROTO_ERR_OK;
        case PROTO_ESC_MARK_ZERO: *out = 0x00u;      return PROTO_ERR_OK;
        case PROTO_ESC_MARK_ESC:  *out = PROTO_ESC;  return PROTO_ERR_OK;
        default:                        return PROTO_ERR_BAD_ESCAPE;
    }
}

/* ========== 帧 pack ========== */

proto_err_t proto_frame_pack(uint8_t *buf, uint32_t buf_size,
                             const proto_frame_t *frame,
                             uint32_t *out_len)
{
    if (buf == NULL || frame == NULL || out_len == NULL) {
        return PROTO_ERR_BUF_TOO_SMALL;
    }
    if (!PROTO_ADDR_IS_VALID(frame->addr.dst) ||
        !PROTO_ADDR_IS_VALID(frame->addr.src)) {
        return PROTO_ERR_ADDR_OUT_OF_RANGE;
    }
    if (frame->payload_len > PROTO_PAYLOAD_MAX) {
        return PROTO_ERR_PAYLOAD_TOO_LONG;
    }

    /* TYPE_INFO 定长查表：payload_len 必须与查表一致（无 LEN 字段，接收端靠此定长）*/
    uint8_t type_info_b = proto_type_info_pack(&frame->type_info);
    uint8_t need_len    = 0u;
    proto_err_t le = proto_payload_len_lookup(type_info_b, &need_len);
    if (le != PROTO_ERR_OK) {
        return le;
    }
    if (frame->payload_len != need_len) {
        return PROTO_ERR_LEN_MISMATCH;
    }

    /* 计算 CRC16（基于"原始未转义"字节：DST + SRC + TYPE_INFO + PAYLOAD）*/
    uint8_t crc_buf[PROTO_FRAME_MAX];
    uint32_t crc_len = 0u;
    crc_buf[crc_len++] = frame->addr.dst;
    crc_buf[crc_len++] = frame->addr.src;
    crc_buf[crc_len++] = type_info_b;
    for (uint8_t i = 0; i < frame->payload_len; ++i) {
        crc_buf[crc_len++] = frame->payload[i];
    }
    uint16_t crc = proto_crc_calc(crc_buf, crc_len);

    /* 写入线缆字节流 */
    uint32_t idx = 0u;

    /* HEAD */
    if (idx >= buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    buf[idx++] = PROTO_HEAD;

    /* DST / SRC（各 1 字节，8 bit 字段，不转义）*/
    if (idx + 2u > buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    buf[idx++] = frame->addr.dst;
    buf[idx++] = frame->addr.src;

    /* TYPE_INFO（不转义）*/
    if (idx >= buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    buf[idx++] = type_info_b;

    /* PAYLOAD（转义后）*/
    for (uint8_t i = 0; i < frame->payload_len; ++i) {
        if (idx + PROTO_CRC16_SIZE > buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
        idx += proto_escape_byte(frame->payload[i], &buf[idx]);
    }

    /* CRC16（低字节先，转义后）*/
    uint8_t crc_l = (uint8_t)(crc & 0xFFu);
    uint8_t crc_h = (uint8_t)((crc >> 8) & 0xFFu);
    if (idx + PROTO_CRC16_SIZE > buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    idx += proto_escape_byte(crc_l, &buf[idx]);
    if (idx + PROTO_CRC16_SIZE > buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    idx += proto_escape_byte(crc_h, &buf[idx]);

    *out_len = idx;
    return PROTO_ERR_OK;
}

/* ========== 帧 unpack ========== */

proto_err_t proto_frame_unpack(const uint8_t *buf, uint32_t buf_len,
                               proto_frame_t *frame)
{
    if (buf == NULL || frame == NULL) {
        return PROTO_ERR_BUF_TOO_SMALL;
    }
    if (buf_len < PROTO_FRAME_MIN) {
        return PROTO_ERR_TOO_SHORT;
    }

    /* 清零 frame，避免残留数据 */
    frame->payload_len = 0u;
    frame->payload[0]  = 0u;   /* 满足静态分析器 */

    uint32_t idx = 0u;

    /* HEAD */
    if (buf[idx] != PROTO_HEAD) {
        return PROTO_ERR_BAD_HEAD;
    }
    idx++;

    /* DST / SRC / TYPE_INFO（这 3 字节不转义，连续读 3 字节）*/
    if (idx + 3u > buf_len) {
        return PROTO_ERR_LEN_MISMATCH;
    }
    uint8_t dst_b       = buf[idx++];
    uint8_t src_b       = buf[idx++];
    uint8_t type_info_b = buf[idx++];

    frame->addr.dst = dst_b;
    frame->addr.src = src_b;
    proto_type_info_unpack(type_info_b, &frame->type_info);

    /* 地址合法性校验 */
    if (!PROTO_ADDR_IS_VALID(dst_b) || !PROTO_ADDR_IS_VALID(src_b)) {
        return PROTO_ERR_ADDR_OUT_OF_RANGE;
    }

    /* TYPE_INFO 定长查表（替代 LEN）：同时校验 TYPE/MSG_NUM 合法性 */
    uint8_t need_len = 0u;
    proto_err_t le = proto_payload_len_lookup(type_info_b, &need_len);
    if (le != PROTO_ERR_OK) {
        return le;
    }

    /* 按计数解转义：先填 need_len 个 PAYLOAD，再填 2 字节 CRC16（无 TAIL 定界）*/
    uint32_t payload_filled = 0u;
    uint8_t  crc_decoded[2]  = { 0u, 0u };
    uint32_t crc_filled      = 0u;
    uint32_t s               = idx;

    while (payload_filled < need_len || crc_filled < PROTO_CRC16_SIZE) {
        uint8_t decoded;
        if (s >= buf_len) {
            return PROTO_ERR_LEN_MISMATCH;   /* 字节不足，凑不齐定长 PAYLOAD+CRC */
        }
        if (buf[s] == PROTO_ESC) {
            if (s + 1u >= buf_len) {
                return PROTO_ERR_BAD_ESCAPE;
            }
            proto_err_t e = proto_unescape_byte(buf[s + 1u], &decoded);
            if (e != PROTO_ERR_OK) {
                return e;
            }
            s += 2u;
        } else {
            decoded = buf[s++];
        }

        if (payload_filled < need_len) {
            frame->payload[payload_filled++] = decoded;
        } else {
            crc_decoded[crc_filled++] = decoded;
        }
    }
    frame->payload_len = (uint8_t)payload_filled;

    /* 校验 CRC16（小端：低字节先）*/
    uint16_t received_crc = (uint16_t)((uint16_t)crc_decoded[0]
                                      | ((uint16_t)crc_decoded[1] << 8));

    /* 重新构造 CRC 覆盖的"原始字节"序列：DST + SRC + TYPE_INFO + PAYLOAD */
    uint8_t crc_buf[PROTO_FRAME_MAX];
    uint32_t crc_len = 0u;
    crc_buf[crc_len++] = dst_b;
    crc_buf[crc_len++] = src_b;
    crc_buf[crc_len++] = type_info_b;
    for (uint32_t i = 0; i < payload_filled; ++i) {
        crc_buf[crc_len++] = frame->payload[i];
    }
    uint16_t computed_crc = proto_crc_calc(crc_buf, crc_len);

    if (computed_crc != received_crc) {
        return PROTO_ERR_BAD_CRC;
    }

    return PROTO_ERR_OK;
}

/* ========== 帧 validate（轻量）========== */

proto_err_t proto_frame_validate(const uint8_t *buf, uint32_t buf_len)
{
    if (buf == NULL) {
        return PROTO_ERR_BUF_TOO_SMALL;
    }
    if (buf_len < PROTO_FRAME_MIN) {
        return PROTO_ERR_TOO_SHORT;
    }
    if (buf[0] != PROTO_HEAD) {
        return PROTO_ERR_BAD_HEAD;
    }

    /* DST=buf[1], SRC=buf[2], TYPE_INFO=buf[3]（均不转义）*/
    if (!PROTO_ADDR_IS_VALID(buf[1]) || !PROTO_ADDR_IS_VALID(buf[2])) {
        return PROTO_ERR_ADDR_OUT_OF_RANGE;
    }

    /* TYPE_INFO 定长查表：校验 TYPE/MSG_NUM 合法性（替代旧 TYPE/LEN 检查）*/
    uint8_t need_len = 0u;
    proto_err_t e = proto_payload_len_lookup(buf[3], &need_len);
    if (e != PROTO_ERR_OK) {
        return e;
    }

    /* 注意：完整 CRC 校验交给 proto_frame_unpack */
    return PROTO_ERR_OK;
}

/* ========== 接收侧状态机（Bit 流 → 帧对象）========== */

/**
 * @brief   位级帧同步子阶段（内部用，不对外暴露）
 *
 * @details
 *   异步 BFSK 没有字节对齐信号，demod 从任意 bit 开始输出，因此不能先把 bit 硬
 *   凑成字节再搜 0xFF（错位时永远搜不到）。必须逐 bit 搜索帧头 0xFF：在"≥8 个
 *   连续 1 之后的首个 0"处锁定字节边界（DST 值域 0..0x7F，MSB 恒 0，该 0 即 DST
 *   第 1 位），帧头前噪声 1 不影响对齐；此后每个字段按 MSB first 逐 bit 累积。
 */
typedef enum {
    RX_PHASE_SEEK_HEAD = 0,   /* 逐 bit 搜 0xFF：≥8 连 1 后的首个 0 处锁定 */
    RX_PHASE_DST,             /* 1 字节 DST：早期过滤（本机/广播）*/
    RX_PHASE_SRC,             /* 1 字节 SRC：地址合法性过滤 */
    RX_PHASE_TYPE_INFO,       /* 1 字节 TYPE_INFO：查表定长 + TYPE/MSG_NUM 过滤 */
    RX_PHASE_PAYLOAD,         /* need_len 字节 PAYLOAD（转义展开）*/
    RX_PHASE_CRC,             /* 2 字节 CRC16（转义展开，低字节先）；收满即整帧结束 */
} rx_phase_t;

/**
 * @brief   接收上下文（内部静态）
 */
typedef struct {
    proto_rx_state_t state;       /* 对外状态 */
    rx_phase_t       phase;       /* 位级子阶段 */

    /* 位/字节累积器（MSB first：先收到的 bit 是高位）*/
    uint8_t  bit_accum;           /* 当前字段的移位累积器 */
    uint8_t  bit_cnt;             /* 已累积 bit 数（0~7）*/
    uint8_t  head_ones;           /* SEEK_HEAD 阶段连续 1 的计数 */

    /* 字段处理状态 */
    uint8_t  need_len;            /* TYPE_INFO 查表得到的原始 PAYLOAD 字节数 */
    uint8_t  payload_filled;      /* 已解出的 PAYLOAD 字节数 */
    uint8_t  crc_filled;          /* 已解出的 CRC 字节数 */
    uint8_t  crc_decoded[2];      /* 收到的 CRC16（低字节先）*/
    uint8_t  esc_pending;         /* 转义：上一字节是 ESC，等待 marker */

    /* 原始头部字节（CRC 覆盖 DST + SRC + TYPE_INFO + PAYLOAD）*/
    uint8_t  dst_byte;
    uint8_t  src_byte;
    uint8_t  type_byte;

    proto_frame_t frame;          /* 解析结果 */
    proto_err_t last_error;       /* 最后一次错误码 */
    uint8_t local_addr;           /* 本机地址（用于早期过滤）*/
} proto_rx_ctx_t;

static proto_rx_ctx_t s_rx_ctx[PROTO_RX_CHANNEL_COUNT];

/**
 * @brief   复位"当前字段"的 bit 累积器（跨字段/跨字节共用，不动帧级进度）
 */
static void _rx_clear_accum(proto_rx_ctx_t *p)
{
    p->bit_accum = 0u;
    p->bit_cnt   = 0u;
    p->head_ones = 0u;
}

/**
 * @brief   复位"帧体"级进度（弃帧/新帧共用，不动 local_addr/last_error）
 * @note    转义缓冲、载荷/CRC 计数、解码字节全部清零，回到帧头后的干净起始状态。
 */
static void _rx_clear_frame(proto_rx_ctx_t *p)
{
    p->esc_pending    = 0u;
    p->need_len       = 0u;
    p->payload_filled = 0u;
    p->crc_filled     = 0u;
    p->crc_decoded[0] = 0u;
    p->crc_decoded[1] = 0u;
}

/**
 * @brief   静默弃当前正在接收的帧，回到 SEEK_HEAD 重新搜头（状态保持 SYNCING）
 * @param   p   接收上下文
 * @param   err 记录原因到 last_error（PROTO_ERR_OK 表示无错弃帧，如非本机地址）
 * @note    用于帧头搜索中的噪声打断，以及头部字段早期过滤 / 转义异常 / 载荷超长：
 *          这些都是总线噪声或他人帧，属正常事件，不应置 PROTO_RX_ERROR
 *          （fire-and-forget 链路层无重传/NACK，ERROR 仅供上层统计感知）。
 */
static void _rx_seek_head(proto_rx_ctx_t *p, proto_err_t err)
{
    _rx_clear_accum(p);
    _rx_clear_frame(p);
    p->phase      = RX_PHASE_SEEK_HEAD;
    p->last_error = err;
    p->state      = PROTO_RX_SYNCING;
}

/**
 * @brief   整帧已收齐但校验失败（CRC）→ 置 PROTO_RX_ERROR 结束本次接收
 * @param   p   接收上下文
 * @param   err 错误码（应为 PROTO_ERR_BAD_CRC）
 * @note    这是真正的"帧级失败"，需上层感知（统计/日志），故进入 ERROR 终态。
 */
static void _rx_fail_frame(proto_rx_ctx_t *p, proto_err_t err)
{
    _rx_clear_accum(p);
    _rx_clear_frame(p);
    p->phase      = RX_PHASE_SEEK_HEAD;
    p->last_error = err;
    p->state      = PROTO_RX_ERROR;
}

/**
 * @brief   MSB first 移位累积 1 个 bit 到当前字段累积器
 * @note    调制器按 MSB first 发送（先收高位），bit_accum 左移后或入新 bit；
 *          满 8 bit（bit_cnt == 8）由调用方读取 bit_accum 后复位累积器。
 */
static void _rx_accum_bit(proto_rx_ctx_t *p, uint8_t bit)
{
    p->bit_accum = (uint8_t)((p->bit_accum << 1) | (bit & 1u));
    p->bit_cnt++;
}

/* 前向声明：_rx_feed_escaped_byte 在 CRC 收满时直接调用整帧收尾（无 TAIL 阶段）*/
static void _rx_finish_and_check_crc(proto_rx_ctx_t *p);

/**
 * @brief   把去转义后的原始字节归入 PAYLOAD 或 CRC（按 TYPE_INFO 定长精确推进）
 * @param   decoded  原始未转义字节
 */
static void _rx_put_decoded_byte(proto_rx_ctx_t *p, uint8_t decoded)
{
    if (p->payload_filled < p->need_len) {
        p->frame.payload[p->payload_filled++] = decoded;
        return;
    }
    if (p->crc_filled < PROTO_CRC16_SIZE) {
        p->crc_decoded[p->crc_filled++] = decoded;
        return;
    }
    /* 超出定长 PAYLOAD + CRC16 预期长度：噪声/位错导致 → 弃帧 */
    _rx_seek_head(p, PROTO_ERR_PAYLOAD_TOO_LONG);
}

/**
 * @brief   对 PAYLOAD/CRC 字段中的"线缆字节"做去转义并推进字段阶段
 * @param   byte  刚凑齐的线缆字节（可能为 ESC 或 ESC 后的 marker）
 * @note    只有 PAYLOAD/CRC16 转义；HEAD/DST/SRC/TYPE_INFO 原样，不经本函数。
 */
static void _rx_feed_escaped_byte(proto_rx_ctx_t *p, uint8_t byte)
{
    if (p->esc_pending != 0u) {
        /* 上一字节是 ESC，本字节是 marker → 去转义 */
        uint8_t decoded = 0u;
        proto_err_t e   = proto_unescape_byte(byte, &decoded);
        p->esc_pending = 0u;
        if (e != PROTO_ERR_OK) {
            _rx_seek_head(p, e);
            return;
        }
        _rx_put_decoded_byte(p, decoded);
    } else if (byte == PROTO_ESC) {
        p->esc_pending = 1u;
        return;  /* 等待 marker，本字节不产出、不推进阶段 */
    } else {
        _rx_put_decoded_byte(p, byte);
    }

    /* 推进字段阶段：PAYLOAD 填满 need_len → CRC；CRC 2 字节填满 → 整帧结束校验 CRC */
    if ((p->phase == RX_PHASE_PAYLOAD)
        && (p->payload_filled >= p->need_len)) {
        p->phase = RX_PHASE_CRC;
    }
    if ((p->phase == RX_PHASE_CRC)
        && (p->crc_filled >= PROTO_CRC16_SIZE)) {
        _rx_finish_and_check_crc(p);   /* 无 TAIL：CRC 收满即整帧结束 */
    }
}

/**
 * @brief   PAYLOAD/CRC 字段：MSB first 累积 bit，凑满字节后去转义
 */
static void _rx_feed_escaped_bit(proto_rx_ctx_t *p, uint8_t bit)
{
    _rx_accum_bit(p, bit);
    if (p->bit_cnt == 8u) {
        uint8_t byte = p->bit_accum;
        _rx_clear_accum(p);
        _rx_feed_escaped_byte(p, byte);
    }
}

/**
 * @brief   收齐整帧后校验 CRC16：通过转 DONE，失败转 ERROR
 */
static void _rx_finish_and_check_crc(proto_rx_ctx_t *p)
{
    /* CRC 覆盖 DST + SRC + TYPE_INFO + PAYLOAD（原始未转义字节）*/
    uint8_t crc_buf[PROTO_FRAME_MAX];
    uint32_t crc_len = 0u;
    crc_buf[crc_len++] = p->dst_byte;
    crc_buf[crc_len++] = p->src_byte;
    crc_buf[crc_len++] = p->type_byte;
    for (uint8_t i = 0; i < p->payload_filled; ++i) {
        crc_buf[crc_len++] = p->frame.payload[i];
    }

    uint16_t computed = proto_crc_calc(crc_buf, crc_len);
    uint16_t received = (uint16_t)((uint16_t)p->crc_decoded[0]
                                  | ((uint16_t)p->crc_decoded[1] << 8));

    if (computed == received) {
        /* 回填头部字段到帧对象（DST/SRC/TYPE_INFO 此前仅存于 ctx 供 CRC 计算）*/
        p->frame.addr.dst = p->dst_byte;
        p->frame.addr.src = p->src_byte;
        proto_type_info_unpack(p->type_byte, &p->frame.type_info);
        p->frame.payload_len = p->payload_filled;
        _rx_clear_accum(p);
        _rx_clear_frame(p);
        p->phase      = RX_PHASE_SEEK_HEAD;
        p->last_error = PROTO_ERR_OK;
        p->state      = PROTO_RX_DONE;
    } else {
        bsw_log("[PROTO] CRC fail: src=%u calc=%04X recv=%04X\r\n",
                (unsigned)p->src_byte, (unsigned)computed, (unsigned)received);
        _rx_fail_frame(p, PROTO_ERR_BAD_CRC);
    }
}

proto_err_t proto_rx_init(uint8_t channel, uint8_t local_addr)
{
    proto_rx_ctx_t *p = &s_rx_ctx[channel];

    /* 为什么不对 local_addr 做掩码/截断：
     * 地址未烧写时 bsw_node_id_get() 返回 BSW_NODE_ADDR_UNKNOWN(0xFF)。
     * 0xFF 与任何合法地址（单播 0..49 / 广播 0x7F）都不相等，等价于
     * “一帧都不收”，故障可见。若截断到更窄位宽可能撞上合法地址
     * （旧 4 位方案下 0xFF 截断成 0xF 恰等于广播），会让本机把广播帧
     * 误当成“发给我的单播”收下。保留原值。*/
    memset(p, 0, sizeof(*p));
    p->state      = PROTO_RX_IDLE;
    p->phase      = RX_PHASE_SEEK_HEAD;
    p->local_addr = local_addr;
    p->last_error = PROTO_ERR_OK;
    return PROTO_ERR_OK;
}

proto_err_t proto_rx_take_failed_src(uint8_t channel, uint8_t *p_src)
{
    proto_rx_ctx_t *p = &s_rx_ctx[channel];

    if (p_src == NULL) {
        return PROTO_ERR_BUF_TOO_SMALL;
    }

    if (p->state != PROTO_RX_ERROR) {
        return PROTO_ERR_LEN_MISMATCH;  /* 状态不对 */
    }

    /* src_byte 在 CRC 失败后未被清除（尽力而为：
     * 帧本身 CRC 失败，SRC 字段也可能被噪声打坏） */
    *p_src = p->src_byte;

    /* 复位状态，准备接收下一帧 */
    p->state = PROTO_RX_IDLE;
    p->phase = RX_PHASE_SEEK_HEAD;
    _rx_clear_accum(p);
    _rx_clear_frame(p);

    return PROTO_ERR_OK;
}

proto_rx_state_t proto_rx_get_state(uint8_t channel)
{
    return s_rx_ctx[channel].state;
}

proto_err_t proto_rx_get_last_error(uint8_t channel)
{
    return s_rx_ctx[channel].last_error;
}

void proto_rx_feed_bit(uint8_t channel, uint8_t bit)
{
    proto_rx_ctx_t *p = &s_rx_ctx[channel];

    bit &= 1u;  /* 归一化：只取最低位 */

    /* DONE：帧已收齐待取；ERROR：上一帧校验失败。二者都需上层处理后重新 init。 */
    if ((p->state == PROTO_RX_DONE) || (p->state == PROTO_RX_ERROR)) {
        return;
    }
    if (p->state == PROTO_RX_IDLE) {
        p->state = PROTO_RX_SYNCING;
    }

    switch (p->phase) {
    case RX_PHASE_SEEK_HEAD:
        /* 搜帧头 0xFF（8 个连续 1），在"1-run 结束的 0"处锁定字节边界。
         * 同步边界不变量：DST 值域 0..0x7F（单播 0..49 / 广播 0x7F，均 < 0x80），
         * MSB-first 首位恒为 0，故帧头 1-run 必在 DST 第 1 位（0）处终止。
         * 取 run 的最后 8 个 1 为 HEAD，并把该终止 0 作为 DST 第 1 位喂入累加器。
         * 这样帧头前任意噪声 1 只会
         * 延长 run，不会造成字节错位（修复"数到 8 连 1 即提前锁定"在帧头含
         * 前导噪声 1 时错位 1 bit、整帧静默丢弃的同步边界缺陷）。*/
        if (bit != 0u) {
            if (p->head_ones < 8u) {
                p->head_ones++;
            }
        } else {
            if (p->head_ones >= 8u) {
                /* 帧头锁定，字节边界确定；起始新帧，进入 DST 字段 */
                _rx_clear_accum(p);
                _rx_clear_frame(p);
                p->phase = RX_PHASE_DST;
                _rx_accum_bit(p, 0u);   /* 终止 0 = DST MSB（恒 0），作为第 1 位 */
            }
            p->head_ones = 0u;
        }
        break;

    case RX_PHASE_DST:
        _rx_accum_bit(p, bit);
        if (p->bit_cnt == 8u) {
            uint8_t byte = p->bit_accum;
            bool accept = (byte == p->local_addr)
                       || (byte == BSW_NODE_ADDR_BROADCAST);
            if (!accept) {
                _rx_seek_head(p, PROTO_ERR_OK);  /* 他人帧，静默弃帧继续搜头 */
                break;
            }
            p->dst_byte = byte;
            _rx_clear_accum(p);
            p->phase = RX_PHASE_SRC;
        }
        break;

    case RX_PHASE_SRC:
        _rx_accum_bit(p, bit);
        if (p->bit_cnt == 8u) {
            uint8_t byte = p->bit_accum;
            if (!PROTO_ADDR_IS_VALID(byte)) {
                _rx_seek_head(p, PROTO_ERR_ADDR_OUT_OF_RANGE);
                break;
            }
            p->src_byte = byte;
            _rx_clear_accum(p);
            p->phase = RX_PHASE_TYPE_INFO;
        }
        break;

    case RX_PHASE_TYPE_INFO:
        _rx_accum_bit(p, bit);
        if (p->bit_cnt == 8u) {
            uint8_t byte = p->bit_accum;
            uint8_t need = 0u;
            proto_err_t e = proto_payload_len_lookup(byte, &need);
            if (e != PROTO_ERR_OK) {
                _rx_seek_head(p, e);   /* 未知 TYPE/MSG_NUM 或废弃 ID，弃帧 */
                break;
            }
            p->type_byte      = byte;
            p->need_len       = need;
            p->payload_filled = 0u;
            p->crc_filled     = 0u;
            _rx_clear_accum(p);
            /* 定长查表保证 need>=1；need==0 时直接进 CRC（防御） */
            p->phase = (need == 0u) ? RX_PHASE_CRC : RX_PHASE_PAYLOAD;
        }
        break;

    case RX_PHASE_PAYLOAD:
    case RX_PHASE_CRC:
        _rx_feed_escaped_bit(p, bit);
        break;

    default:
        /* 防御：phase 由本状态机独占管理，不应走到；兜底重新搜头 */
        _rx_seek_head(p, PROTO_ERR_OK);
        break;
    }
}

proto_err_t proto_rx_feed_bits(uint8_t channel, const uint8_t *bit_buf, uint16_t bit_count)
{
    if (bit_buf == NULL) {
        return PROTO_ERR_BUF_TOO_SMALL;
    }
    for (uint16_t i = 0; i < bit_count; ++i) {
        proto_rx_feed_bit(channel, bit_buf[i]);
    }
    return PROTO_ERR_OK;
}

proto_err_t proto_rx_take_frame(uint8_t channel, proto_frame_t *out)
{
    proto_rx_ctx_t *p = &s_rx_ctx[channel];

    if (out == NULL) {
        return PROTO_ERR_BUF_TOO_SMALL;
    }
    
    if (p->state != PROTO_RX_DONE) {
        return PROTO_ERR_LEN_MISMATCH;  /* 状态不对 */
    }

    /* 拷贝帧 */
    *out = p->frame;

    /* 复位状态机，准备接收下一帧 */
    p->state = PROTO_RX_IDLE;
    p->phase = RX_PHASE_SEEK_HEAD;
    _rx_clear_accum(p);
    _rx_clear_frame(p);

    return PROTO_ERR_OK;
}
