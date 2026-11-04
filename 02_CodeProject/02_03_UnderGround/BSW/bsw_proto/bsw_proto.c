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
 *     HEAD/ADDR/TYPE_INFO/SEQ/LEN/TAIL 直接原样写入。
 *   - pack 顺序：HEAD → ADDR → TYPE_INFO → LEN → 转义 PAYLOAD
 *                → 转义 CRC16(低字节先) → TAIL
 *   - unpack：校验 HEAD → 读固定 3 字节 → 解转义 PAYLOAD+CRC16（按 LEN 切分）
 *             → 计算 CRC16 校验 → 校验 TAIL
 *
 * @dependency  bsw_proto.h, bsw_node_id.h
 */

#include "bsw_proto.h"
#include "bsw_node_id.h"

#include <string.h>     /* 当前未使用，预留 */

/* ========== ESC 转义标记字节（仅 pack/unpack 内部用）========== */
/*
 *  0x01 → 0xFF
 *  0x02 → 0x00
 *  0x03 → 0xFE
 */
#define PROTO_ESC_MARK_HEAD  0x01u
#define PROTO_ESC_MARK_TAIL  0x02u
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

/* ========== 地址 / TYPE_INFO 编码 ========== */

uint8_t proto_addr_pack(const proto_addr_t *a)
{
    if (a == NULL) {
        return 0;
    }
    return (uint8_t)(((a->dst & PROTO_ADDR_NIBBLE_MASK) << 4)
                    | (a->src & PROTO_ADDR_NIBBLE_MASK));
}

void proto_addr_unpack(uint8_t packed, proto_addr_t *a)
{
    if (a == NULL) {
        return;
    }
    a->dst = (uint8_t)((packed >> 4) & PROTO_ADDR_NIBBLE_MASK);
    a->src = (uint8_t)(packed & PROTO_ADDR_NIBBLE_MASK);
}

uint8_t proto_type_info_pack(const proto_type_info_t *t)
{
    if (t == NULL) {
        return 0;
    }
    return (uint8_t)(((uint8_t)t->type << 4)
                    | (t->msg_num & PROTO_ADDR_NIBBLE_MASK));
}

void proto_type_info_unpack(uint8_t packed, proto_type_info_t *t)
{
    if (t == NULL) {
        return;
    }
    t->type    = (proto_type_t)((packed >> 4) & PROTO_ADDR_NIBBLE_MASK);
    t->msg_num = (uint8_t)(packed & PROTO_ADDR_NIBBLE_MASK);
}

bool proto_route_get(const proto_frame_t *p_frame,
                     proto_route_kind_t *p_kind,
                     uint8_t *p_node)
{
    if (p_frame == NULL) {
        return false;
    }
    if (p_frame->payload_len < PROTO_ROUTE_HDR_SIZE) {
        return false;
    }

    const uint8_t kind = p_frame->payload[p_frame->payload_len - 2u];
    if ((kind != (uint8_t)PROTO_ROUTE_KIND_CMD)
        && (kind != (uint8_t)PROTO_ROUTE_KIND_DATA)) {
        return false;
    }

    if (p_kind != NULL) {
        *p_kind = (proto_route_kind_t)kind;
    }
    if (p_node != NULL) {
        *p_node = p_frame->payload[p_frame->payload_len - 1u];
    }
    return true;
}

bool proto_route_append(proto_frame_t *p_frame,
                        proto_route_kind_t kind,
                        uint8_t node)
{
    if (p_frame == NULL) {
        return false;
    }
    if ((p_frame->payload_len + PROTO_ROUTE_HDR_SIZE) > PROTO_PAYLOAD_MAX) {
        return false;
    }

    p_frame->payload[p_frame->payload_len]     = (uint8_t)kind;
    p_frame->payload[p_frame->payload_len + 1u] = node;
    p_frame->payload_len = (uint8_t)(p_frame->payload_len + PROTO_ROUTE_HDR_SIZE);
    return true;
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
        case PROTO_TAIL:                                    /* 0x00 */
            out[0] = PROTO_ESC;
            out[1] = PROTO_ESC_MARK_TAIL;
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
        case PROTO_ESC_MARK_TAIL: *out = PROTO_TAIL; return PROTO_ERR_OK;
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

    /* 计算 CRC16（基于"原始未转义"字节，ADDR 起算，含 SEQ/LEN/PAYLOAD）*/
    uint8_t crc_buf[PROTO_FRAME_MAX];
    uint32_t crc_len = 0u;
    crc_buf[crc_len++] = proto_addr_pack(&frame->addr);
    crc_buf[crc_len++] = proto_type_info_pack(&frame->type_info);
    crc_buf[crc_len++] = frame->payload_len;
    for (uint8_t i = 0; i < frame->payload_len; ++i) {
        crc_buf[crc_len++] = frame->payload[i];
    }
    uint16_t crc = proto_crc_calc(crc_buf, crc_len);

    /* 写入线缆字节流 */
    uint32_t idx = 0u;

    /* HEAD */
    if (idx >= buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    buf[idx++] = PROTO_HEAD;

    /* ADDR */
    if (idx >= buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    buf[idx++] = proto_addr_pack(&frame->addr);

    /* TYPE_INFO */
    if (idx >= buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    buf[idx++] = proto_type_info_pack(&frame->type_info);

    /* LEN（原始 PAYLOAD 字节数，不含转义）*/
    if (idx >= buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    buf[idx++] = frame->payload_len;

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

    /* TAIL */
    if (idx >= buf_size) { return PROTO_ERR_BUF_TOO_SMALL; }
    buf[idx++] = PROTO_TAIL;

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

    /* ADDR / TYPE_INFO / LEN（这 3 字节不转义，连续读 3 字节）*/
    if (idx + 3u > buf_len) {
        return PROTO_ERR_LEN_MISMATCH;
    }
    uint8_t addr_b       = buf[idx++];
    uint8_t type_info_b  = buf[idx++];
    uint8_t len_b        = buf[idx++];

    proto_addr_unpack(addr_b, &frame->addr);
    proto_type_info_unpack(type_info_b, &frame->type_info);
    uint8_t need_len   = len_b;

    /* TYPE 合法性校验 */
    if (!PROTO_TYPE_IS_VALID(frame->type_info.type)) {
        return PROTO_ERR_UNKNOWN_TYPE;
    }
    if (!PROTO_MSG_NUM_IN_RANGE(frame->type_info.msg_num)) {
        return PROTO_ERR_UNKNOWN_MSG;
    }

    /* 扫描到 TAIL，确定 PAYLOAD+CRC16 字段范围 */
    uint32_t scan = idx;
    while (scan < buf_len && buf[scan] != PROTO_TAIL) {
        scan++;
    }
    if (scan >= buf_len) {
        return PROTO_ERR_BAD_TAIL;   /* 找不到 TAIL */
    }
    uint32_t esc_field_end = scan;   /* [idx, esc_field_end) = PAYLOAD+CRC16 转义后区间 */

    /* 解转义 PAYLOAD（先填 need_len 字节）和 CRC16（再读 2 字节）*/
    uint32_t payload_filled = 0u;
    uint8_t  crc_decoded[2]  = { 0u, 0u };
    uint32_t crc_filled      = 0u;
    uint32_t s               = idx;

    while (s < esc_field_end) {
        uint8_t decoded;
        if (buf[s] == PROTO_ESC) {
            if (s + 1u >= esc_field_end) {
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
        } else if (crc_filled < PROTO_CRC16_SIZE) {
            crc_decoded[crc_filled++] = decoded;
        } else {
            return PROTO_ERR_PAYLOAD_TOO_LONG;
        }
    }

    if (payload_filled != need_len) {
        return PROTO_ERR_LEN_MISMATCH;
    }
    if (crc_filled != PROTO_CRC16_SIZE) {
        return PROTO_ERR_LEN_MISMATCH;
    }
    frame->payload_len = (uint8_t)payload_filled;

    /* 校验 CRC16（小端：低字节先）*/
    uint16_t received_crc = (uint16_t)((uint16_t)crc_decoded[0]
                                      | ((uint16_t)crc_decoded[1] << 8));

    /* 重新构造 CRC 覆盖的"原始字节"序列：ADDR + TYPE_INFO + SEQ + LEN + PAYLOAD */
    uint8_t crc_buf[PROTO_FRAME_MAX];
    uint32_t crc_len = 0u;
    crc_buf[crc_len++] = addr_b;
    crc_buf[crc_len++] = type_info_b;
    crc_buf[crc_len++] = len_b;
    for (uint32_t i = 0; i < payload_filled; ++i) {
        crc_buf[crc_len++] = frame->payload[i];
    }
    uint16_t computed_crc = proto_crc_calc(crc_buf, crc_len);

    if (computed_crc != received_crc) {
        return PROTO_ERR_BAD_CRC;
    }

    /* TAIL 校验（scan 已经在前面确认是 TAIL 了，这里再次显式）*/
    if (buf[scan] != PROTO_TAIL) {
        return PROTO_ERR_BAD_TAIL;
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
    if (buf[buf_len - 1u] != PROTO_TAIL) {
        return PROTO_ERR_BAD_TAIL;
    }

    /* TYPE_INFO 大类合法性（buf[2]）*/
    uint8_t type_nibble = (uint8_t)((buf[2] >> 4) & PROTO_ADDR_NIBBLE_MASK);
    if (!PROTO_TYPE_IS_VALID((proto_type_t)type_nibble)) {
        return PROTO_ERR_UNKNOWN_TYPE;
    }

    /* LEN 范围（buf[3]）*/
    uint8_t len = buf[3];
    if (len > PROTO_PAYLOAD_MAX) {
        return PROTO_ERR_PAYLOAD_TOO_LONG;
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
 *   凑成字节再搜 0xFF（错位时永远搜不到）。必须逐 bit 搜索 8 个连续 1，锁定
 *   帧头的那一刻字节边界才确定，此后每个字段按 MSB first 逐 bit 累积。
 */
typedef enum {
    RX_PHASE_SEEK_HEAD = 0,   /* 逐 bit 搜 0xFF（连续 8 个 1）*/
    RX_PHASE_ADDR,            /* 1 字节 ADDR：高 4 位 DST 早期过滤 */
    RX_PHASE_TYPE_INFO,       /* 1 字节 TYPE_INFO：TYPE/MSG_NUM 早期过滤 */
    RX_PHASE_LEN,             /* 1 字节 LEN：载荷长度上限过滤 */
    RX_PHASE_PAYLOAD,         /* need_len 字节 PAYLOAD（转义展开）*/
    RX_PHASE_CRC,             /* 2 字节 CRC16（转义展开，低字节先）*/
    RX_PHASE_TAIL,            /* 1 字节 TAIL（裸 0x00）*/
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
    uint8_t  need_len;            /* LEN 声明的原始 PAYLOAD 字节数 */
    uint8_t  payload_filled;      /* 已解出的 PAYLOAD 字节数 */
    uint8_t  crc_filled;          /* 已解出的 CRC 字节数 */
    uint8_t  crc_decoded[2];      /* 收到的 CRC16（低字节先）*/
    uint8_t  esc_pending;         /* 转义：上一字节是 ESC，等待 marker */

    /* 原始头部字节（CRC 覆盖 ADDR + TYPE_INFO + LEN + PAYLOAD）*/
    uint8_t  addr_byte;
    uint8_t  type_byte;
    uint8_t  len_byte;

    proto_frame_t frame;          /* 解析结果 */
    proto_err_t last_error;       /* 最后一次错误码 */
    uint8_t local_addr;           /* 本机地址（用于早期过滤）*/
} proto_rx_ctx_t;

static proto_rx_ctx_t s_rx_ctx;

/**
 * @brief   复位"当前字段"的 bit 累积器（跨字段/跨字节共用，不动帧级进度）
 */
static void _rx_clear_accum(void)
{
    s_rx_ctx.bit_accum = 0u;
    s_rx_ctx.bit_cnt   = 0u;
    s_rx_ctx.head_ones = 0u;
}

/**
 * @brief   复位"帧体"级进度（弃帧/新帧共用，不动 local_addr/last_error）
 * @note    转义缓冲、载荷/CRC 计数、解码字节全部清零，回到帧头后的干净起始状态。
 */
static void _rx_clear_frame(void)
{
    s_rx_ctx.esc_pending    = 0u;
    s_rx_ctx.need_len       = 0u;
    s_rx_ctx.payload_filled = 0u;
    s_rx_ctx.crc_filled     = 0u;
    s_rx_ctx.crc_decoded[0] = 0u;
    s_rx_ctx.crc_decoded[1] = 0u;
}

/**
 * @brief   静默弃当前正在接收的帧，回到 SEEK_HEAD 重新搜头（状态保持 SYNCING）
 * @param   err  记录原因到 last_error（PROTO_ERR_OK 表示无错弃帧，如非本机地址）
 * @note    用于帧头搜索中的噪声打断，以及头部字段早期过滤 / 转义异常 / 载荷超长：
 *          这些都是总线噪声或他人帧，属正常事件，不应置 PROTO_RX_ERROR 触发上层
 *          重传/NACK。
 */
static void _rx_seek_head(proto_err_t err)
{
    _rx_clear_accum();
    _rx_clear_frame();
    s_rx_ctx.phase      = RX_PHASE_SEEK_HEAD;
    s_rx_ctx.last_error = err;
    s_rx_ctx.state      = PROTO_RX_SYNCING;
}

/**
 * @brief   整帧已收齐但校验失败（CRC）→ 置 PROTO_RX_ERROR 结束本次接收
 * @param   err  错误码（应为 PROTO_ERR_BAD_CRC）
 * @note    这是真正的"帧级失败"，需上层感知（重传/NACK），故进入 ERROR 终态。
 */
static void _rx_fail_frame(proto_err_t err)
{
    _rx_clear_accum();
    _rx_clear_frame();
    s_rx_ctx.phase      = RX_PHASE_SEEK_HEAD;
    s_rx_ctx.last_error = err;
    s_rx_ctx.state      = PROTO_RX_ERROR;
}

/**
 * @brief   MSB first 移位累积 1 个 bit 到当前字段累积器
 * @note    调制器按 MSB first 发送（先收高位），bit_accum 左移后或入新 bit；
 *          满 8 bit（bit_cnt == 8）由调用方读取 bit_accum 后复位累积器。
 */
static void _rx_accum_bit(uint8_t bit)
{
    s_rx_ctx.bit_accum = (uint8_t)((s_rx_ctx.bit_accum << 1) | (bit & 1u));
    s_rx_ctx.bit_cnt++;
}

/**
 * @brief   把去转义后的原始字节归入 PAYLOAD 或 CRC（按 LEN 精确推进）
 * @param   decoded  原始未转义字节
 */
static void _rx_put_decoded_byte(uint8_t decoded)
{
    if (s_rx_ctx.payload_filled < s_rx_ctx.need_len) {
        s_rx_ctx.frame.payload[s_rx_ctx.payload_filled++] = decoded;
        return;
    }
    if (s_rx_ctx.crc_filled < PROTO_CRC16_SIZE) {
        s_rx_ctx.crc_decoded[s_rx_ctx.crc_filled++] = decoded;
        return;
    }
    /* 超出 LEN + CRC16 预期长度：噪声/位错导致 → 弃帧 */
    _rx_seek_head(PROTO_ERR_PAYLOAD_TOO_LONG);
}

/**
 * @brief   对 PAYLOAD/CRC 字段中的"线缆字节"做去转义并推进字段阶段
 * @param   byte  刚凑齐的线缆字节（可能为 ESC 或 ESC 后的 marker）
 * @note    只有 PAYLOAD/CRC16 转义；HEAD/ADDR/TYPE_INFO/LEN/TAIL 原样，不经本函数。
 */
static void _rx_feed_escaped_byte(uint8_t byte)
{
    if (s_rx_ctx.esc_pending != 0u) {
        /* 上一字节是 ESC，本字节是 marker → 去转义 */
        uint8_t decoded = 0u;
        proto_err_t e   = proto_unescape_byte(byte, &decoded);
        s_rx_ctx.esc_pending = 0u;
        if (e != PROTO_ERR_OK) {
            _rx_seek_head(e);
            return;
        }
        _rx_put_decoded_byte(decoded);
    } else if (byte == PROTO_ESC) {
        s_rx_ctx.esc_pending = 1u;
        return;  /* 等待 marker，本字节不产出、不推进阶段 */
    } else {
        _rx_put_decoded_byte(byte);
    }

    /* 推进字段阶段：PAYLOAD 填满 need_len → CRC；CRC 2 字节填满 → TAIL */
    if ((s_rx_ctx.phase == RX_PHASE_PAYLOAD)
        && (s_rx_ctx.payload_filled >= s_rx_ctx.need_len)) {
        s_rx_ctx.phase = RX_PHASE_CRC;
    }
    if ((s_rx_ctx.phase == RX_PHASE_CRC)
        && (s_rx_ctx.crc_filled >= PROTO_CRC16_SIZE)) {
        s_rx_ctx.phase = RX_PHASE_TAIL;
    }
}

/**
 * @brief   PAYLOAD/CRC 字段：MSB first 累积 bit，凑满字节后去转义
 */
static void _rx_feed_escaped_bit(uint8_t bit)
{
    _rx_accum_bit(bit);
    if (s_rx_ctx.bit_cnt == 8u) {
        uint8_t byte = s_rx_ctx.bit_accum;
        _rx_clear_accum();
        _rx_feed_escaped_byte(byte);
    }
}

/**
 * @brief   收齐整帧后校验 CRC16：通过转 DONE，失败转 ERROR
 */
static void _rx_finish_and_check_crc(void)
{
    /* CRC 覆盖 ADDR + TYPE_INFO + LEN + PAYLOAD（原始未转义字节）*/
    uint8_t crc_buf[PROTO_FRAME_MAX];
    uint32_t crc_len = 0u;
    crc_buf[crc_len++] = s_rx_ctx.addr_byte;
    crc_buf[crc_len++] = s_rx_ctx.type_byte;
    crc_buf[crc_len++] = s_rx_ctx.len_byte;
    for (uint8_t i = 0; i < s_rx_ctx.payload_filled; ++i) {
        crc_buf[crc_len++] = s_rx_ctx.frame.payload[i];
    }

    uint16_t computed = proto_crc_calc(crc_buf, crc_len);
    uint16_t received = (uint16_t)((uint16_t)s_rx_ctx.crc_decoded[0]
                                  | ((uint16_t)s_rx_ctx.crc_decoded[1] << 8));

    if (computed == received) {
        s_rx_ctx.frame.payload_len = s_rx_ctx.payload_filled;
        _rx_clear_accum();
        _rx_clear_frame();
        s_rx_ctx.phase      = RX_PHASE_SEEK_HEAD;
        s_rx_ctx.last_error = PROTO_ERR_OK;
        s_rx_ctx.state      = PROTO_RX_DONE;
    } else {
        _rx_fail_frame(PROTO_ERR_BAD_CRC);
    }
}

proto_err_t proto_rx_init(uint8_t local_addr)
{
    /* 为什么不对 local_addr 做 & PROTO_ADDR_NIBBLE_MASK 截断：
     * 地址未烧写时 bsw_node_id_get() 返回 BSW_NODE_ADDR_UNKNOWN(0xFF)，截断后
     * 正好等于广播地址 0xF，会让本机把所有广播帧当成“发给我的单播”收下，同时
     * 收不到任何真正的单播帧。保留原值：0xFF 与任何合法地址都不相等，等价于
     * “一帧都不收”，故障可见。*/
    memset(&s_rx_ctx, 0, sizeof(s_rx_ctx));
    s_rx_ctx.state      = PROTO_RX_IDLE;
    s_rx_ctx.phase      = RX_PHASE_SEEK_HEAD;
    s_rx_ctx.local_addr = local_addr;
    s_rx_ctx.last_error = PROTO_ERR_OK;
    return PROTO_ERR_OK;
}

proto_rx_state_t proto_rx_get_state(void)
{
    return s_rx_ctx.state;
}

proto_err_t proto_rx_get_last_error(void)
{
    return s_rx_ctx.last_error;
}

void proto_rx_feed_bit(uint8_t bit)
{
    bit &= 1u;  /* 归一化：只取最低位 */

    /* DONE：帧已收齐待取；ERROR：上一帧校验失败。二者都需上层处理后重新 init。 */
    if ((s_rx_ctx.state == PROTO_RX_DONE) || (s_rx_ctx.state == PROTO_RX_ERROR)) {
        return;
    }
    if (s_rx_ctx.state == PROTO_RX_IDLE) {
        s_rx_ctx.state = PROTO_RX_SYNCING;
    }

    switch (s_rx_ctx.phase) {
    case RX_PHASE_SEEK_HEAD:
        /* 逐 bit 搜 8 个连续 1（帧头 0xFF），遇到 0 打断连续计数 */
        if (bit != 0u) {
            if (++s_rx_ctx.head_ones >= 8u) {
                /* 帧头锁定，字节边界确定；起始新帧，进入 ADDR 字段 */
                _rx_clear_accum();
                _rx_clear_frame();
                s_rx_ctx.phase = RX_PHASE_ADDR;
            }
        } else {
            s_rx_ctx.head_ones = 0u;
        }
        break;

    case RX_PHASE_ADDR:
        _rx_accum_bit(bit);
        if (s_rx_ctx.bit_cnt == 8u) {
            uint8_t byte = s_rx_ctx.bit_accum;
            uint8_t dst  = (uint8_t)(byte >> 4);
            bool accept = (dst == s_rx_ctx.local_addr)
                       || (dst == BSW_NODE_ADDR_BROADCAST);
            if (!accept) {
                _rx_seek_head(PROTO_ERR_OK);  /* 他人帧，静默弃帧继续搜头 */
                break;
            }
            s_rx_ctx.addr_byte = byte;
            _rx_clear_accum();
            s_rx_ctx.phase = RX_PHASE_TYPE_INFO;
        }
        break;

    case RX_PHASE_TYPE_INFO:
        _rx_accum_bit(bit);
        if (s_rx_ctx.bit_cnt == 8u) {
            uint8_t byte = s_rx_ctx.bit_accum;
            uint8_t type = (uint8_t)(byte >> 4);
            if (!PROTO_TYPE_IS_VALID((proto_type_t)type)) {
                _rx_seek_head(PROTO_ERR_UNKNOWN_TYPE);
                break;
            }
            s_rx_ctx.type_byte = byte;
            _rx_clear_accum();
            s_rx_ctx.phase = RX_PHASE_LEN;
        }
        break;

    case RX_PHASE_LEN:
        _rx_accum_bit(bit);
        if (s_rx_ctx.bit_cnt == 8u) {
            uint8_t byte = s_rx_ctx.bit_accum;
            if (byte > PROTO_PAYLOAD_MAX) {
                _rx_seek_head(PROTO_ERR_PAYLOAD_TOO_LONG);
                break;
            }
            s_rx_ctx.len_byte       = byte;
            s_rx_ctx.need_len       = byte;
            s_rx_ctx.payload_filled = 0u;
            s_rx_ctx.crc_filled     = 0u;
            _rx_clear_accum();
            s_rx_ctx.phase = RX_PHASE_PAYLOAD;
        }
        break;

    case RX_PHASE_PAYLOAD:
    case RX_PHASE_CRC:
        _rx_feed_escaped_bit(bit);
        break;

    case RX_PHASE_TAIL:
        _rx_accum_bit(bit);
        if (s_rx_ctx.bit_cnt == 8u) {
            if (s_rx_ctx.bit_accum != PROTO_TAIL) {
                _rx_seek_head(PROTO_ERR_BAD_TAIL);
                break;
            }
            _rx_finish_and_check_crc();
        }
        break;

    default:
        /* 防御：phase 由本状态机独占管理，不应走到；兜底重新搜头 */
        _rx_seek_head(PROTO_ERR_OK);
        break;
    }
}

proto_err_t proto_rx_feed_bits(const uint8_t *bit_buf, uint16_t bit_count)
{
    if (bit_buf == NULL) {
        return PROTO_ERR_BUF_TOO_SMALL;
    }
    for (uint16_t i = 0; i < bit_count; ++i) {
        proto_rx_feed_bit(bit_buf[i]);
    }
    return PROTO_ERR_OK;
}

proto_err_t proto_rx_take_frame(proto_frame_t *out)
{
    if (out == NULL) {
        return PROTO_ERR_BUF_TOO_SMALL;
    }
    
    if (s_rx_ctx.state != PROTO_RX_DONE) {
        return PROTO_ERR_LEN_MISMATCH;  /* 状态不对 */
    }

    /* 拷贝帧 */
    *out = s_rx_ctx.frame;

    /* 复位状态机，准备接收下一帧 */
    s_rx_ctx.state = PROTO_RX_IDLE;
    s_rx_ctx.phase = RX_PHASE_SEEK_HEAD;
    _rx_clear_accum();
    _rx_clear_frame();

    return PROTO_ERR_OK;
}
