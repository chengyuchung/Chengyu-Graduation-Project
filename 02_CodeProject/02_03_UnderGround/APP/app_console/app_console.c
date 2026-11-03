/**
 * @file    app_console.c
 * @brief   井上节点串口命令控制台实现
 */

#include "app_console.h"

#include <string.h>
#include "mcal_uart.h"
#include "bsw_log.h"
#include "bsw_node_id.h"
#include "app_node_fsm.h"
#include "app_link.h"

/* ============================================================================ */
/* 内部状态                                                                       */
/* ============================================================================ */

/** 命令行长缓冲（含末尾 NUL） */
#define APP_CONSOLE_LINE_MAX  (32u)

static char    s_line_buf[APP_CONSOLE_LINE_MAX];
static uint8_t s_line_len = 0;

/* ============================================================================ */
/* 内部辅助                                                                       */
/* ============================================================================ */

/**
 * @brief 触发一条下行查询帧（井上 → 井下）
 * @param msg 查询子类型（proto_query_msg_t）
 * @param now_tick 当前时刻（ms）
 */
static void _send_query(proto_query_msg_t msg, uint32_t now_tick)
{
    uint8_t dst = bsw_node_id_get_downstream();
    if (dst == BSW_NODE_ADDR_UNKNOWN)
    {
        bsw_log("ERR no downlink (not linked)\r\n");
        return;
    }

    proto_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.addr.dst        = dst;
    frame.addr.src        = bsw_node_id_get();
    frame.type_info.type  = PROTO_TYPE_QUERY;
    frame.type_info.msg_num = (uint8_t)msg;
    frame.payload_len     = 0;

    if (!app_link_request_tx(&frame, now_tick))
    {
        bsw_log("ERR link busy\r\n");
    }
}

/**
 * @brief 解析一条完整命令行
 * @param now_tick 当前时刻（ms）
 */
static void _parse_line(uint32_t now_tick)
{
    s_line_buf[s_line_len] = '\0';

    switch (s_line_buf[0])
    {
    case 'v':
    case 'V':
        _send_query(PROTO_QUERY_VERSION, now_tick);
        break;

    case 't':
    case 'T':
        _send_query(PROTO_QUERY_TEMP_PRESS, now_tick);
        break;

    case 'h':
    case 'H':
    case '?':
        bsw_log("CMD: v=version t=temp/press h=help\r\n");
        break;

    default:
        bsw_log("ERR unknown cmd '%c'\r\n", s_line_buf[0]);
        break;
    }
}

/**
 * @brief 格式化并回显一条 QUERY 回复帧
 * @param p_frame 收到的帧
 */
static void _print_query_response(const proto_frame_t *p_frame)
{
    switch (p_frame->type_info.msg_num)
    {
    case PROTO_QUERY_VERSION:
        if (p_frame->payload_len >= PROTO_VERSION_PAYLOAD_SIZE)
        {
            uint32_t sw = (uint32_t)p_frame->payload[0]
                        | ((uint32_t)p_frame->payload[1] << 8)
                        | ((uint32_t)p_frame->payload[2] << 16)
                        | ((uint32_t)p_frame->payload[3] << 24);
            uint32_t hw = (uint32_t)p_frame->payload[4]
                        | ((uint32_t)p_frame->payload[5] << 8)
                        | ((uint32_t)p_frame->payload[6] << 16)
                        | ((uint32_t)p_frame->payload[7] << 24);
            bsw_log("VERSION sw=%u hw=%u\r\n", (unsigned)sw, (unsigned)hw);
        }
        break;

    case PROTO_QUERY_TEMP_PRESS:
        if (p_frame->payload_len >= PROTO_TEMP_PRESS_PAYLOAD_SIZE)
        {
            int16_t  temp  = (int16_t)((uint16_t)p_frame->payload[0]
                                     | ((uint16_t)p_frame->payload[1] << 8));
            uint32_t press = (uint32_t)p_frame->payload[2]
                           | ((uint32_t)p_frame->payload[3] << 8)
                           | ((uint32_t)p_frame->payload[4] << 16)
                           | ((uint32_t)p_frame->payload[5] << 24);
            bsw_log("TEMPPRESS temp=%d press=%u\r\n", (int)temp, (unsigned)press);
        }
        break;

    default:
        bsw_log("QUERY msg=%u\r\n", (unsigned)p_frame->type_info.msg_num);
        break;
    }
}

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

void app_console_init(void)
{
    s_line_len = 0;
    s_line_buf[0] = '\0';
}

void app_console_run(uint32_t now_tick)
{
    int16_t c;

    while ((c = mcal_uart_rx_getc(UART_ID_DEBUG)) >= 0)
    {
        /* 非井上节点没有上位机命令源，仅清空缓冲不解析 */
        if (app_node_fsm_get_role() != NODE_ROLE_SURFACE)
        {
            continue;
        }

        uint8_t b = (uint8_t)c;

        if ((b == '\r') || (b == '\n'))
        {
            if (s_line_len > 0)
            {
                _parse_line(now_tick);
                s_line_len = 0;
            }
        }
        else if (s_line_len < (APP_CONSOLE_LINE_MAX - 1u))
        {
            s_line_buf[s_line_len++] = (char)b;
        }
        /* 超出行长上限：丢弃多余字节，等换行 */
    }
}

void app_console_on_frame(const proto_frame_t *p_frame)
{
    if (p_frame == NULL)
    {
        return;
    }

    switch (p_frame->type_info.type)
    {
    case PROTO_TYPE_QUERY:
        _print_query_response(p_frame);
        break;

    case PROTO_TYPE_ALARM:
        bsw_log("ALARM msg=%u\r\n", (unsigned)p_frame->type_info.msg_num);
        break;

    default:
        break;
    }
}


