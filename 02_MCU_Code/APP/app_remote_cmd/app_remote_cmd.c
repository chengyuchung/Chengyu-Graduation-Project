/**
 * @file    app_remote_cmd.c
 * @brief   节点串口命令控制台实现
 */

#include "app_remote_cmd.h"

#include <string.h>
#include "mcal_uart.h"
#include "bsw_log.h"
#include "bsw_node_id.h"
#include "bsw_version.h"
#include "bsw_freq_storage.h"
#include "bsw_adc_ringbuf.h"   /* 噪声底调试：总线能量测量 */
#include "bsw_bfsk_mod.h"      /* 噪声底调试：采样与发送互斥判断 */
#include "app_node_fsm.h"
#include "app_link.h"
#include "app_frame_handler.h"   /* 本地查询回显：t/b/f 0 查自身复用查询处理表 */
#include "FreeRTOS.h"
#include "task.h"          /* taskENTER_CRITICAL：噪声监测 ADC check+act 与 Fsm-LBT 互斥 */

/* ============================================================================ */
/* 内部状态                                                                       */
/* ============================================================================ */

/** 命令行长缓冲（含末尾 NUL） */
#define APP_REMOTE_CMD_LINE_MAX  (32u)

static char    s_line_buf[APP_REMOTE_CMD_LINE_MAX];
static uint8_t s_line_len = 0;
static bool    s_line_overflow = false;

/* ============================================================================ */
/* 噪声底调试监测（命令 n 开关）                                                  */
/* ============================================================================
 * 用途：现场实测总线空闲噪声的 rms_sq，校准两个关键参数：
 *   - BSW_ADC_RINGBUF_SIGNAL_THRESHOLD（50000，忙/静判决门限）
 *   - 噪声基线（典型 < 10000）
 *
 * 机制：每 1000ms 在"LINKED 态 + 链路层 DEMOD 相位 + 调制器 IDLE"窗口开 ADC 采
 *       一个能量窗的总线能量，打印 rms_sq 后关 ADC。采样期间若链路层进入发送
 *       相位（LBT/MOD，调制器可能仍 IDLE），ADC 归属让给链路层，
 *       本轮放弃打印，不与任何收发业务冲突。
 *       仅井上节点开放噪声监测；其他角色的串口本机扫频不受此限制。
 */

#define NOISE_MON_INTERVAL_MS   (1000U)   /* 打印间隔（固定 1s，不随扫频挂钩） */
#define NOISE_MON_SAMPLE_MS     (MCAL_SYS_CFG_ENERGY_WINDOW_MS + 10U)   /* 采样等待（> 一个能量窗填满，当前 110ms） */

typedef enum {
    NOISE_MON_IDLE = 0,      /* 等下一个采样点 */
    NOISE_MON_SAMPLING,      /* ADC 已开，等窗口填满 */
} noise_mon_phase_t;

static bool              s_noise_mon_on     = false;
static noise_mon_phase_t s_noise_phase      = NOISE_MON_IDLE;
static uint32_t          s_noise_next_tick  = 0;   /* 下次采样起始时刻 */
static uint32_t          s_noise_sample_start = 0;

/* ============================================================================ */
/* 内部辅助                                                                       */
/* ============================================================================ */

/* 前向声明：本地查询回显复用 RESPOND 格式化（定义见文末） */
static void _print_query_response(const proto_frame_t *p_frame);

/**
 * @brief 触发一条下行查询帧（井上 → 目标节点）
 * @param msg 查询子类型（proto_query_msg_t）
 * @param target 目标节点地址 0~49；BSW_NODE_ADDR_UNKNOWN = 未指定（默认井下底节）
 * @param now_tick 当前时刻（ms）
 *
 * @details
 * 帧头 dst 填下一跳（逐跳转发/ACK 用），载荷首字节填真实目标节点
 * （端到端，中继逐跳转发时不改写）。
 */
static void _send_query(proto_query_msg_t msg, uint8_t target, uint32_t now_tick)
{
    uint8_t dst = bsw_node_id_get_downstream();
    if (dst == BSW_NODE_ADDR_UNKNOWN)
    {
        bsw_log("ERR no downlink (not linked)\r\n");
        return;
    }
    if (target == BSW_NODE_ADDR_UNKNOWN)
    {
        target = dst;   /* 未指定目标：默认井下底节（兼容旧命令格式） */
    }

    proto_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.addr.dst        = dst;
    frame.addr.src        = bsw_node_id_get();
    frame.type_info.type  = PROTO_TYPE_QUERY;
    frame.type_info.msg_num = (uint8_t)msg;
    frame.payload_len     = PROTO_CMD_PAYLOAD_SIZE;  /* [target(1)] */
    frame.payload[0]      = target;                  /* 真实目标节点 */

    if (!app_link_request_tx(&frame, now_tick))
    {
        bsw_log("ERR link busy\r\n");
    }
}

/**
 * @brief 触发一条下行控制帧（井上 → 目标节点）
 * @param msg 控制子类型（proto_control_msg_t）
 * @param target 目标节点地址 0~49；BSW_NODE_ADDR_UNKNOWN = 未指定（默认井下底节）
 * @param now_tick 当前时刻（ms）
 *
 * @details
 * 帧头 dst 填下一跳（逐跳转发/ACK 用），载荷首字节填真实目标节点
 * （端到端，中继逐跳转发时不改写）。
 */
static void _send_control(proto_control_msg_t msg, uint8_t target, uint32_t now_tick)
{
    uint8_t dst = bsw_node_id_get_downstream();
    if (dst == BSW_NODE_ADDR_UNKNOWN)
    {
        bsw_log("ERR no downlink (not linked)\r\n");
        return;
    }
    if (target == BSW_NODE_ADDR_UNKNOWN)
    {
        target = dst;   /* 未指定目标：默认井下底节（兼容旧命令格式） */
    }

    proto_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.addr.dst        = dst;
    frame.addr.src        = bsw_node_id_get();
    frame.type_info.type  = PROTO_TYPE_CONTROL;
    frame.type_info.msg_num = (uint8_t)msg;
    frame.payload_len     = PROTO_CMD_PAYLOAD_SIZE;  /* [target(1)] */
    frame.payload[0]      = target;                  /* 真实目标节点 */

    if (!app_link_request_tx(&frame, now_tick))
    {
        bsw_log("ERR link busy\r\n");
    }
}

/**
 * @brief 解析查询命令的可选目标节点参数（"t 3" 中的 3）
 * @param p 命令行跳过命令字符后的剩余串
 * @param p_target 输出目标地址；合法省略时输出 BSW_NODE_ADDR_UNKNOWN
 * @return true = 合法目标或合法省略；false = 非法输入，调用方必须拒绝组帧
 */
static bool _parse_target_arg(const char *p, uint8_t *p_target)
{
    if (p == NULL || p_target == NULL)
    {
        return false;
    }

    while (*p == ' ' || *p == '\t')
    {
        ++p;
    }
    if (*p == '\0')
    {
        *p_target = BSW_NODE_ADDR_UNKNOWN;
        return true;
    }

    uint16_t val = 0;
    bool has_digit = false;
    while (*p >= '0' && *p <= '9')
    {
        has_digit = true;
        val = val * 10u + (uint16_t)(*p - '0');
        if (val > BSW_NODE_ID_ADDR_MAX)
        {
            return false;
        }
        ++p;
    }
    while (*p == ' ' || *p == '\t')
    {
        ++p;
    }
    if (!has_digit || *p != '\0' || val > BSW_NODE_ID_ADDR_MAX)
    {
        return false;
    }

    *p_target = (uint8_t)val;
    return true;
}

static void _send_query_arg(proto_query_msg_t msg, const char *p, uint32_t now_tick)
{
    uint8_t target = BSW_NODE_ADDR_UNKNOWN;
    if (!_parse_target_arg(p, &target))
    {
        bsw_log("ERR target arg: expected node 0..49\r\n");
        return;
    }

    /* 目标即本机（井上 t/b/f 0 查自身）：井上与其他节点一样有自己的温压/电量/频点，
     * 本地读自身数据组 RESPOND 并回显，不下总线、不占用在途锁（AUD-023）。
     * 数据无效时处理表返回 0 帧并已打印 WARN，与远端查询门禁一致。 */
    if (target == bsw_node_id_get())
    {
        proto_frame_t reply;
        uint8_t reply_count = 0;
        if (app_frame_handler_local_query((uint8_t)msg, &reply, &reply_count)
            == FRAME_HANDLER_OK)
        {
            if (reply_count > 0u)
            {
                _print_query_response(&reply);
            }
        }
        else
        {
            bsw_log("ERR local query failed\r\n");
        }
        return;
    }

    _send_query(msg, target, now_tick);
}

/* 串口无参数或目标等于本机地址时，只请求本机下行扫频，不组无线控制帧。 */
static void _request_local_scan(void)
{
    if (!app_node_fsm_has_downlink())
    {
        bsw_log("ERR local scan: underground node has no downlink\r\n");
        return;
    }
    if (!app_node_fsm_request_scan_order(1U))
    {
        bsw_log("ERR local scan request busy\r\n");
        return;
    }
    bsw_log("OK local scan queued (node=%u)\r\n",
            (unsigned)bsw_node_id_get());
}

/**
 * @brief 分流串口扫频命令
 * @param p 命令字符 s 后的参数串
 * @param now_tick 当前时刻（仅远程无线命令使用）
 *
 * @details s / s <本机地址>：任意非底节节点本机扫下行；
 *          s <其他地址>：仅井上可沿既有链路远程下发 CONTROL_SCAN。
 */
static void _handle_scan_command(const char *p, uint32_t now_tick)
{
    const char *arg = p;
    while (*arg == ' ' || *arg == '\t')
    {
        ++arg;
    }

    if (*arg == '\0')
    {
        _request_local_scan();
        return;
    }

    uint8_t target = BSW_NODE_ADDR_UNKNOWN;
    if (!_parse_target_arg(p, &target))
    {
        bsw_log("ERR usage: s [node 0..49]\r\n");
        return;
    }

    if (target == bsw_node_id_get())
    {
        _request_local_scan();
        return;
    }

    if (app_node_fsm_get_role() != NODE_ROLE_SURFACE)
    {
        bsw_log("ERR remote scan only for surface; use 's' for local scan\r\n");
        return;
    }

    _send_control(PROTO_CONTROL_SCAN, target, now_tick);
}

/**
 * @brief 解析并执行本机地址设置命令（id <十进制 1~49>，0 为井上专用配置）
 *
 * @details
 * 命令仅写 Flash，不改变当前运行中的 s_node_id：改地址会打乱链路状态机、
 * 频点方向与邻居关系，必须重启后统一重算。故打印"重启生效"提示。
 */
static void _parse_set_id(void)
{
    /* 命令格式 "id <n>"：须至少 2 字符且第 2 字符为 'd'/'D'。
     * 否则对短行（如单字符 "i"）p = buf+2 会越过 NUL 终止符，读到上一条
     * 命令残留字节，可能误解析出地址并写 Flash；非 "id" 格式也一律拒绝。 */
    if ((s_line_len < 2u)
        || ((s_line_buf[1] != 'd') && (s_line_buf[1] != 'D')))
    {
        bsw_log("ERR usage: id <1..49>\r\n");
        return;
    }

    const char *p = s_line_buf + 2;   /* 跳过 "id"（此时必在终止符处或之前） */

    while (*p == ' ' || *p == '\t')
    {
        ++p;
    }

    uint16_t val = 0;
    bool has_digit = false;
    while (*p >= '0' && *p <= '9')
    {
        has_digit = true;
        val = val * 10u + (uint16_t)(*p - '0');
        if (val > BSW_NODE_ID_ADDR_MAX)
        {
            bsw_log("ERR addr out of range (1..49)\r\n");
            return;
        }
        ++p;
    }

    while (*p == ' ' || *p == '\t')
    {
        ++p;
    }

    if (!has_digit || *p != '\0' || val == 0U || val > BSW_NODE_ID_ADDR_MAX)
    {
        bsw_log("ERR usage: id <1..49>\r\n");
        return;
    }

    uint8_t new_id = (uint8_t)val;
    if (bsw_freq_storage_save_local_addr(new_id) != 0)
    {
        bsw_log("ERR save addr to flash failed\r\n");
        return;
    }

    bsw_log("OK local addr=%u saved; current=%u (reboot to apply)\r\n",
            (unsigned)new_id, (unsigned)bsw_node_id_get());
}

/**
 * @brief 噪声底调试监测推进一步（Cmd 任务每 10ms 调用）
 */
static void _noise_monitor_run(uint32_t now_tick)
{
    if (!s_noise_mon_on)
    {
        return;
    }

    switch (s_noise_phase)
    {
    case NOISE_MON_IDLE:
    {
        if ((int32_t)(now_tick - s_noise_next_tick) < 0)
        {
            return;
        }
        /* 采样条件：LINKED 态 + 链路层 DEMOD 相位 + 调制器空闲。
         * LBT/MOD 期间调制器可能仍 IDLE 但 ADC 归链路层所有，
         * 必须用相位门控避让（不与收发业务冲突）。
         * 门控判定 + enable 包进临界区：屏蔽 Fsm 抢占，消除"判 DEMOD 后
         * Fsm 切 MOD-LBT"的跨任务 TOCTOU（ADC 归属竞态）。 */
        bsw_adc_ringbuf_ret_t en_ret = BSW_ADC_RINGBUF_OK;
        taskENTER_CRITICAL();
        if ((app_node_fsm_get_state() != NODE_LINKED)
            || (app_link_get_phase() != LINK_PHASE_DEMOD)
            || (bsw_bfsk_mod_get_state() != BSW_BFSK_MOD_IDLE))
        {
            s_noise_next_tick = now_tick + 100U;   /* 条件不满足，稍后重试 */
        }
        else
        {
            /* enable 为静默原语（内部无日志），临界区内安全；
             * 返回值带出临界区外判定，失败 WARN 不得在关中断内打印 */
            en_ret = bsw_adc_ringbuf_enable();
            if (en_ret == BSW_ADC_RINGBUF_OK)
            {
                s_noise_sample_start = now_tick;
                s_noise_phase = NOISE_MON_SAMPLING;
            }
        }
        taskEXIT_CRITICAL();

        if (en_ret != BSW_ADC_RINGBUF_OK)
        {
            /* 启动失败：保持 IDLE，按监测间隔重试（限频 1 条/s 防刷屏） */
            bsw_log("NOISE WARN adc enable failed, retry later\r\n");
            s_noise_next_tick = now_tick + NOISE_MON_INTERVAL_MS;
        }
        break;
    }

    case NOISE_MON_SAMPLING:
    {
        if ((uint32_t)(now_tick - s_noise_sample_start) < NOISE_MON_SAMPLE_MS)
        {
            return;
        }

        /* 复查 + 测量 + disable 包进临界区：防与 Fsm-LBT 的 enable/disable 交错
         * （Cmd disable 关掉 LBT 正用的 ADC → 误判静默抢发）。业务发送已启动
         * （调制器非 IDLE / 链路层离开 DEMOD / 离开 LINKED）则不动 ADC，放弃本轮。
         * bsw_log 移到临界区外（轮询 UART 耗时 ms 级，不可关中断发送）。 */
        uint32_t rms_sq = 0U;
        bool sampled = false;
        taskENTER_CRITICAL();
        if ((app_node_fsm_get_state() == NODE_LINKED)
            && (app_link_get_phase() == LINK_PHASE_DEMOD)
            && (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE))
        {
            rms_sq = bsw_adc_ringbuf_calc_rms_sq();
            bsw_adc_ringbuf_disable();
            sampled = true;
        }
        taskEXIT_CRITICAL();

        if (sampled)
        {
            bsw_log("NOISE node=%u rms_sq=%lu thr=%u %s\r\n",
                    (unsigned)bsw_node_id_get(),
                    (unsigned long)rms_sq,
                    (unsigned)BSW_ADC_RINGBUF_SIGNAL_THRESHOLD,
                    (rms_sq > BSW_ADC_RINGBUF_SIGNAL_THRESHOLD) ? "BUSY" : "QUIET");
        }

        s_noise_phase = NOISE_MON_IDLE;
        s_noise_next_tick = now_tick + NOISE_MON_INTERVAL_MS;
        break;
    }

    default:
        s_noise_phase = NOISE_MON_IDLE;
        break;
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
    case 'i':
    case 'I':
        /* 本机地址设置：所有节点（井上/中继/井下）现场均可用 */
        _parse_set_id();
        break;

    case 'v':
    case 'V':
        /* 版本号全节点一致，不下发查询帧，直接回显本机固件版本 */
        {
            const bsw_version_info_t *p_ver = bsw_version_get_info();
            bsw_log("VERSION src=%u sw=%u hw=%u\r\n",
                    (unsigned)bsw_node_id_get(),
                    (unsigned)p_ver->sw_version_date,
                    (unsigned)p_ver->hw_version_date);
        }
        break;

    case 't':
    case 'T':
    case 'b':
    case 'B':
    case 'f':
    case 'F':
        /* 查询命令仅井上节点可用 */
        if (app_node_fsm_get_role() != NODE_ROLE_SURFACE)
        {
            bsw_log("ERR query cmd only for surface node\r\n");
            break;
        }
        if ((s_line_buf[0] == 't') || (s_line_buf[0] == 'T'))
        {
            _send_query_arg(PROTO_QUERY_TEMP_PRESS, s_line_buf + 1, now_tick);
        }
        else if ((s_line_buf[0] == 'b') || (s_line_buf[0] == 'B'))
        {
            _send_query_arg(PROTO_QUERY_BATTERY, s_line_buf + 1, now_tick);
        }
        else
        {
            _send_query_arg(PROTO_QUERY_FREQ, s_line_buf + 1, now_tick);
        }
        break;

    case 's':
    case 'S':
        /* 无参数/本机地址：任意角色本机扫频；其他目标：仅井上远程下发。 */
        _handle_scan_command(s_line_buf + 1, now_tick);
        break;

    case 'n':
    case 'N':
        /* 噪声监测仅井上开放；其他角色仍可使用串口本机扫频。 */
        if (app_node_fsm_get_role() != NODE_ROLE_SURFACE)
        {
            bsw_log("ERR noise cmd only for surface node\r\n");
            break;
        }
        s_noise_mon_on = !s_noise_mon_on;
        if (s_noise_mon_on)
        {
            s_noise_phase = NOISE_MON_IDLE;
            s_noise_next_tick = now_tick;   /* 立即开始第一轮 */
            bsw_log("NOISE monitor ON (interval 1000ms)\r\n");
        }
        else
        {
            /* 关闭时若正借用 ADC 采样且链路层仍在 DEMOD 相位、调制器空闲，归还 ADC。
             * 复查 + disable 包进临界区，同 SAMPLING 分支（防关掉 Fsm-LBT 正用的 ADC）。 */
            taskENTER_CRITICAL();
            if ((s_noise_phase == NOISE_MON_SAMPLING)
                && (app_node_fsm_get_state() == NODE_LINKED)
                && (app_link_get_phase() == LINK_PHASE_DEMOD)
                && (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE))
            {
                bsw_adc_ringbuf_disable();
            }
            s_noise_phase = NOISE_MON_IDLE;
            taskEXIT_CRITICAL();
            bsw_log("NOISE monitor OFF\r\n");
        }
        break;

    case 'h':
    case 'H':
        /* 心跳巡检：固定查至井下底节，逐跳 alive 验证全链路。
         * 各中继逐跳回 ALIVE 证明与直接上级链路正常，底节回
         * RESPOND_HEARTBEAT 端到端；任一跳超时由该节点上报 ALARM_LINK_FAIL */
        if (app_node_fsm_get_role() != NODE_ROLE_SURFACE)
        {
            bsw_log("ERR heartbeat cmd only for surface node\r\n");
            break;
        }
        _send_query(PROTO_QUERY_HEARTBEAT, BSW_NODE_ADDR_UNDERGROUND, now_tick);
        break;

    case 'd':
    case 'D':
        /* depth <hops>：上位机告知井上真实链深（节点数-1），应答预算按此换算 */
        if (app_node_fsm_get_role() != NODE_ROLE_SURFACE)
        {
            bsw_log("ERR depth cmd only for surface node\r\n");
            break;
        }
        {
            uint8_t hops = BSW_NODE_ADDR_UNKNOWN;
            if (!_parse_target_arg(s_line_buf + 1, &hops)
                || (hops < 1U) || (hops > BSW_NODE_ADDR_UNDERGROUND))
            {
                bsw_log("ERR depth arg 1..49\r\n");
                break;
            }
            app_link_set_chain_depth(hops);
            bsw_log("DEPTH chain=%u\r\n", (unsigned)hops);
        }
        break;

    case '?':
        bsw_log("CMD: v t|b|f[ node] s=local scan s <node>=remote(surface) h id n d ?\r\n");
        break;

    default:
        bsw_log("ERR unknown cmd '%c'\r\n", s_line_buf[0]);
        break;
    }
}

/**
 * @brief 格式化并回显一条 RESPOND 回复帧
 * @param p_frame 收到的帧
 *
 * @details
 * RESPOND 帧载荷首字节为真实来源节点（端到端，中继透传不改写），
 * 其后为业务数据：
 *   TEMP_PRESS: [source(1)][temp_centi_c(2)][pressure_kpa(2)]
 *   BATTERY   : [source(1)][batt_pct(1)]
 *   FREQ      : [source(1)][up_f0(2)][up_f1(2)][dn_f0(2)][dn_f1(2)]（0.1Hz 单位）
 */
static void _print_query_response(const proto_frame_t *p_frame)
{
    uint8_t src = p_frame->payload[0];   /* 真实来源节点 */

    switch (p_frame->type_info.msg_num)
    {
    case PROTO_RESPOND_TEMP_PRESS:
        if (p_frame->payload_len >= PROTO_RESPOND_TEMP_PRESS_PAYLOAD_SIZE)
        {
            int16_t  temp = (int16_t)((uint16_t)p_frame->payload[1]
                                    | ((uint16_t)p_frame->payload[2] << 8));
            uint16_t pkpa = (uint16_t)((uint16_t)p_frame->payload[3]
                                    | ((uint16_t)p_frame->payload[4] << 8));
            bsw_log("TEMPPRESS src=%u temp=%d press=%u kPa\r\n",
                    (unsigned)src, (int)temp, (unsigned)pkpa);
        }
        break;

    case PROTO_RESPOND_BATTERY:
        if (p_frame->payload_len >= PROTO_RESPOND_BATTERY_PAYLOAD_SIZE)
        {
            bsw_log("BATTERY src=%u pct=%u%%\r\n",
                    (unsigned)src, (unsigned)p_frame->payload[1]);
        }
        break;

    case PROTO_RESPOND_FREQ:
        if (p_frame->payload_len >= PROTO_RESPOND_FREQ_PAYLOAD_SIZE)
        {
            uint16_t up_f0_dhz = (uint16_t)((uint16_t)p_frame->payload[1]
                                          | ((uint16_t)p_frame->payload[2] << 8));
            uint16_t up_f1_dhz = (uint16_t)((uint16_t)p_frame->payload[3]
                                          | ((uint16_t)p_frame->payload[4] << 8));
            uint16_t dn_f0_dhz = (uint16_t)((uint16_t)p_frame->payload[5]
                                          | ((uint16_t)p_frame->payload[6] << 8));
            uint16_t dn_f1_dhz = (uint16_t)((uint16_t)p_frame->payload[7]
                                          | ((uint16_t)p_frame->payload[8] << 8));
            bsw_log("FREQ src=%u up=%u.%uHz,%u.%uHz dn=%u.%uHz,%u.%uHz\r\n",
                    (unsigned)src,
                    (unsigned)(up_f0_dhz / 10U), (unsigned)(up_f0_dhz % 10U),
                    (unsigned)(up_f1_dhz / 10U), (unsigned)(up_f1_dhz % 10U),
                    (unsigned)(dn_f0_dhz / 10U), (unsigned)(dn_f0_dhz % 10U),
                    (unsigned)(dn_f1_dhz / 10U), (unsigned)(dn_f1_dhz % 10U));
        }
        break;

    case PROTO_RESPOND_HEARTBEAT:
        /* 全链路通畅：心跳目标节点的回执逐跳到达井上 */
        bsw_log("HEARTBEAT OK src=%u full link alive\r\n", (unsigned)src);
        break;

    case PROTO_RESPOND_HEARTBEAT_ALIVE:
        /* 逐跳存活确认：首跳中继向井上证明"井上<->中继1"链路正常。
         * ALIVE 逐跳消费，能到达井上的只有首跳中继的这一帧 */
        bsw_log("HEARTBEAT ALIVE src=%u hop ok\r\n", (unsigned)src);
        break;

    default:
        bsw_log("RESPOND msg=%u\r\n", (unsigned)p_frame->type_info.msg_num);
        break;
    }
}

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

void app_remote_cmd_init(void)
{
    s_line_len = 0;
    s_line_overflow = false;
    s_line_buf[0] = '\0';
}

void app_remote_cmd_run(uint32_t now_tick)
{
    int16_t c;

    while ((c = mcal_uart_rx_getc(UART_ID_DEBUG)) >= 0)
    {
        uint8_t b = (uint8_t)c;

        if ((b == '\r') || (b == '\n'))
        {
            if (s_line_overflow)
            {
                bsw_log("ERR command too long\r\n");
            }
            else if (s_line_len > 0)
            {
                _parse_line(now_tick);
            }
            s_line_len = 0;
            s_line_overflow = false;
        }
        else if (!s_line_overflow)
        {
            if (s_line_len < (APP_REMOTE_CMD_LINE_MAX - 1u))
            {
                s_line_buf[s_line_len++] = (char)b;
            }
            else
            {
                /* 超限后整行作废，避免截断成另一条合法命令而误触发扫频。 */
                s_line_overflow = true;
            }
        }
    }

    /* 噪声底调试监测推进（与命令解析共用 10ms 节拍） */
    _noise_monitor_run(now_tick);
}

void app_remote_cmd_on_frame(const proto_frame_t *p_frame)
{
    if (p_frame == NULL)
    {
        return;
    }

    switch (p_frame->type_info.type)
    {
    case PROTO_TYPE_RESPOND:
        _print_query_response(p_frame);
        break;

    case PROTO_TYPE_ALARM:
        if ((p_frame->type_info.msg_num == PROTO_ALARM_LINK_FAIL)
            && (p_frame->payload_len >= PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE))
        {
            /* 载荷 [上报节点][其下级]；下级 0xFF 是扫频未发现新下级的协议哨兵。
             * 文本格式保持不变，由上位机对 0xFF 特判，避免破坏既有解析。 */
            uint8_t node_addr = p_frame->payload[0];
            uint8_t dn_addr   = p_frame->payload[1];
            bsw_log("LINK FAIL between node %u and %u\r\n",
                    (unsigned)node_addr, (unsigned)dn_addr);
        }
        else if ((p_frame->type_info.msg_num == PROTO_ALARM_LINK_RESTORE)
                 && (p_frame->payload_len >= PROTO_ALARM_LINK_RESTORE_PAYLOAD_SIZE))
        {
            /* 链路恢复告警：曾报死的下游重新建链 [重建节点(1)][其下游(1)] */
            uint8_t node_addr = p_frame->payload[0];
            uint8_t dn_addr   = p_frame->payload[1];
            bsw_log("LINK RESTORE between node %u and %u\r\n",
                    (unsigned)node_addr, (unsigned)dn_addr);
        }
        break;

    default:
        break;
    }
}


