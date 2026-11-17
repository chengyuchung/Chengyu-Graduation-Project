/**
 * @file    bsw_proto.h
 * @brief   BFSK 链路统一协议帧 - BSW 层
 *
 * 依据 01_docs/02_design/统一帧协议.md 实现。
 * 是 BFSK 链路所有节点共享的"协议宪法"，井下 / 中继 / 井上 都按此编码。
 *
 * ==================== 帧格式（线缆上）====================
 *
 *      ┌──────┬──────────┬────────────┬──────┬──────────────┬──────────┬──────┐
 *      │ HEAD │  ADDR    │ TYPE_INFO  │ LEN  │   PAYLOAD    │  CRC16   │ TAIL │
 *      │ 0xFF │ DST<<4|SRC│ TYPE<<4|MN│0..LEN│   LEN bytes  │ L,H 字节 │ 0x00 │
 *      │ 1B   │   1B     │    1B      │ 1B   │  转义后数据  │ 转义后 2B│  1B  │
 *      └──────┴──────────┴────────────┴──────┴──────────────┴──────────┴──────┘
 *
 *      - HEAD       = 0xFF（固定，起始标记，不转义）
 *      - ADDR       = DST(4 bit) << 4 | SRC(4 bit)
 *      - TYPE_INFO  = TYPE(4 bit) << 4 | MSG_NUM(4 bit)
 *      - LEN        = PAYLOAD 原始字节数（不是转义后）
 *      - PAYLOAD    = 载荷（按 §3 转义规则）
 *      - CRC16      = CRC-16/CCITT-FALSE，低字节先，按 §7 覆盖范围计算
 *      - TAIL       = 0x00（固定，结束标记，不转义）
 *
 * ==================== 字节序 ====================
 *
 *      所有多字节字段小端（little-endian）。CRC16 低字节先发。
 *
 * ==================== 转义（§3）====================
 *
 *      仅 PAYLOAD 和 CRC16 字段生效，HEAD/ADDR/TYPE_INFO/LEN/TAIL 不转义。
 *
 *          原始 0xFF  →  0xFE 0x01
 *          原始 0x00  →  0xFE 0x02
 *          原始 0xFE  →  0xFE 0x03   （ESC 自身也要转义）
 *
 * ==================== CRC 覆盖范围（§7）====================
 *
 *      从 ADDR（第 1 字节）到 PAYLOAD 末尾的"原始字节"。
 *      - 包含：ADDR、TYPE_INFO、LEN、PAYLOAD（原始未转义）
 *      - 不包含：HEAD、CRC16 自身、TAIL
 *
 * ==================== 帧类型快速参考 ====================
 *
 *   TYPE     | 枚举名           | 用途           | 子类型分类
 *   ---------|------------------|----------------|-----------------------------------------------
 *   0x0      | PROTO_TYPE_QUERY   | 查询命令（请求上报） | TEMP_PRESS, BATTERY, FREQ, HEARTBEAT
 *   0x1      | PROTO_TYPE_CONTROL | 控制命令（设置参数/状态） | SCAN（原休眠/唤醒/阈值设置已废弃）
 *   0x2      | PROTO_TYPE_ASK     | 逐跳握手       | 仅 FREQ_PAIR(0xB)（旧 HEARTBEAT/ALIVE/ACK/NACK 已移除）
 *   0x3      | PROTO_TYPE_RESPOND | 查询数据回复（上行） | TEMP_PRESS, BATTERY, FREQ, HEARTBEAT, HEARTBEAT_ALIVE
 *   0x4      | PROTO_TYPE_ALARM   | 链路告警       | LINK_FAIL, LINK_RESTORE
 *   其他     | PROTO_TYPE_RESERVED | 保留              | -
 *
 *   每种 TYPE 下独立计数 MSG_NUM（4 位，0~15）。
 *   特殊：PROTO_TYPE_ASK 以 MSG_NUM 最高位区分询问(0x0-0x7)/应答(0x8-0xF)。
 *
 * ==================== 典型通信流程 ====================
 *
 *   场景 1：温压查询（井上 -> 井下底节）
 *      1. 井上 -> 底节：QUERY_TEMP_PRESS（中继逐跳转发）
 *      2. 底节 -> 井上：RESPOND_TEMP_PRESS + 数据（中继逐跳转发）
 *      （业务帧即发即忘，无链路层 ACK/重传）
 *
 *   场景 2：心跳巡检（井上 -> 井下底节，逐跳 alive 确认）
 *      1. 井上 -> 底节：QUERY_HEARTBEAT（载荷 target = 底节，固定全链路巡检）
 *      2. 中继 K 收到上级转来的心跳后：
 *         a. 先向直接上级回 RESPOND_HEARTBEAT_ALIVE（载荷 source=K），
 *            确认"上级与我之间链路正常"；该帧逐跳消费，上级收到即止，
 *            不再继续上行；
 *         b. 再向直接下级转发 QUERY_HEARTBEAT（下行不可用或已缓存
 *            故障时不转发，直接向上报 ALARM_LINK_FAIL）。
 *      3. 底节（目标节点）收到心跳：回 RESPOND_HEARTBEAT 逐跳上行至井上。
 *      4. 中继 K 向下转发心跳后武装逐跳存活定时器（固定超时，不随深度
 *         增长）：超时前未收到下游任何上行帧（正常为下游的 ALIVE），
 *         向上报 ALARM_LINK_FAIL[(K<<4)|其直接下级] 并缓存该故障；
 *         后续 QUERY_HEARTBEAT 到达 K 时直接重报，不再下转。
 *      5. 井上判定：收到 RESPOND_HEARTBEAT = 全链路通畅；
 *         收到 ALARM_LINK_FAIL = 链路断裂，断点位置由载荷指明。
 *
 *   场景 3：链路故障告警（中继 -> 井上）
 *      1. 中继 -> 井上：ALARM_LINK_FAIL（下游坏死，即发即忘）
 *
 *   场景 4：链路恢复（中继 -> 井上）
 *      1. 中继与此前报死的下游重建链路
 *      2. 中继 -> 井上：ALARM_LINK_RESTORE[(node<<4)|downstream]；
 *         上游中继逐跳转发并清除各自缓存的故障项。
 *
 * ==================== 模块依赖 ====================
 *
 *      应用层    app_node_fsm    →  构造帧 / 消费解调事件
 *      链路层    bsw_bfsk_demod  →  字节流来源（接收）/ 字节流去向（发送）
 *      协议层    bsw_proto       →  本模块：字节流 ↔ 帧对象
 *      地址表    bsw_node_id     →  地址常量复用
 *
 * @todo    可选：CRC-16 查表实现（节省 CPU）；当前为按位计算，~8×CPU 换 0 ROM
 */

#ifndef BSW_PROTO_H
#define BSW_PROTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#include "bsw_node_id.h"   /* BSW_NODE_ADDR_* 地址常量 */

/* ============================================================================
 * 帧边界常量
 * ============================================================================ */

#define PROTO_HEAD              (0xFFu)   /* 帧起始固定字节 */
#define PROTO_TAIL              (0x00u)   /* 帧结束固定字节 */
#define PROTO_ESC               (0xFEu)   /* 转义引导字节 */

/* ============================================================================
 * 帧长度限制
 * ============================================================================ */

#define PROTO_PAYLOAD_MAX       (10u)     /* 单帧 PAYLOAD 最大字节数（原始，未转义）*/
#define PROTO_ADDR_NIBBLE_MASK  (0x0Fu)   /* 4 位地址掩码 */

/* ============================================================================
 * 协议字段大小常量
 * ============================================================================ */

#define PROTO_CRC16_SIZE        (2u)      /* CRC16 字段字节数 */

/* ============================================================================
 * 整帧字节数限制
 * ============================================================================ */

/**
 * @brief 整帧线缆字节上限（最坏情况：PAYLOAD 和 CRC16 每个字节都被转义成 2 字节）
 * @details 计算：
 *          HEAD(1) + ADDR(1) + TYPE_INFO(1) + LEN(1)
 *        + PAYLOAD 转义后(2 * PROTO_PAYLOAD_MAX = 20)
 *        + CRC16 转义后(2 * PROTO_CRC16_SIZE = 4)
 *        + TAIL(1)
 *        = 29，缓冲上限取 64（与发送器 BSW_BFSK_MOD_MAX_BYTES 一致，仍有充足余量）
 */
#define PROTO_FRAME_MAX         (64u)

/**
 * @brief 整帧最小字节数
 * @details HEAD + ADDR + TYPE_INFO + LEN=0 + CRC16 + TAIL = 7 字节
 * @note    接收状态机以此值作为 TAIL 判定下限：攒够该长度前出现的 0x00
 *          只可能是不转义的头部字段（LEN=0 / TYPE_INFO=0x00 / ADDR=0x00），
 *          不可能是真帧尾。
 */
#define PROTO_FRAME_MIN         (7u)

/* ============================================================================
 * TYPE - 帧类型（4 位大类，共 5 种已定义）
 * ============================================================================ */

typedef enum
{
    PROTO_TYPE_QUERY      = 0x0,    /* 查询帧：命令，请求对方上报数据 */
    PROTO_TYPE_CONTROL    = 0x1,    /* 控制帧：命令，设置参数/状态 */
    PROTO_TYPE_ASK        = 0x2,    /* 询问/应答帧：逐跳握手协议（MSG_NUM 0x0-0x7 为询问，0x8-0xF 为应答）*/
    PROTO_TYPE_RESPOND    = 0x3,    /* 响应帧：查询命令的数据回复（上行） */
    PROTO_TYPE_ALARM      = 0x4,    /* 警报帧：链路故障 / 链路恢复 */
    PROTO_TYPE_RESERVED   = 0xF,    /* 保留 */
} proto_type_t;

/* ============================================================================
 * MSG_NUM - 子类型（每种 TYPE 独立计数，4 位）
 * ============================================================================ */

/**
 * @brief QUERY - 查询帧子类型（§6.1）
 * @details 请求对方上报数据。载荷 = [target(1)] 端到端目标地址
 *          （PROTO_CMD_PAYLOAD_SIZE），中继逐跳转发不改写。
 */
typedef enum
{
    PROTO_QUERY_TEMP_PRESS = 0x0,   /* 触发对方上报温压 */
    PROTO_QUERY_BATTERY    = 0x1,   /* 触发对方上报电池电压/电量 */
    /* 0x2 原 PROTO_QUERY_FAULT 已废弃：传感器故障查询不再使用，帧 ID 不得复用 */
    /* 0x3 原 PROTO_QUERY_VERSION 已废弃：全节点固件版本一致，
     * 版本号由井上串口命令 v 本地回显，不再经链路查询 */
    PROTO_QUERY_FREQ       = 0x4,   /* 触发对方上报上/下行通信频对 */
    PROTO_QUERY_HEARTBEAT  = 0x5,   /* 载荷 [target(1)]：心跳巡检，井上 -> 目标节点 */
} proto_query_msg_t;

/**
 * @brief CONTROL - 控制帧子类型（§6.2）
 * @details 设置参数/状态
 */
typedef enum
{
    /* 0x0 ~ 0x4 已废弃：原 SET_SLEEP_DUR/SLEEP/WAKE/SET_TEMP_THRESH/
     * SET_PRESS_THRESH（休眠/唤醒/阈值设置功能不再使用），帧 ID 不得复用 */
    PROTO_CONTROL_SCAN             = 0x5,   /* (空) 命令下级节点进入扫频状态（仅由上级下发，节点不得自行进入） */
} proto_control_msg_t;

/**
 * @brief RESPOND - 响应帧子类型（查询命令的数据回复，上行）
 * @details 与 QUERY 子类型一一对应：井上发起 QUERY_*，目标节点以 RESPOND_* 回数据。
 *          载荷首字节为真实来源节点（端到端，不被中继改写），其后为业务数据。
 * @note    例外：HEARTBEAT_ALIVE 为逐跳存活确认帧（中继 -> 直接上级），
 *          由直接上级逐跳消费，不端到端上行至井上。
 */
typedef enum
{
    PROTO_RESPOND_TEMP_PRESS = 0x0,   /* 温压查询回复：载荷 [source(1)][temperature_centi_c(2)][pressure_kpa(2)] */
    PROTO_RESPOND_BATTERY    = 0x1,   /* 电池查询回复：载荷 [source(1)][batt_pct(1)] */
    PROTO_RESPOND_FREQ       = 0x4,   /* 频点查询回复：载荷 [source(1)][up_f0(2)][up_f1(2)][dn_f0(2)][dn_f1(2)] */
    PROTO_RESPOND_HEARTBEAT = 0x5,  /* 载荷 [source(1)]：全链路通畅回复，目标节点 -> 井上 */
    PROTO_RESPOND_HEARTBEAT_ALIVE = 0x6, /* 载荷 [source(1)]：逐跳存活回复，中继 -> 直接上级，逐跳消费不上转 */
} proto_respond_msg_t;

/**
 * @brief ASK - 询问/应答帧子类型（仅逐跳握手）
 * @details MSG_NUM 最高位区分询问(0x0-0x7) / 应答(0x8-0xF)。
 * 
 * @note 仅保留 FREQ_PAIR：心跳已迁至 QUERY/RESPOND_HEARTBEAT，
 *       ACK/NACK 随链路层重传机制一并移除（业务帧即发即忘）。
 *       已移除的帧 ID 不得复用。
 */
typedef enum
{
    /* 询问子类型 (0x0 - 0x7)：已无，旧 HEARTBEAT(0x0) 已移除 */
    /* 应答子类型 (0x8 - 0xF)：旧 ALIVE(0x8)/ACK(0x9)/NACK(0xA) 已移除 */
    PROTO_ASK_FREQ_PAIR    = 0xB,   /* 载荷 [f0_hz(2)][f1_hz(2)]：频点确认应答（扫频建链） */
} proto_ask_msg_t;

/**
 * @brief ALARM - 警报帧子类型（§6.5）
 * @details 仅链路告警（故障 + 恢复）：
 *          原 0x0~0x3 主动告警（LOW_BATT/TEMP_OVER/PRESS_OVER/SENSOR_FAULT）已废弃。
 *          节点未切至上行频点时无法主动上行，统一改为井上按需查询。
 *          废弃帧 ID 不得复用。
 */
typedef enum
{
    /* 0x0 ~ 0x3 已废弃：原 PROTO_ALARM_LOW_BATT/TEMP_OVER/PRESS_OVER/SENSOR_FAULT */
    PROTO_ALARM_LINK_FAIL   = 0x4,  /* 载荷 [node_addr(4bit)|downstream_addr(4bit)] 链路失败（断点位置） */
    PROTO_ALARM_LINK_RESTORE = 0x5, /* 载荷 [(node<<4)|downstream]：坏死的下游链路已重建 */
} proto_alarm_msg_t;


/* ============================================================================
 * 错误码 - API 返回值
 * ============================================================================ */

typedef enum
{
    PROTO_ERR_OK                = 0x00,     /* 成功 */
    PROTO_ERR_BAD_HEAD          = 0x01,     /* HEAD ≠ 0xFF */
    PROTO_ERR_BAD_TAIL          = 0x02,     /* TAIL ≠ 0x00 或未找到 */
    PROTO_ERR_BAD_CRC           = 0x03,     /* CRC16 校验失败 */
    PROTO_ERR_LEN_MISMATCH      = 0x04,     /* LEN 与解出的 PAYLOAD 字节数不匹配 */
    PROTO_ERR_BAD_ESCAPE        = 0x05,     /* 转义序列非法（ESC 后续字节不是 01/02/03）*/
    PROTO_ERR_UNKNOWN_TYPE      = 0x06,     /* TYPE 字段未知 */
    PROTO_ERR_UNKNOWN_MSG       = 0x07,     /* MSG_NUM 字段未知（TYPE 已知）*/
    PROTO_ERR_ADDR_OUT_OF_RANGE = 0x08,     /* DST/SRC 字段 > 0x0F */
    PROTO_ERR_PAYLOAD_TOO_LONG  = 0x09,     /* LEN 超过 PROTO_PAYLOAD_MAX 或解出的字节数超限 */
    PROTO_ERR_BUF_TOO_SMALL     = 0x0A,     /* 缓冲过小或入参 NULL */
    PROTO_ERR_TOO_SHORT         = 0x0B,     /* 整帧字节数 < PROTO_FRAME_MIN */
} proto_err_t;

/* ============================================================================
 * 旧 ACK/NACK 说明（协议 §6.4）
 * ============================================================================
 *
 * ACK/NACK 已随链路层重传机制一并移除：业务帧现为即发即忘。
 * 井上主机通过 QUERY_HEARTBEAT / RESPOND_HEARTBEAT 以及逐跳下游
 * 存活超时（ALARM_LINK_FAIL / LINK_RESTORE）监督端到端链路。
 */

/* ============================================================================
 * 载荷结构定义 - 温压数据
 * ============================================================================ */

/**
 * @brief   温压数据载荷（用于 QUERY 温压查询的回复）
 * 
 * @details
 * 载荷格式（共 4 字节）：
 *   [temperature_centi_c(2)] + [pressure_kpa(2)]
 * 
 * 数据单位：
 *   - temperature_centi_c: int16_t，单位 0.01°C（例如 2550 表示 25.50°C）
 *   - pressure_kpa:        uint16_t，单位 0.001 MPa（即 1 kPa）
 *                          （例如 101 表示 101 kPa = 0.101 MPa）
 * 
 * @note    小端传输（低字节在前）
 * 
 * @example
 *   温度：25.50°C     → temperature_centi_c = 2550 → [0xF6, 0x09]
 *   气压：101.325 kPa → pressure_kpa = 101 → [0x65, 0x00]
 */
typedef struct
{
    int16_t  temperature_centi_c;  /* 温度，单位 0.01°C，有符号（支持负温）*/
    uint16_t pressure_kpa;         /* 气压，单位 0.001 MPa（= 1 kPa），无符号 */
} proto_temp_press_payload_t;

/** 温压载荷字节数 */
#define PROTO_TEMP_PRESS_PAYLOAD_SIZE  (4u)

/* ============================================================================
 * 载荷结构定义 - 电池电量
 * ============================================================================ */

/**
 * @brief   电池电量载荷（用于 QUERY 电池查询的回复）
 *
 * @details
 * 载荷格式（共 1 字节）：
 *   [batt_pct(1)]
 *
 * 数据单位：
 *   - batt_pct: uint8_t，电池剩余电量百分比，范围 0 ~ 100
 *               （0 = 耗尽，100 = 满电；由井下节点按电压-放电曲线换算后上报，
 *                 不直接上报原始电压）
 *
 * @note    电量载荷统一为 [batt_pct(1)]，全链路语义一致。
 */
typedef struct
{
    uint8_t batt_pct;  /* 电池剩余电量百分比，范围 0 ~ 100 */
} proto_battery_payload_t;

/** 电池电量载荷字节数 */
#define PROTO_BATTERY_PAYLOAD_SIZE  (1u)

/* ============================================================================
 * 载荷结构定义 - 通信频对
 * ============================================================================ */

/**
 * @brief   通信频对载荷（用于 QUERY 频点查询的回复）
 *
 * @details
 * 载荷格式（共 8 字节，小端）：
 *   [up_f0(2)][up_f1(2)][dn_f0(2)][dn_f1(2)]
 *
 * 数据单位：Hz（uint16_t）。频点表 125~1025Hz 步进 50Hz，uint16 足够。
 * 命名契约与 app_freq_pair_t 一致：f0 = 低频点(bit0)，f1 = 高频点(bit1)。
 * 未锁定（APP_FREQ_NOT_LOCKED）时对应字段为 0。
 */
typedef struct
{
    uint16_t up_f0_hz;   /* 上行频对低频点（Hz）*/
    uint16_t up_f1_hz;   /* 上行频对高频点（Hz）*/
    uint16_t dn_f0_hz;   /* 下行频对低频点（Hz）*/
    uint16_t dn_f1_hz;   /* 下行频对高频点（Hz）*/
} proto_freq_payload_t;

/** 通信频对载荷字节数 */
#define PROTO_FREQ_PAYLOAD_SIZE  (8u)

/* ============================================================================
 * 载荷端到端地址（payload 首字节，方案 A）
 * ============================================================================
 *
 * 帧头 dst/src 仅服务于逐跳转发（中继每跳改写）；
 * 业务层的"真实目标 / 真实来源节点"由 payload 首字节承载，中继透传时原样保留，
 * 端到端不丢失。命令 / 数据的语义由帧类型区分：QUERY/CONTROL = 命令，RESPOND = 数据回复。
 *
 * 布局约定（payload 首 1 字节）：
 *   - 命令帧（QUERY/CONTROL）：payload[0] = 真实目标节点，0..14，其后无业务数据
 *   - 响应帧（RESPOND）      ：payload[0] = 真实来源节点，0..14，其后跟业务数据
 *
 * 兼容性约定：
 *   - 仅 QUERY/CONTROL/RESPOND 业务帧携带端到端地址；ASK 帧不携带
 *   - 旧固件/旧上位机无端到端地址字节：接收方按"无地址"回退
 *     （命令视为发往井下底节，响应的来源取帧头 src）
 */

/** 端到端目标/来源地址字节数（payload 首字节） */
#define PROTO_E2E_ADDR_SIZE  (1u)

/** 命令帧载荷大小：仅端到端目标地址 [target(1)] */
#define PROTO_CMD_PAYLOAD_SIZE  (PROTO_E2E_ADDR_SIZE)  /* 1 */

/** 响应帧载荷大小：端到端来源地址(1) + 业务数据（均 <= PROTO_PAYLOAD_MAX） */
#define PROTO_RESPOND_TEMP_PRESS_PAYLOAD_SIZE (PROTO_E2E_ADDR_SIZE + PROTO_TEMP_PRESS_PAYLOAD_SIZE) /* 5 */
#define PROTO_RESPOND_BATTERY_PAYLOAD_SIZE    (PROTO_E2E_ADDR_SIZE + PROTO_BATTERY_PAYLOAD_SIZE)    /* 2 */
#define PROTO_RESPOND_FREQ_PAYLOAD_SIZE       (PROTO_E2E_ADDR_SIZE + PROTO_FREQ_PAYLOAD_SIZE)       /* 9 */

/** 心跳响应载荷大小：仅端到端来源地址 */
#define PROTO_RESPOND_HEARTBEAT_PAYLOAD_SIZE  (PROTO_E2E_ADDR_SIZE)                                 /* 1 */

/** 心跳逐跳存活回复载荷大小：仅端到端来源地址（回复节点自身） */
#define PROTO_RESPOND_HEARTBEAT_ALIVE_PAYLOAD_SIZE (PROTO_E2E_ADDR_SIZE)                            /* 1 */

/** 链路故障告警载荷大小：1 字节打包 (node_addr<<4)|downstream_addr */
#define PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE    (1u)

/** 链路恢复告警载荷大小：1 字节打包 (node_addr<<4)|downstream_addr */
#define PROTO_ALARM_LINK_RESTORE_PAYLOAD_SIZE (1u)

/* ============================================================================
 * 帧对象结构定义
 * ============================================================================ */

/**
 * @brief 地址对（解码/编码前的人类可读形式）
 */
typedef struct
{
    uint8_t dst;       /* 目的地址 0..15（见 bsw_node_id.h） */
    uint8_t src;       /* 源地址   0..15 */
} proto_addr_t;

/**
 * @brief 类型/子类型对
 */
typedef struct
{
    proto_type_t type;     /* 大类（QUERY、CONTROL、ASK、RESPOND、ALARM） */
    uint8_t      msg_num;  /* 子类型 0..15，对应 proto_*_msg_t 枚举 */
} proto_type_info_t;

/**
 * @brief 完整帧对象（解码后）
 */
typedef struct
{
    proto_addr_t      addr;                       /* 地址对（DST、SRC） */
    proto_type_info_t type_info;                  /* 类型对（TYPE、MSG_NUM） */
    uint8_t           payload_len;                /* 载荷长度 0..PROTO_PAYLOAD_MAX */
    uint8_t           payload[PROTO_PAYLOAD_MAX]; /* 载荷数据 */
} proto_frame_t;

/* ============================================================================
 * 地址/类型编解码函数
 * ============================================================================ */

/**
 * @brief   把 DST/SRC 4 位对打包到 1 字节
 * @param   a  地址对指针
 * @return  打包后的字节 (dst << 4) | (src & 0x0F)
 */
uint8_t proto_addr_pack(const proto_addr_t *a);

/**
 * @brief   从 1 字节 ADDR 解码出 DST/SRC
 * @param   packed  打包的 ADDR 字节
 * @param   a       输出地址对指针
 */
void proto_addr_unpack(uint8_t packed, proto_addr_t *a);

/**
 * @brief   把 TYPE/MSG_NUM 4 位对打包到 1 字节
 * @param   t  类型对指针
 * @return  打包后的字节 ((uint8_t)type << 4) | (msg_num & 0x0F)
 */
uint8_t proto_type_info_pack(const proto_type_info_t *t);

/**
 * @brief   从 1 字节 TYPE_INFO 解码出 TYPE 和 MSG_NUM
 * @param   packed  打包的 TYPE_INFO 字节
 * @param   t       输出类型对指针
 */
void proto_type_info_unpack(uint8_t packed, proto_type_info_t *t);

/* ============================================================================
 * CRC-16/CCITT-FALSE 校验
 * ============================================================================ */

/**
 * @brief   计算 CRC-16/CCITT-FALSE
 * @param   data  输入数据
 * @param   len   字节数
 * @return  16 位校验值（按位计算版本，0 ROM 开销）
 * 
 * @note    嵌入式友好：~8× CPU 换 0 ROM（井下节点 Flash 紧张）。
 *          若实测瓶颈可换查表（512 B ROM 表）。
 */
uint16_t proto_crc_calc(const uint8_t *data, uint32_t len);

/* ============================================================================
 * 帧打包/解包/校验函数
 * ============================================================================ */

/**
 * @brief   把 frame 编码为带 HEAD/TAIL/转义/CRC16 的线缆字节流
 *
 * @param[out] buf        输出缓冲（≥ PROTO_FRAME_MAX）
 * @param      buf_size   缓冲容量
 * @param[in]  frame      待编码帧（payload_len ≤ PROTO_PAYLOAD_MAX）
 * @param[out] out_len    实际写入字节数
 *
 * @retval PROTO_ERR_OK                     成功
 * @retval PROTO_ERR_BUF_TOO_SMALL          缓冲过小
 * @retval PROTO_ERR_PAYLOAD_TOO_LONG       载荷超长
 * @retval PROTO_ERR_ADDR_OUT_OF_RANGE      地址越界
 */
proto_err_t proto_frame_pack(uint8_t *buf, uint32_t buf_size,
                             const proto_frame_t *frame,
                             uint32_t *out_len);

/**
 * @brief   从线缆字节流解码出 frame（自动去 HEAD/TAIL/转义/校验 CRC16）
 *
 * @param[in]  buf      输入字节流
 * @param      buf_len  字节数（≥ PROTO_FRAME_MIN）
 * @param[out] frame    解码结果
 *
 * @retval PROTO_ERR_OK                     成功
 * @retval PROTO_ERR_BAD_HEAD               HEAD ≠ 0xFF
 * @retval PROTO_ERR_BAD_TAIL               TAIL ≠ 0x00 或未找到
 * @retval PROTO_ERR_BAD_CRC                CRC16 校验失败
 * @retval PROTO_ERR_LEN_MISMATCH           LEN 与解出的 PAYLOAD 字节数不匹配
 * @retval PROTO_ERR_BAD_ESCAPE             转义序列非法
 * @retval PROTO_ERR_PAYLOAD_TOO_LONG       载荷超长
 * @retval PROTO_ERR_TOO_SHORT              整帧字节数 < PROTO_FRAME_MIN
 * @retval PROTO_ERR_BUF_TOO_SMALL          缓冲过小或入参 NULL
 */
proto_err_t proto_frame_unpack(const uint8_t *buf, uint32_t buf_len,
                               proto_frame_t *frame);

/**
 * @brief   轻量校验（不填 frame，只检查 HEAD/TAIL/TYPE/LEN 合法性）
 * @param   buf      输入字节流
 * @param   buf_len  字节数
 * @return  proto_err_t 校验结果
 * 
 * @note    完整 CRC 校验交给 proto_frame_unpack，本函数适合"先看头再说"的场景
 */
proto_err_t proto_frame_validate(const uint8_t *buf, uint32_t buf_len);

/* ============================================================================
 * 便利宏
 * ============================================================================ */

/** 判断某 TYPE 是否已知 */
#define PROTO_TYPE_IS_VALID(t) \
    ((t) == PROTO_TYPE_QUERY  || (t) == PROTO_TYPE_CONTROL || \
     (t) == PROTO_TYPE_ASK    || (t) == PROTO_TYPE_RESPOND || \
     (t) == PROTO_TYPE_ALARM)

/** 判断某地址 4 位值是否合法 */
#define PROTO_ADDR_IS_VALID(a)  ((a) <= PROTO_ADDR_NIBBLE_MASK)

/** 按已知 TYPE 校验 MSG_NUM 是否在该 TYPE 的子表内（不做强类型检查，仅范围） */
#define PROTO_MSG_NUM_IN_RANGE(m)  ((m) <= 0x0Fu)

/* ============================================================================
 * 接收侧状态机（Bit 流 → 帧对象）
 * ============================================================================ */

/**
 * @brief   接收状态
 */
typedef enum
{
    PROTO_RX_IDLE,          /* 空闲，等待数据 */
    PROTO_RX_SYNCING,       /* 逐 bit 同步中：搜索帧头并接收帧体 */
    PROTO_RX_DONE,          /* 接收完成，帧可取 */
    PROTO_RX_ERROR,         /* 接收错误（CRC 失败等） */
} proto_rx_state_t;

/**
 * @brief   接收通道数量（上行 / 下行各一条独立帧拼装流水线）
 * @note    通道号语义由应用层约定（如 0=下行、1=上行），协议层仅按号独立维护状态。
 */
#define PROTO_RX_CHANNEL_COUNT  (2u)

/**
 * @brief   初始化接收状态机
 * @param   channel    接收通道号（0 或 1，见 PROTO_RX_CHANNEL_COUNT）
 * @param   local_addr 本机地址（用于早期地址过滤）
 * @return  PROTO_ERR_OK
 * 
 * @note    接收条件：
 *            1. 目的地址 == local_addr（单播）
 *            2. 目的地址 == 0xF（广播）且 上级或下级地址未知
 *          通过 bsw_node_id_set_upstream/downstream() 设置邻居地址后，
 *          当上下级地址都已知时，将拒绝接收广播帧，避免干扰其他链路。
 */
proto_err_t proto_rx_init(uint8_t channel, uint8_t local_addr);

/**
 * @brief   喂入单个 bit（位级帧同步状态机入口）
 * @param   channel  接收通道号（0 或 1）
 * @param   bit      单个 bit（0 或 1）
 *
 * @note    位级状态机（MSB first，与调制器发送一致）：
 *          - 逐 bit 搜索 8 个连续 1（0xFF 帧头），错位时自动重新搜索
 *          - 帧头锁定后按 ADDR → TYPE_INFO → LEN → PAYLOAD → CRC16 → TAIL 依次累积
 *          - ADDR/TYPE_INFO/LEN 边收边早期过滤，不匹配即弃帧重新搜头
 *          - PAYLOAD/CRC16 走转义（ESC + marker），TAIL 为裸 0x00
 *          - 收齐后校验 CRC16：成功 → PROTO_RX_DONE，失败 → PROTO_RX_ERROR
 */
void proto_rx_feed_bit(uint8_t channel, uint8_t bit);

/**
 * @brief   批量喂入 bit 流（内部逐 bit 调用 proto_rx_feed_bit）
 * @param   channel    接收通道号（0 或 1）
 * @param   bit_buf    bit 缓冲（每个元素存 0 或 1，bit_buf[i] 为第 i 个 bit）
 * @param   bit_count  bit 数（无需 8 的倍数）
 * @return  proto_err_t PROTO_ERR_OK 表示已处理；帧状态见 proto_rx_get_state()
 */
proto_err_t proto_rx_feed_bits(uint8_t channel, const uint8_t *bit_buf, uint16_t bit_count);

/**
 * @brief   获取接收状态
 * @param   channel  接收通道号（0 或 1）
 * @return  proto_rx_state_t 当前状态
 */
proto_rx_state_t proto_rx_get_state(uint8_t channel);

/**
 * @brief   取出解析好的帧（仅 PROTO_RX_DONE 状态有效）
 * @param   channel  接收通道号（0 或 1）
 * @param[out] out   输出帧对象
 * @return  proto_err_t 取出结果
 * 
 * @note    调用后状态机自动回到 IDLE
 */
proto_err_t proto_rx_take_frame(uint8_t channel, proto_frame_t *out);

/**
 * @brief   取 CRC 失败帧的来源地址（仅 PROTO_RX_ERROR 状态有效）
 * @param   channel  接收通道号（0 或 1）
 * @param[out] p_src 输出：失败帧的 SRC 地址（4 bit）
 * @return  proto_err_t 取址结果
 *
 * @note    尽力而为：帧本身 CRC 失败，SRC 字段也可能被噪声打坏；
 *          调用后状态自动回到 IDLE
 */
proto_err_t proto_rx_take_failed_src(uint8_t channel, uint8_t *p_src);

/**
 * @brief   获取最后一次接收错误码（仅 PROTO_RX_ERROR 状态有效）
 * @param   channel  接收通道号（0 或 1）
 * @return  proto_err_t 错误码
 */
proto_err_t proto_rx_get_last_error(uint8_t channel);

#ifdef __cplusplus
}
#endif

#endif /* BSW_PROTO_H */
