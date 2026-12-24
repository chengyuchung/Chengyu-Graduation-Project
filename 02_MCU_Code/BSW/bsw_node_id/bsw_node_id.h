/**
 * @file    bsw_node_id.h
 * @brief   节点设备地址模块 - BSW 层
 *
 * 8 位地址字段（DST/SRC 各 1 字节），可用单播值域 0x00~0x7F：帧头位同步要求
 * DST 最高位恒 0，故地址必须 <0x80；0xFF 留作 UNKNOWN/INVALID 哨兵。
 * 地址分配（井下次序 ground → underground，整链共 50 节点）：
 *   0x00         井上主机
 *   0x01~0x30    中继 1 ~ 中继 48
 *   0x31         井下底节（= 最大单播地址 49）
 *   0x7F         广播地址（用于握手阶段，目的地址未知时）
 *
 * 应答槽时序（用户描述协议）：
 *   槽间距 = 5 × 能量窗（mcal_syscfg 推导，当前 500 ms）
 *   本节点槽起点 = my_id × 槽间距
 *
 * 本机地址：默认取 LOCAL_ADDRESS，上电时优先从 Flash 恢复（串口 id 命令设置）。
 */

#ifndef BSW_NODE_ID_H
#define BSW_NODE_ID_H

#include <stdint.h>
#include <stdbool.h>
#include "mcal_syscfg.h"   /* 比特周期（应答槽间距推导基准） */

#ifdef __cplusplus
extern "C" {
#endif

/* ========== 地址分配表（ground → underground，整链 50 节点） ========== */

#define BSW_NODE_ADDR_GROUND          0x00u  /* 井上主机     */
#define BSW_NODE_ADDR_RELAY_1         0x01u  /* 首跳中继（中继地址范围 0x01~0x30） */
#define BSW_NODE_ADDR_UNDERGROUND     0x31u  /* 井下底节 = 最大单播地址（49） */
#define BSW_NODE_ADDR_BROADCAST       0x7Fu  /* 广播地址（握手阶段，<0x80 且避开 0xFF 哨兵） */

#define BSW_NODE_ID_BITS         8u   /* 线缆 DST/SRC 字段位宽（各 1 字节）；可用值域 0x00~0x7F */
#define BSW_NODE_ID_ADDR_MAX     (BSW_NODE_ADDR_UNDERGROUND)   /* 最大合法单播地址 49（与位宽解耦） */
#define BSW_NODE_ID_INVALID      0xFFu

/* ========== 本机地址默认值（build 时改这一行） ==========
 * 上电时 app_main 会先尝试从 Flash 恢复本机地址（串口 id 命令已保存），
 * 恢复失败才回退到此默认值。 */
#define LOCAL_ADDRESS    BSW_NODE_ADDR_UNDERGROUND

/* ========== 邻居节点地址常量 ========== */

/** 邻居地址未知时的哨兵值 */
#define BSW_NODE_ADDR_UNKNOWN    0xFFu

/* ========== 应答槽时序常量 ========== */

/** 槽间距（ms）= 5×能量窗（当前 500ms）：本节点槽起点 = my_id × BSW_NODE_REPLY_STEP_MS
 *  与比特周期解耦。原 3×（300ms）恰等于最坏退让检测延迟（填窗100+确认200），
 *  零余量：各节点锚点（本地首次命中+会话时长）存在检测相位差，相邻槽位即相撞。
 *  5× 留出 200ms 相位余量（覆盖检测节拍门控 200ms 相位差），配合槽点发前监听兜底。 */
#define BSW_NODE_REPLY_STEP_MS   (5U * MCAL_SYS_CFG_ENERGY_WINDOW_MS)

/* ========== API ========== */

void bsw_node_id_init(uint8_t hard_id);
uint8_t bsw_node_id_get(void);

/** @brief 本机地址是否为合法单播 0..49；非法/未初始化时禁止任何握手回应。 */
bool bsw_node_id_is_valid(void);

/**
 * @brief   设置上级节点地址（向井上方向，ground 方向）
 * @param   addr  上级地址（0~49），或 BSW_NODE_ADDR_UNKNOWN 表示清除
 */
void bsw_node_id_set_upstream(uint8_t addr);

/**
 * @brief   获取上级节点地址
 * @return  上级地址，BSW_NODE_ADDR_UNKNOWN 表示未知
 */
uint8_t bsw_node_id_get_upstream(void);

/**
 * @brief   设置下级节点地址（向井下方向，underground 方向）
 * @param   addr  下级地址（0~49），或 BSW_NODE_ADDR_UNKNOWN 表示清除
 */
void bsw_node_id_set_downstream(uint8_t addr);

/**
 * @brief   获取下级节点地址
 * @return  下级地址，BSW_NODE_ADDR_UNKNOWN 表示未知
 */
uint8_t bsw_node_id_get_downstream(void);

/**
 * @brief   上级地址是否已学到（来自 ACK / FREQ_PAIR 回复帧的 SRC 字段）
 * @return  true = 已知，false = 仍为 BSW_NODE_ADDR_UNKNOWN
 */
bool bsw_node_id_has_upstream(void);

/**
 * @brief   下级地址是否已学到（来自 ACK / FREQ_PAIR 回复帧的 SRC 字段）
 * @return  true = 已知，false = 仍为 BSW_NODE_ADDR_UNKNOWN
 */
bool bsw_node_id_has_downstream(void);

/**
 * @brief   判断当前是否可以接收广播地址的帧
 * @return  true = 可以接收广播（上级或下级地址未知）
 *          false = 不接收广播（上下级地址都已知）
 */
bool bsw_node_id_can_accept_broadcast(void);

/** 槽点未初始化时的哨兵值（表示"永不轮到"）*/
#define BSW_NODE_ID_SLOT_INVALID    0xFFFFFFFFUL

/**
 * @brief   取本节点槽起点（相对扫频结束时刻的延迟，单位 ms）
 * @return  LOCAL_ADDRESS × BSW_NODE_REPLY_STEP_MS
 * @note    未 init 时返回 BSW_NODE_ID_SLOT_INVALID（哨兵：永不轮到）
 */
uint32_t bsw_node_id_get_reply_delay_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* BSW_NODE_ID_H */
