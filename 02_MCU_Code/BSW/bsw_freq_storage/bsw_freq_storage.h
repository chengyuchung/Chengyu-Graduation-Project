/**
 * @file    bsw_freq_storage.h
 * @brief   链路配置 Flash 存储模块（频对 + 上下级节点地址）
 *
 * 功能：
 * - 将锁定的上行 + 下行频对保存到 Flash，用于掉电恢复
 * - 将握手学到的上级 / 下级节点地址一并保存，上电后免重新握手
 * - 使用 STM32L4 的最后一页 Flash 作为存储区域
 * - 提供简单的魔术字校验，防止读取未初始化数据
 *
 * 存储格式（16 字节，8 字节对齐）：
 *   [0-3]   : 魔术字 0x46525151 ("FRQQ")
 *   [4-5]   : 上行 f0_dhz (uint16_t, 0.1Hz 单位, 小端序)
 *   [6-7]   : 上行 f1_dhz (uint16_t, 0.1Hz 单位, 小端序)
 *   [8-9]   : 下行 f0_dhz (uint16_t, 0.1Hz 单位, 小端序)
 *   [10-11] : 下行 f1_dhz (uint16_t, 0.1Hz 单位, 小端序)
 *   [12]    : 配置版本号（0 = 旧固件仅频点，1 = 含上下级地址，2 = 含本机地址，
 *             3 = 频点改 0.1Hz 单位，旧版 Hz 频点作废，4 = 地址扩位 8 位/50 节点）
 *   [13]    : 上级节点地址（0x0~0x31 有效，其余按未知处理）
 *   [14]    : 下级节点地址（0x0~0x31 有效，其余按未知处理）
 *   [15]    : 本机地址（0x1~0x31 有效；0、>0x31 及版本 <4 时判无效）
 *
 * 为什么用版本号而不是升魔术字：
 *   旧固件把 [12-15] 整块写 0，魔术字仍是 "FRQQ"。若改魔术字，现场已保存的
 *   频点会整体校验失败、必须全部重新扫频。用版本号则各类数据按各自门禁版本
 *   独立恢复：频点自版本 3（0.1Hz 单位）保留；地址自版本 4（8 位扩位）恢复，
 *   旧 4 位时代地址（版本 <4）作废重新握手学习。V3 起旧版（Hz 单位）频点作废。
 *
 * 为什么地址不能拿 0 当"未知"：
 *   BSW_NODE_ADDR_GROUND == 0x0 是合法地址（井上主机），且 Flash 擦除后是
 *   0xFF、旧固件写的是 0x00，三种取值含义完全不同，必须靠版本号区分。
 *
 * 为什么本机地址不放"频点门禁"里一起掉电：
 *   频点落盘有"何时保存"的业务门禁（上下行完整度），而本机地址是出厂/现场
 *   一次性配置，与频点是否锁定无关，必须独立读写，否则首次上电（频点未锁定）
 *   永远存不进本机地址。
 */

#ifndef BSW_FREQ_STORAGE_H
#define BSW_FREQ_STORAGE_H

#include <stdint.h>
#include "bsw_node_id.h"   /* BSW_NODE_ADDR_UNKNOWN / BROADCAST 哨兵常量 */

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化频点存储模块
 *
 * 必须在使用 save/load 之前调用一次
 */
void bsw_freq_storage_init(void);

/**
 * @brief 获取 Flash 配置页互斥锁（阻塞直到获得）
 * @details 与 bsw_freq_storage_unlock 配对。凡涉及 Flash 擦写或"读回+写回"
 *          复合操作，调用方须持锁，防止 Cmd/Fsm 并发擦写冲突与丢失更新。
 *          互斥量非重入，同一任务不可嵌套加锁。
 */
void bsw_freq_storage_lock(void);

/**
 * @brief 释放 Flash 配置页互斥锁
 */
void bsw_freq_storage_unlock(void);

/**
 * @brief 保存上行 + 下行频对与上下级节点地址到 Flash
 *
 * @param uplink_f0_dhz    上行频点 0 (0.1Hz 单位)
 * @param uplink_f1_dhz    上行频点 1 (0.1Hz 单位)
 * @param downlink_f0_dhz  下行频点 0 (0.1Hz 单位)
 * @param downlink_f1_dhz  下行频点 1 (0.1Hz 单位)
 * @param upstream_addr   上级节点地址（未学到时传 BSW_NODE_ADDR_UNKNOWN）
 * @param downstream_addr 下级节点地址（未学到时传 BSW_NODE_ADDR_UNKNOWN）
 * @param local_addr      本机地址（1~49；按传入值原样写入，无 INVALID 特殊处理——
 *                        调用方须先读回现有值再传入，避免误清本机地址）
 * @return 0 成功，-1 失败
 *
 * 注意：
 * - Flash 擦除/写入较慢（~20ms），不要在时间敏感路径调用
 * - 失败不影响系统运行，只是下次掉电无法快速恢复
 * - 本函数不自锁：调用方须先 bsw_freq_storage_lock() 持锁、完成后 unlock()，
 *   以保证跨任务擦写互斥；"读回+写回"复合操作须整体在同一把锁内完成
 */
int32_t bsw_freq_storage_save_all(uint16_t uplink_f0_dhz,
                                  uint16_t uplink_f1_dhz,
                                  uint16_t downlink_f0_dhz,
                                  uint16_t downlink_f1_dhz,
                                  uint8_t upstream_addr,
                                  uint8_t downstream_addr,
                                  uint8_t local_addr);

/**
 * @brief 从 Flash 加载上行 + 下行频对与上下级节点地址
 *
 * @param[out] uplink_f0_dhz    上行频点 0 (0.1Hz 单位)（无效时输出 0）
 * @param[out] uplink_f1_dhz    上行频点 1 (0.1Hz 单位)（无效时输出 0）
 * @param[out] downlink_f0_dhz  下行频点 0 (0.1Hz 单位)（无效时输出 0）
 * @param[out] downlink_f1_dhz  下行频点 1 (0.1Hz 单位)（无效时输出 0）
 * @param[out] upstream_addr   上级节点地址（无效或旧版数据时输出 BSW_NODE_ADDR_UNKNOWN）
 * @param[out] downstream_addr 下级节点地址（无效或旧版数据时输出 BSW_NODE_ADDR_UNKNOWN）
 * @param[out] local_addr      本机地址（无效或旧版数据时输出 BSW_NODE_ID_INVALID）
 * @return 0 成功，-1 失败（Flash 未初始化或数据损坏）
 *
 * @note   失败时频点输出 0、地址输出 BSW_NODE_ADDR_UNKNOWN、本机地址输出
 *         BSW_NODE_ID_INVALID，便于调用方统一判定"无效"而无需额外维护标志位
 * @note   频点与地址各自独立校验：V3 起旧版（Hz 单位，版本号 <3）频点作废
 *         输出 0；地址自版本 4（8 位扩位）恢复，低于版本 4 的旧 4 位地址
 *         分别退化为未知 / BSW_NODE_ID_INVALID，需重新握手学习
 */
int32_t bsw_freq_storage_load_all(uint16_t *uplink_f0_dhz,
                                  uint16_t *uplink_f1_dhz,
                                  uint16_t *downlink_f0_dhz,
                                  uint16_t *downlink_f1_dhz,
                                  uint8_t *upstream_addr,
                                  uint8_t *downstream_addr,
                                  uint8_t *local_addr);

/**
 * @brief 清除 Flash 中的频点配置
 *
 * @return 0 成功，-1 失败
 *
 * 用于测试或重置场景
 */
int32_t bsw_freq_storage_clear(void);

/**
 * @brief 独立保存本机地址到 Flash（不依赖频点是否锁定）
 *
 * @param local_addr 本机地址（1~49）
 * @return 0 成功，-1 失败
 *
 * @details
 * 读取当前页内的频点 + 邻居地址（无效则以 0 / UNKNOWN 占位），
 * 保持其不变，仅更新本机地址字段后整页擦写。与 bsw_freq_storage_save_all
 * 的唯一区别是：本函数不需要调用方提供频点，适合"首次上电 / 频点尚未锁定"
 * 时现场配置本机地址。
 */
int32_t bsw_freq_storage_save_local_addr(uint8_t local_addr);

/**
 * @brief 读取 Flash 中的本机地址
 *
 * @param[out] local_addr 本机地址（1~49）；无效时输出 BSW_NODE_ID_INVALID
 * @return 0 成功，-1 失败（Flash 未初始化或数据损坏/未配置）
 */
int32_t bsw_freq_storage_load_local_addr(uint8_t *local_addr);

#ifdef __cplusplus
}
#endif

#endif /* BSW_FREQ_STORAGE_H */
