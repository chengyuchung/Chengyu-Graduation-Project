/**
 * @file    bsw_freq_storage.h
 * @brief   链路配置 Flash 存储模块（频对 + 上下级节点地址）
 *
 * 功能：
 * - 将锁定的上行 + 下行频对保存到 Flash，用于掉电恢复
 * - 将握手学到的上级 / 下级节点地址一并保存，上电后免重新握手
 * - 使用 STM32L4 的最后一页 Flash 作为存储区域
 * - V5 使用完整记录 CRC16、独立最后提交字和写后读回校验，拒绝半条记录
 *
 * 存储格式（32 字节，8 字节对齐）：
 *   [0-3]   : V5 魔术字 "FRQ5"
 *   [4-11]  : 上行/下行频对（uint16_t，0.1Hz 单位，小端序）
 *   [12]    : 配置版本号，当前为 5
 *   [13-15] : 上级、下级、本机地址
 *   [16-19] : 完整记录长度，固定 32
 *   [20-21] : 前 24 字节的 CRC-16/CCITT-FALSE（计算时本字段置 0）
 *   [22-23] : 保留，写 0
 *   [24-31] : 独立提交字，只有前 24 字节写后读回一致才最后写入
 *
 * 加载必须先通过 magic、版本、长度、提交字和 CRC 整记录校验，再恢复业务字段。
 * 旧 16 字节格式没有 CRC/commit，无法追溯证明是否完整，因此 V5 不直接采信旧记录；
 * 升级后需重新扫频/配置。单页擦除开始后的掉电按“明确无配置”处理，不承诺旧记录回滚。
 *
 * 本机地址与频点分开提供读写入口，是因为首次配置地址时频点可能尚未锁定；
 * 但两条加载路径共用同一套 V5 整记录完整性校验。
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
 * - 失败由 APP 层登记 RAM_ONLY 并执行有界重试，不影响当前 RAM 配置继续通信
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
