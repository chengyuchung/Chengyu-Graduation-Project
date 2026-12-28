/**
 * @file    bsw_batt_storage.h
 * @brief   电池已消耗电量 Flash 存储模块（库仑计掉电/复位恢复）
 *
 * 功能：
 * - 将库仑计累计的已消耗电荷 (mAh) 保存到 Flash，供井下中途复位
 *   （看门狗 / 欠压）后恢复 SOC，避免复位即回 100% 的假电量
 * - 使用 Bank2 页 254（0x080FF000），与频对配置页（页 255）物理隔离，
 *   不改动 V5 频对记录格式，已部署节点配置不受影响
 * - 记录格式与 bsw_freq_storage V5 同构：magic + CRC16 + 独立最后提交字，
 *   拒绝半条记录
 *
 * 存储格式（24 字节，8 字节对齐）：
 *   [0-3]   : 魔术字 "BAT1"
 *   [4-7]   : 已消耗电荷 consumed_mah（uint32_t，小端序）
 *   [8-9]   : 前 16 字节的 CRC-16/CCITT-FALSE（计算时本字段置 0）
 *   [10-11] : 保留，写 0
 *   [12-15] : 完整记录长度，固定 24
 *   [16-23] : 独立提交字，只有前 16 字节写后读回一致才最后写入
 *
 * @note  本模块无自身状态、无 init：擦写互斥复用 bsw_freq_storage 的
 *        Flash 互斥锁（HAL Flash 操作全局不可重入，两页共用一把锁）。
 *        前置条件：bsw_freq_storage_init() 已创建互斥量。
 *        save/load 均不自锁，调用方须先 bsw_freq_storage_lock() 持锁、
 *        完成后 unlock()。
 *
 * @dependency  bsw_freq_storage（Flash 互斥锁）/ mcal 层之上的 HAL Flash
 */

#ifndef BSW_BATT_STORAGE_H
#define BSW_BATT_STORAGE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
 * @brief 保存已消耗电荷到 Flash
 * @param consumed_mah 已消耗电荷（mAh）
 * @return 0 成功，-1 失败
 *
 * @note 整页擦写 ~20ms，不要在时间敏感路径调用；调用方须持
 *       bsw_freq_storage_lock()。失败由 APP 层限频日志并在下一个
 *       步进重试，不影响当前 RAM 中的 SOC 继续积分。
 */
int32_t bsw_batt_storage_save(uint32_t consumed_mah);

/**
 * @brief 从 Flash 加载已消耗电荷
 * @param[out] consumed_mah 已消耗电荷（mAh）；无效时输出 0
 * @return 0 成功，-1 失败（未写入过 / 数据损坏 / 半记录）
 *
 * @note 调用方须持 bsw_freq_storage_lock()（与并发擦写互斥）。
 *       失败时 APP 层按电压估算初值兜底。
 */
int32_t bsw_batt_storage_load(uint32_t *consumed_mah);

#ifdef __cplusplus
}
#endif

#endif /* BSW_BATT_STORAGE_H */
