/**
 * @file    bsw_batt_storage.c
 * @brief   电池已消耗电量 Flash 存储模块实现
 *
 * 记录完整性协议与 bsw_freq_storage V5 同构：
 *   前 16 字节（含 CRC）先写并读回验证，最后 8 字节提交字单独写入；
 *   任何中途掉电都不能通过加载校验。加载必须通过 magic、记录长度、
 *   提交字和 CRC 整记录校验才输出 consumed_mah。
 *
 * 擦写互斥复用 bsw_freq_storage 的 Flash 互斥锁：HAL Flash 操作全局
 * 不可重入，页 254（本模块）与页 255（频对配置）共用一把锁，防止
 * Sensor 任务电量落盘与 Cmd/Fsm 任务频对落盘并发擦写冲突。
 */

#include "bsw_batt_storage.h"
#include "bsw_log.h"
#include "stm32l4xx_hal.h"
#include <string.h>
#include <stddef.h>

/* ========== Flash 存储配置 ==========
 * Bank2 页 254（全局页号 510），地址 0x080FF000，紧邻频对配置页（页 255）
 * 之前一页，远离代码区。HAL 擦除按 Bank 内页号寻址，Page 传 254。 */
#define BATT_STORAGE_PAGE_SIZE      2048U
#define BATT_STORAGE_BANK_PAGE_NUM  254U
#define BATT_STORAGE_ADDR           (0x08080000U + BATT_STORAGE_BANK_PAGE_NUM * BATT_STORAGE_PAGE_SIZE)

/* 地址一致性：Bank2 基址 + Bank 内页号×页大小 必须等于存储区地址（编译期检查） */
typedef char batt_storage_addr_check[
    (BATT_STORAGE_ADDR == 0x080FF000U) ? 1 : -1];

/* 魔术字 "BAT1" 与独立提交字 "BAT1CMT1" 均使用非 0、非擦除态的固定值。 */
#define BATT_MAGIC                  0x31544142U
#define BATT_COMMIT_TAG             0x31544D4331544142ULL

#define BATT_RECORD_SIZE            24U
#define BATT_COMMIT_OFFSET          16U
#define BATT_FLASH_DOUBLEWORD_SIZE  8U

typedef struct {
    uint32_t magic;         /* [0-3]   魔术字 "BAT1" */
    uint32_t consumed_mah;  /* [4-7]   已消耗电荷 mAh */
    uint16_t crc16;         /* [8-9]   前 16 字节 CRC16，计算时本字段置 0 */
    uint16_t reserved;      /* [10-11] 保留，写 0 */
    uint32_t record_size;   /* [12-15] 完整记录字节数，固定 24 */
    uint64_t commit_tag;    /* [16-23] 独立最后提交字 */
} batt_record_t;

typedef char batt_record_size_check[(sizeof(batt_record_t) == BATT_RECORD_SIZE) ? 1 : -1];
typedef char batt_record_commit_check[
    (offsetof(batt_record_t, commit_tag) == BATT_COMMIT_OFFSET) ? 1 : -1];

/* CRC-16/CCITT-FALSE，覆盖提交字之前的 16 字节，crc16 字段按 0 计算。 */
static uint16_t _calculate_crc16(const batt_record_t *p_rec)
{
    batt_record_t normalized;
    memcpy(&normalized, p_rec, sizeof(normalized));
    normalized.crc16 = 0U;

    const uint8_t *p_data = (const uint8_t *)&normalized;
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0U; i < BATT_COMMIT_OFFSET; ++i)
    {
        crc ^= (uint16_t)((uint16_t)p_data[i] << 8);
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* 只有 magic、记录长度、提交字和 CRC 全部有效才输出整记录。 */
static int32_t _read_valid_record(batt_record_t *p_out)
{
    batt_record_t rec;
    memcpy(&rec, (const void *)BATT_STORAGE_ADDR, sizeof(rec));

    if (rec.magic != BATT_MAGIC)
    {
        if (rec.magic != 0xFFFFFFFFU)
        {
            bsw_log("[BATT_ST] load: corrupt magic=0x%08lX\r\n",
                    (unsigned long)rec.magic);
        }
        return -1;
    }

    if (rec.record_size != BATT_RECORD_SIZE
        || rec.commit_tag != BATT_COMMIT_TAG)
    {
        bsw_log("[BATT_ST] load: uncommitted record\r\n");
        return -1;
    }

    if (rec.crc16 != _calculate_crc16(&rec))
    {
        bsw_log("[BATT_ST] load: CRC mismatch, record discarded\r\n");
        return -1;
    }

    *p_out = rec;
    return 0;
}

static int32_t _erase_batt_page(void)
{
    FLASH_EraseInitTypeDef erase_init;
    uint32_t page_error = 0;

    erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_init.Banks     = FLASH_BANK_2;
    erase_init.Page      = BATT_STORAGE_BANK_PAGE_NUM;
    erase_init.NbPages   = 1;

    if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK)
    {
        return -1;
    }
    return (page_error != 0xFFFFFFFFU) ? -1 : 0;
}

static int32_t _write_doubleword(uint32_t addr, uint64_t data)
{
    return (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr, data) == HAL_OK) ? 0 : -1;
}

/* ========== 公共函数（均不自锁，调用方须持 bsw_freq_storage_lock） ========== */

int32_t bsw_batt_storage_save(uint32_t consumed_mah)
{
    batt_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic        = BATT_MAGIC;
    rec.consumed_mah = consumed_mah;
    rec.record_size  = BATT_RECORD_SIZE;
    rec.crc16        = _calculate_crc16(&rec);
    rec.commit_tag   = BATT_COMMIT_TAG;

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        bsw_log("[BATT_ST] save failed: unlock err\r\n");
        return -1;
    }

    int32_t ret = -1;
    if (_erase_batt_page() != 0)
    {
        bsw_log("[BATT_ST] save failed: erase page err\r\n");
        goto done;
    }

    /* 先写前 16 字节；提交字保持擦除态，任何中途掉电都不能通过加载校验。 */
    for (uint32_t offset = 0U; offset < BATT_COMMIT_OFFSET;
         offset += BATT_FLASH_DOUBLEWORD_SIZE)
    {
        uint64_t data;
        memcpy(&data, ((const uint8_t *)&rec) + offset, sizeof(data));
        if (_write_doubleword(BATT_STORAGE_ADDR + offset, data) != 0)
        {
            bsw_log("[BATT_ST] save failed: payload offset=%lu\r\n",
                    (unsigned long)offset);
            goto done;
        }
    }

    uint64_t erased_commit;
    memcpy(&erased_commit,
           (const void *)(BATT_STORAGE_ADDR + BATT_COMMIT_OFFSET),
           sizeof(erased_commit));
    if (erased_commit != 0xFFFFFFFFFFFFFFFFULL
        || memcmp((const void *)BATT_STORAGE_ADDR, &rec, BATT_COMMIT_OFFSET) != 0)
    {
        bsw_log("[BATT_ST] save failed: payload verify err\r\n");
        goto done;
    }

    /* 唯一的原子提交点：此前所有内容和 CRC 均已读回一致。 */
    if (_write_doubleword(BATT_STORAGE_ADDR + BATT_COMMIT_OFFSET,
                          rec.commit_tag) != 0)
    {
        bsw_log("[BATT_ST] save failed: commit err\r\n");
        goto done;
    }

    batt_record_t verify;
    if (_read_valid_record(&verify) != 0
        || memcmp(&verify, &rec, sizeof(rec)) != 0)
    {
        bsw_log("[BATT_ST] save failed: final verify err\r\n");
        goto done;
    }

    ret = 0;

done:
    HAL_FLASH_Lock();
    return ret;
}

int32_t bsw_batt_storage_load(uint32_t *consumed_mah)
{
    if (consumed_mah == NULL)
    {
        return -1;
    }
    *consumed_mah = 0U;

    batt_record_t rec;
    if (_read_valid_record(&rec) != 0)
    {
        return -1;
    }

    *consumed_mah = rec.consumed_mah;
    return 0;
}
