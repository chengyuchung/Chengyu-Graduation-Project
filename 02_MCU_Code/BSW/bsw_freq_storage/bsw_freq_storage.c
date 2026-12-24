/**
 * @file    bsw_freq_storage.c
 * @brief   频点配置 Flash 存储模块实现
 *
 * V2 改动：存储结构从 8 字节扩展为 16 字节，同时保存上行 + 下行两对频点
 * V3 改动：频点单位由 Hz 改为 0.1Hz（deci-Hz），旧版 Hz 频点数据作废
 * V4 改动：节点地址扩位 4→8 位（整链 50 节点，广播 0xF→0x7F），旧 4 位时代
 *          地址作废需重新握手学习；频点仍 0.1Hz 单位，予以保留
 * V5 改动：32 字节完整记录 + CRC16 + 独立最后提交字，拒绝掉电/写失败半记录；
 *          旧格式无法证明完整性，不再直接采信
 */

#include "bsw_freq_storage.h"
#include "bsw_log.h"
#include "mcal_dac.h"
#include "stm32l4xx_hal.h"
#include "cmsis_os.h"   /* osMutex：Flash 配置页跨任务擦写互斥 */
#include <string.h>
#include <stdbool.h>
#include <stddef.h>

/* ========== Flash 存储配置 ========== */

/* STM32L476VG 1MB Flash，出厂默认双 Bank（DBANK=1）：
 *   Bank1: 0x08000000 ~ 0x0807FFFF，Bank2: 0x08080000 ~ 0x080FFFFF
 *   每 Bank 256 页，每页 2KB
 * 配置区使用 Bank2 最后一页（Bank 内页号 255，全局页号 511），
 * 地址 0x080FF800，远离代码区。
 * 注意：HAL 擦除按 Bank 内页号寻址，Page 必须传 255 而非 511。
 */
#define FREQ_STORAGE_PAGE_SIZE      2048U
#define FREQ_STORAGE_BASE_ADDR      0x08000000U
#define FREQ_STORAGE_TOTAL_SIZE     (1024U * 1024U)
#define FREQ_STORAGE_BANK_PAGE_NUM  255U
#define FREQ_STORAGE_ADDR           (FREQ_STORAGE_BASE_ADDR + FREQ_STORAGE_TOTAL_SIZE - FREQ_STORAGE_PAGE_SIZE)

/* 地址一致性：Bank2 基址 + Bank 内页号×页大小 必须等于配置区地址，
 * 防止 Bank/页号/地址再次漂移（编译期检查） */
typedef char freq_storage_addr_check[
    (0x08080000U + FREQ_STORAGE_BANK_PAGE_NUM * FREQ_STORAGE_PAGE_SIZE
     == FREQ_STORAGE_ADDR) ? 1 : -1];

/* V5 魔术字 "FRQ5" 与独立提交字均使用非 0、非擦除态的固定值。 */
#define FREQ_MAGIC                  0x35515246U
#define FREQ_COMMIT_TAG             0x46525135434D5431ULL

/* V5 增加完整记录 CRC 和最后提交字；旧记录没有完整性证明，不能安全迁移。 */
#define FREQ_CONFIG_VERSION         5u
#define FREQ_UNIT_VERSION           3u
#define FREQ_NEIGHBOR_ADDR_VERSION  4u
#define FREQ_LOCAL_ADDR_VERSION     4u

#define FREQ_CONFIG_COMMIT_OFFSET   24U
#define FREQ_CONFIG_SIZE            32U
#define FREQ_FLASH_DOUBLEWORD_SIZE  8U

/* 前 24 字节先写并读回验证，最后 8 字节提交字单独写入。 */
typedef struct {
    uint32_t magic;             /* [0-3]   V5 魔术字 */
    uint16_t uplink_f0_dhz;     /* [4-5]   上行频点 0 (0.1Hz 单位) */
    uint16_t uplink_f1_dhz;     /* [6-7]   上行频点 1 (0.1Hz 单位) */
    uint16_t downlink_f0_dhz;   /* [8-9]   下行频点 0 (0.1Hz 单位) */
    uint16_t downlink_f1_dhz;   /* [10-11] 下行频点 1 (0.1Hz 单位) */
    uint8_t  config_version;    /* [12]    配置语义与记录格式版本 */
    uint8_t  upstream_addr;     /* [13]    上级节点地址 */
    uint8_t  downstream_addr;   /* [14]    下级节点地址 */
    uint8_t  local_addr;        /* [15]    本机地址 */
    uint32_t record_size;       /* [16-19] 完整记录字节数，固定 32 */
    uint16_t crc16;             /* [20-21] 前 24 字节的 CRC16，计算时本字段置 0 */
    uint16_t reserved;          /* [22-23] 保留，写 0 */
    uint64_t commit_tag;        /* [24-31] 独立最后提交字 */
} freq_config_t;

typedef char freq_config_size_check[(sizeof(freq_config_t) == FREQ_CONFIG_SIZE) ? 1 : -1];
typedef char freq_config_commit_check[
    (offsetof(freq_config_t, commit_tag) == FREQ_CONFIG_COMMIT_OFFSET) ? 1 : -1];

/* CRC-16/CCITT-FALSE，覆盖提交字之前的完整记录，crc16 字段按 0 计算。 */
static uint16_t _calculate_crc16(const freq_config_t *p_config)
{
    freq_config_t normalized;
    memcpy(&normalized, p_config, sizeof(normalized));
    normalized.crc16 = 0U;

    const uint8_t *p_data = (const uint8_t *)&normalized;
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0U; i < FREQ_CONFIG_COMMIT_OFFSET; ++i)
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

/* 只有 magic、版本、记录长度、提交字和 CRC 全部有效才输出整记录。 */
static int32_t _read_valid_record(freq_config_t *p_out)
{
    freq_config_t config;
    memcpy(&config, (const void *)FREQ_STORAGE_ADDR, sizeof(config));

    if (config.magic != FREQ_MAGIC)
    {
        if (config.magic != 0xFFFFFFFFU)
        {
            bsw_log("[FREQ_ST] load: unsupported/corrupt magic=0x%08lX\r\n",
                    (unsigned long)config.magic);
        }
        return -1;
    }

    if (config.record_size != FREQ_CONFIG_SIZE
        || config.config_version != FREQ_CONFIG_VERSION
        || config.commit_tag != FREQ_COMMIT_TAG)
    {
        bsw_log("[FREQ_ST] load: uncommitted or unsupported record\r\n");
        return -1;
    }

    if (config.crc16 != _calculate_crc16(&config))
    {
        bsw_log("[FREQ_ST] load: CRC mismatch, config discarded\r\n");
        return -1;
    }

    *p_out = config;
    return 0;
}

/* ========== 静态变量 ========== */
static uint8_t s_initialized = 0;

/* Flash 配置页互斥量：Cmd（串口改地址）与 Fsm（握手落盘）同优先级并发擦写，
 * 须互斥保护 unlock→erase→program→lock 整段，并让"读回+写回"复合操作在同一
 * 把锁内完成以闭合 TOCTOU。非重入：save_all 不自锁，由调用方持锁。 */
static osMutexId s_flash_mutex = NULL;

/* 互斥量定义对象：controlblock=NULL → 动态分配。不能传 NULL 给 osMutexCreate
 * （CMSIS 包装会解引用 mutex_def->controlblock，NULL 将误走静态分配写 Flash → HardFault）。 */
static const osMutexDef_t s_flash_mutex_def = { 0, NULL };

/* ========== 内部函数 ========== */

/**
 * @brief Flash 解锁
 */
static int32_t _flash_unlock(void)
{
    return (HAL_FLASH_Unlock() == HAL_OK) ? 0 : -1;
}

/**
 * @brief Flash 上锁
 */
static void _flash_lock(void)
{
    HAL_FLASH_Lock();
}

/**
 * @brief 擦除配置页
 * @return 0 成功，-1 失败
 */
static int32_t _erase_config_page(void)
{
    FLASH_EraseInitTypeDef erase_init;
    uint32_t page_error = 0;

    erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_init.Banks     = FLASH_BANK_2;  /* 配置区位于 Bank2（0x08080000 起） */
    erase_init.Page      = FREQ_STORAGE_BANK_PAGE_NUM;
    erase_init.NbPages   = 1;

    if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK) {
        return -1;
    }

    if (page_error != 0xFFFFFFFFU) {
        return -1;  /* 擦除失败 */
    }

    return 0;
}

/**
 * @brief 写入双字（64-bit）到 Flash
 * @param addr    目标地址（必须 8 字节对齐）
 * @param data    64-bit 数据
 * @return 0 成功，-1 失败
 */
static int32_t _write_doubleword(uint32_t addr, uint64_t data)
{
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr, data) != HAL_OK) {
        return -1;
    }
    return 0;
}

/**
 * @brief 校验从 Flash 读回的节点地址
 * @param version 存储结构版本号
 * @param addr    读回的地址字节
 * @return 合法地址，或 BSW_NODE_ADDR_UNKNOWN
 *
 * @details
 *  两种情况必须判为未知：
 *  1. 版本号低于 FREQ_NEIGHBOR_ADDR_VERSION：旧固件该字节属于 reserved（恒为 0）
 *     或旧 4 位拓扑地址，而 0x0 是合法的井上主机地址，直接采信会误判邻居。
 *  2. 地址 > 底节地址（49）：含 Flash 擦除态 0xFF、广播 0x7F 及一切越界值。
 *     邻居地址是通过单播握手学到的，不可能是广播地址。
 */
static uint8_t _validated_addr(uint8_t version, uint8_t addr)
{
    if (version < FREQ_NEIGHBOR_ADDR_VERSION) {
        return BSW_NODE_ADDR_UNKNOWN;
    }
    if (addr > BSW_NODE_ADDR_UNDERGROUND) {
        return BSW_NODE_ADDR_UNKNOWN;
    }
    return addr;
}

/**
 * @brief 校验从 Flash 读回的本机地址
 * @param version 存储结构版本号
 * @param addr    读回的地址字节
 * @return 合法本机地址（1~49），或 BSW_NODE_ID_INVALID
 *
 * @details
 *  以下情况判为无效（BSW_NODE_ID_INVALID）：
 *  1. 版本号 < FREQ_LOCAL_ADDR_VERSION(4)：V4 扩位后旧 4 位地址作废，
 *     旧固件该字节为 reserved（恒 0）或旧拓扑地址，须重新配置。
 *  2. addr == 0：0 是井上主机专用地址，中继/井下不能复用为本机地址。
 *  3. addr > 49：含 Flash 擦除态 0xFF、广播 0x7F 及越界值（广播不能作为本机地址）。
 */
static uint8_t _validated_local_addr(uint8_t version, uint8_t addr)
{
    if (version < FREQ_LOCAL_ADDR_VERSION) {
        return BSW_NODE_ID_INVALID;
    }
    if (addr == BSW_NODE_ADDR_GROUND || addr > BSW_NODE_ADDR_UNDERGROUND) {
        return BSW_NODE_ID_INVALID;
    }
    return addr;
}

/* ========== 公共函数 ========== */

void bsw_freq_storage_init(void)
{
    /* 幂等：bsw_init_all 与 app_msg_freq_init 各调一次，已创建则直接返回，
     * 避免覆盖 s_flash_mutex 泄漏首个互斥量（首次创建失败时允许重试）。 */
    if (s_flash_mutex != NULL)
    {
        return;
    }
    /* 调度器启动前创建（FreeRTOS 允许）；创建失败仅日志，lock/unlock 退化为空操作 */
    s_flash_mutex = osMutexCreate(&s_flash_mutex_def);
    if (s_flash_mutex == NULL)
    {
        bsw_log("[STORAGE] WARN flash mutex create fail\r\n");
    }
    s_initialized = 1;
}

void bsw_freq_storage_lock(void)
{
    if (s_flash_mutex != NULL)
    {
        (void)osMutexWait(s_flash_mutex, osWaitForever);
    }
}

void bsw_freq_storage_unlock(void)
{
    if (s_flash_mutex != NULL)
    {
        (void)osMutexRelease(s_flash_mutex);
    }
}

/* 底层整页擦写：不自锁。调用方须先 bsw_freq_storage_lock() 持锁、完成后 unlock()，
 * 以保证跨任务擦写互斥及"读回+写回"原子性（当前调用方 save_local_addr/persist 均持锁）。 */
int32_t bsw_freq_storage_save_all(uint16_t uplink_f0_dhz,
                                  uint16_t uplink_f1_dhz,
                                  uint16_t downlink_f0_dhz,
                                  uint16_t downlink_f1_dhz,
                                  uint8_t upstream_addr,
                                  uint8_t downstream_addr,
                                  uint8_t local_addr)
{
    if (!s_initialized) {
        return -1;
    }

    freq_config_t config;
    memset(&config, 0, sizeof(config));
    config.magic           = FREQ_MAGIC;
    config.uplink_f0_dhz   = uplink_f0_dhz;
    config.uplink_f1_dhz   = uplink_f1_dhz;
    config.downlink_f0_dhz = downlink_f0_dhz;
    config.downlink_f1_dhz = downlink_f1_dhz;
    config.config_version  = FREQ_CONFIG_VERSION;
    config.upstream_addr   = upstream_addr;
    config.downstream_addr = downstream_addr;
    config.local_addr      = local_addr;
    config.record_size     = FREQ_CONFIG_SIZE;
    config.crc16           = _calculate_crc16(&config);
    config.commit_tag      = FREQ_COMMIT_TAG;

    if (_flash_unlock() != 0)
    {
        bsw_log("[FREQ_ST] save failed: unlock err\r\n");
        return -1;
    }

    int32_t ret = -1;
    if (_erase_config_page() != 0)
    {
        bsw_log("[FREQ_ST] save failed: erase page err\r\n");
        goto done;
    }

    /* 先写前 24 字节；提交字保持擦除态，任何中途掉电都不能通过加载校验。 */
    for (uint32_t offset = 0U; offset < FREQ_CONFIG_COMMIT_OFFSET;
         offset += FREQ_FLASH_DOUBLEWORD_SIZE)
    {
        uint64_t data;
        memcpy(&data, ((const uint8_t *)&config) + offset, sizeof(data));
        if (_write_doubleword(FREQ_STORAGE_ADDR + offset, data) != 0)
        {
            bsw_log("[FREQ_ST] save failed: payload offset=%lu\r\n",
                    (unsigned long)offset);
            goto done;
        }
    }

    uint64_t erased_commit;
    memcpy(&erased_commit,
           (const void *)(FREQ_STORAGE_ADDR + FREQ_CONFIG_COMMIT_OFFSET),
           sizeof(erased_commit));
    if (erased_commit != 0xFFFFFFFFFFFFFFFFULL
        || memcmp((const void *)FREQ_STORAGE_ADDR,
                  &config,
                  FREQ_CONFIG_COMMIT_OFFSET) != 0)
    {
        bsw_log("[FREQ_ST] save failed: payload verify err\r\n");
        goto done;
    }

    /* 唯一的原子提交点：此前所有内容和 CRC 均已读回一致。 */
    if (_write_doubleword(FREQ_STORAGE_ADDR + FREQ_CONFIG_COMMIT_OFFSET,
                          config.commit_tag) != 0)
    {
        bsw_log("[FREQ_ST] save failed: commit err\r\n");
        goto done;
    }

    freq_config_t verify;
    if (_read_valid_record(&verify) != 0
        || memcmp(&verify, &config, sizeof(config)) != 0)
    {
        bsw_log("[FREQ_ST] save failed: final verify err\r\n");
        goto done;
    }

    ret = 0;

done:
    _flash_lock();
    return ret;
}

int32_t bsw_freq_storage_load_all(uint16_t *uplink_f0_dhz,
                                  uint16_t *uplink_f1_dhz,
                                  uint16_t *downlink_f0_dhz,
                                  uint16_t *downlink_f1_dhz,
                                  uint8_t *upstream_addr,
                                  uint8_t *downstream_addr,
                                  uint8_t *local_addr)
{
    if (!s_initialized
        || uplink_f0_dhz == NULL || uplink_f1_dhz == NULL
        || downlink_f0_dhz == NULL || downlink_f1_dhz == NULL
        || upstream_addr == NULL || downstream_addr == NULL
        || local_addr == NULL) {
        return -1;
    }

    /* 默认输出：频点 0（无效）、地址 UNKNOWN（未学到）、本机地址 INVALID */
    *uplink_f0_dhz     = 0;
    *uplink_f1_dhz     = 0;
    *downlink_f0_dhz   = 0;
    *downlink_f1_dhz   = 0;
    *upstream_addr    = BSW_NODE_ADDR_UNKNOWN;
    *downstream_addr  = BSW_NODE_ADDR_UNKNOWN;
    *local_addr       = BSW_NODE_ID_INVALID;

    /* 先复制到 RAM 并完成整记录校验，再按字段恢复，禁止抢救半条记录。 */
    freq_config_t config;
    if (_read_valid_record(&config) != 0)
    {
        return -1;
    }
    const freq_config_t *p_config = &config;

    /* 读取频点 */
    uint16_t uf0 = p_config->uplink_f0_dhz;
    uint16_t uf1 = p_config->uplink_f1_dhz;
    uint16_t df0 = p_config->downlink_f0_dhz;
    uint16_t df1 = p_config->downlink_f1_dhz;

    /* 单位版本校验：V3 起频点为 0.1Hz 单位，旧版（Hz 单位）数据数值含义
     * 不同，直接采信会把旧频点放大 10 倍，必须整体作废（输出 0）。
     * 用 FREQ_UNIT_VERSION(3) 而非当前 FREQ_CONFIG_VERSION(5)：V4/V5 均未改变
     * 频点单位；V5 记录必须先通过整记录完整性校验，才允许执行此字段级恢复。 */
    bool freq_unit_version_ok = (p_config->config_version >= FREQ_UNIT_VERSION);

    /* 合理性校验：防止读出垃圾数据（Flash 未初始化时可能是 0xFFFF）
     * 
     * 检查项：
     *   1. 非零（0 为 APP 层约定的"频点未锁定"标记）
     *   2. 非 0xFFFF（Flash 擦除后默认值）
     *   3. 范围合理（粗范围 1 ~ 2000 Hz，即 0.1Hz 单位 10 ~ 20000；
     *      精确频点表校验由 APP 层负责）
     * 
     * 注意：这里只做基础合理性检查，不校验是否在频点表内
     *      （频点表校验由 APP 层负责，避免 BSW 层耦合业务逻辑）
     */
    #define FREQ_MIN_REASONABLE  (1u * MCAL_DAC_FREQ_DECI_PER_HZ)
    #define FREQ_MAX_REASONABLE  (2000u * MCAL_DAC_FREQ_DECI_PER_HZ)

    bool uf0_valid = (uf0 != 0 && uf0 != 0xFFFF 
                      && uf0 >= FREQ_MIN_REASONABLE && uf0 <= FREQ_MAX_REASONABLE);
    bool uf1_valid = (uf1 != 0 && uf1 != 0xFFFF 
                      && uf1 >= FREQ_MIN_REASONABLE && uf1 <= FREQ_MAX_REASONABLE);
    bool df0_valid = (df0 != 0 && df0 != 0xFFFF 
                      && df0 >= FREQ_MIN_REASONABLE && df0 <= FREQ_MAX_REASONABLE);
    bool df1_valid = (df1 != 0 && df1 != 0xFFFF 
                      && df1 >= FREQ_MIN_REASONABLE && df1 <= FREQ_MAX_REASONABLE);

    /* 只有单位版本匹配且频点对两个都有效时才输出，否则保持输出为 0 */
    if (freq_unit_version_ok && uf0_valid && uf1_valid) {
        *uplink_f0_dhz = uf0;
        *uplink_f1_dhz = uf1;
    }

    if (freq_unit_version_ok && df0_valid && df1_valid) {
        *downlink_f0_dhz = df0;
        *downlink_f1_dhz = df1;
    }

    /* 读回邻居地址（旧版数据 / 越界值自动退化为 UNKNOWN） */
    *upstream_addr   = _validated_addr(p_config->config_version,
                                       p_config->upstream_addr);
    *downstream_addr = _validated_addr(p_config->config_version,
                                       p_config->downstream_addr);

    /* 读回本机地址（旧版数据 / 越界值自动退化为 INVALID） */
    *local_addr = _validated_local_addr(p_config->config_version,
                                        p_config->local_addr);

    return 0;
}

int32_t bsw_freq_storage_clear(void)
{
    if (!s_initialized) {
        return -1;
    }

    if (_flash_unlock() != 0)
    {
        return -1;
    }

    int32_t ret = _erase_config_page();

    _flash_lock();

    return ret;
}

int32_t bsw_freq_storage_save_local_addr(uint8_t local_addr)
{
    if (!s_initialized) {
        return -1;
    }

    /* 本机地址只允许 1~49：0 为井上主机，>49（含广播 0x7F）均不可复用 */
    if (local_addr == BSW_NODE_ADDR_GROUND
        || local_addr > BSW_NODE_ADDR_UNDERGROUND) {
        return -1;
    }

    /* 读回当前频点 + 邻居地址（Flash 未初始化 / 垃圾数据自动退化为默认值） */
    uint16_t uf0 = 0, uf1 = 0, df0 = 0, df1 = 0;
    uint8_t up = BSW_NODE_ADDR_UNKNOWN;
    uint8_t dn = BSW_NODE_ADDR_UNKNOWN;
    uint8_t ignored_local = BSW_NODE_ID_INVALID;

    /* 读回 + 写回须在同一把锁内：防止与 Fsm persist 并发擦写造成丢失更新
     * （读到的旧频点/邻居被写回覆盖新值）或 HAL_FLASH 寄存器冲突。 */
    bsw_freq_storage_lock();
    (void)bsw_freq_storage_load_all(&uf0, &uf1, &df0, &df1,
                                    &up, &dn, &ignored_local);
    /* 频点 / 邻居保持读回值不变，仅更新本机地址后整页写回 */
    int32_t ret = bsw_freq_storage_save_all(uf0, uf1, df0, df1, up, dn, local_addr);
    bsw_freq_storage_unlock();
    return ret;
}

int32_t bsw_freq_storage_load_local_addr(uint8_t *local_addr)
{
    if (!s_initialized || local_addr == NULL) {
        return -1;
    }

    freq_config_t config;
    if (_read_valid_record(&config) != 0)
    {
        *local_addr = BSW_NODE_ID_INVALID;
        return -1;
    }

    *local_addr = _validated_local_addr(config.config_version,
                                        config.local_addr);

    return (*local_addr != BSW_NODE_ID_INVALID) ? 0 : -1;
}
