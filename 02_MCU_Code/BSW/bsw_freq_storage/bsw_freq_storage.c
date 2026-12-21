/**
 * @file    bsw_freq_storage.c
 * @brief   频点配置 Flash 存储模块实现
 *
 * V2 改动：存储结构从 8 字节扩展为 16 字节，同时保存上行 + 下行两对频点
 * V3 改动：频点单位由 Hz 改为 0.1Hz（deci-Hz），旧版 Hz 频点数据作废
 * V4 改动：节点地址扩位 4→8 位（整链 50 节点，广播 0xF→0x7F），旧 4 位时代
 *          地址作废需重新握手学习；频点仍 0.1Hz 单位，予以保留
 */

#include "bsw_freq_storage.h"
#include "bsw_log.h"
#include "mcal_dac.h"
#include "stm32l4xx_hal.h"
#include "cmsis_os.h"   /* osMutex：Flash 配置页跨任务擦写互斥 */
#include <string.h>
#include <stdbool.h>

/* ========== Flash 存储配置 ========== */

/* STM32L476VG 1MB Flash，出厂默认双 Bank（DBANK=1）：
 *   Bank1: 0x08000000 ~ 0x0807FFFF，Bank2: 0x08080000 ~ 0x080FFFFF
 *   每 Bank 256 页，每页 2KB
 * 配置区使用 Bank2 最后一页（Bank 内页号 255，全局页号 511），
 * 地址 0x080FFE00，远离代码区。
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

/* 魔术字 "FRQQ" (FReQuency) */
#define FREQ_MAGIC              0x46525151U

/* 存储结构版本：0=旧固件仅频点；1=含上下级地址；2=含本机地址；
 * 3=频点改 0.1Hz 单位（旧版 Hz 频点作废，需重新扫频建链）；
 * 4=节点地址扩位 4→8 位（整链 50 节点），旧 4 位时代地址作废需重新学习 */
#define FREQ_CONFIG_VERSION     4u

/* 频点单位（0.1Hz）自该版本起有效。与 FREQ_CONFIG_VERSION 解耦：
 * V4 仅扩地址位宽、不改频点单位，故频点门禁仍用 V3，保留 v3 起落盘的频点。 */
#define FREQ_UNIT_VERSION         3u

/* 邻居地址自该版本起有效。V4 地址扩位后旧 4 位拓扑地址（如旧底节 0xE）
 * 含义已变，统一作废重新经握手学习，故门禁升到 4。 */
#define FREQ_NEIGHBOR_ADDR_VERSION  4u

/* 本机地址自该版本起有效。同邻居：V4 扩位后旧地址作废，门禁升到 4。 */
#define FREQ_LOCAL_ADDR_VERSION     4u

/* 存储结构（16 字节，8 字节对齐） */
typedef struct {
    uint32_t magic;            /* [0-3]   魔术字，用于校验数据有效性 */
    uint16_t uplink_f0_dhz;     /* [4-5]   上行频点 0 (0.1Hz 单位) */
    uint16_t uplink_f1_dhz;     /* [6-7]   上行频点 1 (0.1Hz 单位) */
    uint16_t downlink_f0_dhz;   /* [8-9]   下行频点 0 (0.1Hz 单位) */
    uint16_t downlink_f1_dhz;   /* [10-11] 下行频点 1 (0.1Hz 单位) */
    uint8_t  config_version;   /* [12]    配置版本号 */
    uint8_t  upstream_addr;    /* [13]    上级节点地址 */
    uint8_t  downstream_addr;  /* [14]    下级节点地址 */
    uint8_t  local_addr;       /* [15]    本机地址（版本 2 起） */
} freq_config_t;

/* 布局必须恰好 16 字节：save_all 按 2 次 DOUBLEWORD（8 字节）写入，
 * 结构一旦变大或产生填充，写入就会遗漏尾部字段。 */
typedef char freq_config_size_check[(sizeof(freq_config_t) == 16u) ? 1 : -1];

/* ========== 静态变量 ========== */
static uint8_t s_initialized = 0;

/* Flash 配置页互斥量：Cmd（串口改地址）与 Fsm（握手落盘）同优先级并发擦写，
 * 须互斥保护 unlock→erase→program→lock 整段，并让"读回+写回"复合操作在同一
 * 把锁内完成以闭合 TOCTOU。非重入：save_all 不自锁，由调用方持锁。 */
static osMutexId s_flash_mutex = NULL;

/* ========== 内部函数 ========== */

/**
 * @brief Flash 解锁
 */
static void _flash_unlock(void)
{
    HAL_FLASH_Unlock();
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
    s_flash_mutex = osMutexCreate(NULL);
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
    config.magic           = FREQ_MAGIC;
    config.uplink_f0_dhz    = uplink_f0_dhz;
    config.uplink_f1_dhz    = uplink_f1_dhz;
    config.downlink_f0_dhz  = downlink_f0_dhz;
    config.downlink_f1_dhz  = downlink_f1_dhz;
    config.config_version  = FREQ_CONFIG_VERSION;
    config.upstream_addr   = upstream_addr;
    config.downstream_addr = downstream_addr;
    config.local_addr      = local_addr;

    _flash_unlock();

    /* 擦除配置页 */
    if (_erase_config_page() != 0) {
        _flash_lock();
        bsw_log("[FREQ_ST] save failed: erase page err\r\n");
        return -1;
    }

    /* 写入配置：16 字节分 2 次 DOUBLEWORD 写入
     * [0-7]:   magic + uplink_f0 + uplink_f1
     * [8-15]:  downlink_f0 + downlink_f1 + version + upstream + downstream + local
     */
    uint64_t data0, data1;
    memcpy(&data0, &config, sizeof(data0));
    memcpy(&data1, ((const uint8_t *)&config) + 8, sizeof(data1));

    if (_write_doubleword(FREQ_STORAGE_ADDR, data0) != 0) {
        _flash_lock();
        bsw_log("[FREQ_ST] save failed: program data0 err\r\n");
        return -1;
    }

    if (_write_doubleword(FREQ_STORAGE_ADDR + 8U, data1) != 0) {
        _flash_lock();
        bsw_log("[FREQ_ST] save failed: program data1 err (half page)\r\n");
        return -1;
    }

    _flash_lock();
    return 0;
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

    /* 直接从 Flash 读取（不需要解锁） */
    const freq_config_t *p_config = (const freq_config_t *)FREQ_STORAGE_ADDR;

    /* 校验魔术字 */
    if (p_config->magic != FREQ_MAGIC) {
        /* 0xFFFFFFFF=空白 Flash（首次上电正常，不打）；其他值=曾保存过但损坏 */
        if (p_config->magic != 0xFFFFFFFFU) {
            bsw_log("[FREQ_ST] load: corrupt magic=0x%08lX, config discarded\r\n",
                    (unsigned long)p_config->magic);
        }
        return -1;  /* 未初始化或数据损坏（输出已为 0） */
    }

    /* 读取频点 */
    uint16_t uf0 = p_config->uplink_f0_dhz;
    uint16_t uf1 = p_config->uplink_f1_dhz;
    uint16_t df0 = p_config->downlink_f0_dhz;
    uint16_t df1 = p_config->downlink_f1_dhz;

    /* 单位版本校验：V3 起频点为 0.1Hz 单位，旧版（Hz 单位）数据数值含义
     * 不同，直接采信会把旧频点放大 10 倍，必须整体作废（输出 0）。
     * 用 FREQ_UNIT_VERSION(3) 而非 FREQ_CONFIG_VERSION(4)：V4 仅扩地址位宽，
     * 频点单位未变，须保留 v3 起落盘的频点。 */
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

    _flash_unlock();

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

    /* 直接从 Flash 读取（不需要解锁） */
    const freq_config_t *p_config = (const freq_config_t *)FREQ_STORAGE_ADDR;

    if (p_config->magic != FREQ_MAGIC) {
        *local_addr = BSW_NODE_ID_INVALID;
        return -1;
    }

    *local_addr = _validated_local_addr(p_config->config_version,
                                        p_config->local_addr);

    return (*local_addr != BSW_NODE_ID_INVALID) ? 0 : -1;
}
