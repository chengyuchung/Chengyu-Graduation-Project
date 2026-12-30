/**
 * @file    bsw_ds18b20.h
 * @brief   DS18B20 温度传感器 - BSW 层
 * @note    基于 mcal_ow（1-Wire 时序）实现 DS18B20 协议：
 *          - Skip ROM 命令
 *          - Convert T / Read Scratchpad 命令
 *          - CRC8 校验
 *          - 12bit 温度换算 (×0.01°C)
 *
 *          BSW 层额外提供：
 *          - 设备在线状态机
 *          - 最近一次有效温度缓存
 *          - 连续失败计数 → 自动标记离线
 *
 * @dependency  mcal_ow (1-Wire 时序)
 *
 * @note        时间戳来源由上层注入（bsw_ds18b20_set_tick_source），
 *              本模块不直接调 HAL / FreeRTOS，保持 BSW 层与平台无关。
 * @note        非阻塞采集：trigger() 启动转换，get_result() 立即读；
 *              ≥750ms 转换等待由上层（app_sensor）计时，本模块不忙等。
 */

#ifndef BSW_DS18B20_H
#define BSW_DS18B20_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ========== 转换时序常量 ==========
 * DS18B20 12bit 分辨率单次转换最大 750ms，须等满才可读 scratchpad。
 * 供上层（app_sensor）非阻塞计时：trigger() 后等待 ≥ 此值再 get_result()。 */
#define BSW_DS18B20_CONVERT_MIN_MS  750U

/* ========== 返回码定义（DS18B20 协议层） ========== */
typedef enum {
    DS18B20_OK             =  0,
    DS18B20_ERR_NO_DEVICE  = -1,   /* 总线无设备响应 */
    DS18B20_ERR_CRC        = -2,   /* CRC8 校验失败 */
    DS18B20_ERR_TIMEOUT    = -3,   /* 转换超时 */
    DS18B20_ERR_READ       = -4,   /* 读取异常（断线/全 0xFF/全 0x00） */
} ds18b20_ret_t;

/* ========== 状态定义（BSW 抽象） ========== */
typedef enum {
    BSW_DS18B20_UNINIT = 0,   /* 未初始化 */
    BSW_DS18B20_OK     = 1,   /* 在线 */
    BSW_DS18B20_ERR    = 2,   /* 离线（连续失败次数超阈） */
} bsw_ds18b20_state_t;

/* ========== 数据结构 ========== */
typedef struct {
    int16_t             raw_value;   /* 原始温度（×0.01°C），如 2550 = 25.50°C */
    uint32_t            timestamp;   /* 采样时刻（毫秒，单调递增，来源由上层注入） */
    bsw_ds18b20_state_t state;       /* 传感器状态 */
} bsw_ds18b20_data_t;

/* ========== 时间戳注入接口 ==========
 * BSW 层需要时间戳做采样戳记，但本身不应直接调 HAL / FreeRTOS。
 * 由上层 (通常是 App 层) 在 bsw_ds18b20_init() 之前注入。
 *
 * 示例:
 *   bsw_ds18b20_set_tick_source(HAL_GetTick);    // App 层调 HAL 是 CubeMX 约定
 *   bsw_ds18b20_set_tick_source(xTaskGetTickCount);  // 或 RTOS 接口
 *
 * 注意：若不注入，缓存中的 timestamp 字段将保持为 0。
 */
typedef uint32_t (*bsw_ds18b20_tick_fn)(void);
void bsw_ds18b20_set_tick_source(bsw_ds18b20_tick_fn fn);

/* ========== 函数声明 ========== */

/**
 * @brief   DS18B20 BSW 层初始化（内部触发 1-Wire 复位检测）
 * @retval  0=成功  <0=错误码（参见 ds18b20_ret_t）
 */
int bsw_ds18b20_init(void);

/**
 * @brief   启动一次温度转换（非阻塞）
 * @retval  0=成功  <0=错误码
 * @note    ERR（离线）态允许触发作为恢复探测；UNINIT 态拒绝。
 *          转换启动成功不清错误计数、不改状态——错误计数清零与 ERR→OK 恢复
 *          统一在 get_result() 完整读成功后处理，避免持续读失败被每轮 trigger
 *          清零而永远累计不到离线阈值（AUD-022）。
 */
int bsw_ds18b20_trigger(void);

/**
 * @brief   读取温度结果（非阻塞：立即读 scratchpad + CRC，不启动转换、不等待）
 * @param   data  输出温度数据
 * @retval  0=成功  <0=错误码
 * @note    调用方须先 bsw_ds18b20_trigger() 启动转换，并等待
 *          ≥ BSW_DS18B20_CONVERT_MIN_MS（750ms）后再调本函数，
 *          否则读到的是上一次转换结果或无效数据。
 * @note    OK 态正常读取，ERR 态放行作恢复探测读取（UNINIT 拒绝）。
 *          读成功才清错误计数、置 OK 并确认恢复；读失败累计错误计数。
 */
int bsw_ds18b20_get_result(bsw_ds18b20_data_t *data);

/**
 * @brief   获取最近一次有效温度（不触发新转换）
 * @param   data  输出温度数据
 * @retval  0=成功  <0=无有效数据
 */
int bsw_ds18b20_get_cached(bsw_ds18b20_data_t *data);

/**
 * @brief   检查设备是否在线
 * @retval  1=在线  0=离线
 */
int bsw_ds18b20_is_online(void);

#ifdef __cplusplus
}
#endif

#endif /* BSW_DS18B20_H */
