/**
 * @file    bsw_bmp581.h
 * @brief   BMP581 气压/温度传感器 - BSW 层
 * @note    基于 mcal_i2c 实现 Bosch BMP581 协议（替代原 BMP280）：
 *          - 7-bit I2C 地址（0x46 SDO=GND，0x47 SDO=VDDIO，SDO 禁止悬空）
 *          - 温度 (×0.01°C) + 压力 (Pa) 物理量输出
 *          - 器件内部已完成补偿，原始数据为定点数：
 *            温度 signed24 小数16位（°C = raw/65536），
 *            压力 signed24 小数6位（Pa = raw/64），无需外部补偿算法
 *
 *          BSW 层额外提供（与 bsw_ina226 同构）：
 *          - 设备状态机（UNINIT / OK / ERR）
 *          - 最近一次有效数据缓存
 *          - 时间戳注入（与平台解耦）
 *
 * @note    物理量不做范围校验：井下温压可远超商业级（1100 hPa / 85°C），
 *          采集到什么数据就直接输出，由 App 层自行判定有效性。
 *
 * @dependency  mcal_i2c  (HAL I2C 字节/缓冲区原语)
 *
 * @note        时间戳来源由上层注入（bsw_bmp581_set_tick_source），
 *              本模块不直接调 HAL / FreeRTOS，保持 BSW 层与平台无关。
 */

#ifndef BSW_BMP581_H
#define BSW_BMP581_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ========== 硬件配置常量 ========== */
#define BSW_BMP581_I2C_ADDR_0x46        0x46U   /* SDO 拉低 */
#define BSW_BMP581_I2C_ADDR_0x47        0x47U   /* SDO 拉高 */
#define BSW_BMP581_CHIP_ID_EXPECTED     0x50U   /* BMP581 芯片 ID（寄存器 0x01） */
#define BSW_BMP581_MAX_CONSEC_ERR       3U      /* 连续读失败阈值：达到即置 ERR 离线 */

/* ========== 返回码定义 ========== */
typedef enum {
    BSW_BMP581_OK              =  0,
    BSW_BMP581_ERR_PARAM       = -1,   /* 参数错误 / NULL 指针 */
    BSW_BMP581_ERR_I2C         = -2,   /* I2C 读写失败 */
    BSW_BMP581_ERR_CHIP_ID     = -3,   /* 芯片 ID 不匹配 (非 0x50) */
    BSW_BMP581_ERR_NOT_INIT    = -4,   /* 未初始化就调用 read */
    BSW_BMP581_ERR_STATUS      = -5,   /* 上电自检失败（NVM 未就绪 / POR 未完成） */
} bsw_bmp581_ret_t;

/* ========== 状态定义 ========== */
typedef enum {
    BSW_BMP581_STATE_UNINIT = 0,   /* 未初始化 */
    BSW_BMP581_STATE_OK     = 1,   /* 在线（最近一次读成功） */
    BSW_BMP581_STATE_ERR    = 2,   /* 离线（连续失败次数超阈） */
} bsw_bmp581_state_t;

/* ========== 数据结构 ==========
 * 温度单位：×0.01°C（如 2534 表示 25.34°C）
 * 压力单位：Pa     （如 101325 表示 1013.25 hPa）
 * 字段布局与原 bsw_bmp280_data_t 一致，app_sensor 无需改数据结构。
 */
typedef struct {
    int32_t             temperature_centi_c;
    uint32_t            pressure_pa;
    uint32_t            timestamp;          /* 采样时刻（毫秒，单调递增） */
    bsw_bmp581_state_t  state;
} bsw_bmp581_data_t;

/* ========== 时间戳注入接口 ==========
 * BSW 层需要时间戳做采样戳记，但本身不应直接调 HAL / FreeRTOS。
 * 由上层 (通常是 App 层) 在 bsw_bmp581_init() 之前注入。
 *
 * 示例:
 *   bsw_bmp581_set_tick_source(HAL_GetTick);
 *
 * 注意：若不注入或传 NULL，缓存中的 timestamp 字段将保持为 0。
 */
typedef uint32_t (*bsw_bmp581_tick_fn)(void);
void bsw_bmp581_set_tick_source(bsw_bmp581_tick_fn fn);

/* ========== 函数声明 ========== */

/**
 * @brief   BMP581 BSW 层初始化
 * @param   i2c_id        mcal_i2c 总线号 (如 I2C_ID_1)
 * @param   dev_addr_7bit 7-bit I2C 设备地址 (0x46 或 0x47)
 * @retval  BSW_BMP581_OK            成功
 *          BSW_BMP581_ERR_I2C       I2C 通信失败
 *          BSW_BMP581_ERR_CHIP_ID   芯片 ID 不匹配
 *          BSW_BMP581_ERR_STATUS    上电自检失败（NVM/POR）
 *
 * @note    前置条件：mcal_i2c_init() 必须先完成。
 *          流程：软复位 → 上电自检（CHIP_ID/STATUS/INT_STATUS.por）→
 *          STANDBY 态写 OSR/ODR 配置 → 切 NORMAL 模式（ODR=1Hz）。
 */
bsw_bmp581_ret_t bsw_bmp581_init(uint8_t i2c_id, uint8_t dev_addr_7bit);

/**
 * @brief   读取温度 + 压力（NORMAL 模式持续测量，直接突发读数据寄存器）
 * @param   out  输出数据结构
 * @retval  BSW_BMP581_OK            成功
 *          BSW_BMP581_ERR_PARAM     out 为 NULL
 *          BSW_BMP581_ERR_NOT_INIT  未初始化
 *          BSW_BMP581_ERR_I2C       I2C 读失败（连续失败 ≥ BSW_BMP581_MAX_CONSEC_ERR 置 ERR 离线）
 *
 * @note    不校验物理量范围：井下温压可远超商业级，由 App 层判定有效性。
 *          ERR（离线）态仍尝试读取作恢复探测，成功自动重初始化回 OK。
 */
bsw_bmp581_ret_t bsw_bmp581_read(bsw_bmp581_data_t *out);

/**
 * @brief   获取最近一次有效数据（不触发新测量）
 * @param   out  输出数据结构
 * @retval  BSW_BMP581_OK            成功
 *          BSW_BMP581_ERR_PARAM     out 为 NULL
 *          BSW_BMP581_ERR_NOT_INIT  缓存为空（从未成功读过一次）
 */
bsw_bmp581_ret_t bsw_bmp581_get_cached(bsw_bmp581_data_t *out);

/**
 * @brief   检查设备是否在线
 * @retval  1=在线  0=离线/未初始化
 */
int bsw_bmp581_is_online(void);

#ifdef __cplusplus
}
#endif

#endif /* BSW_BMP581_H */
