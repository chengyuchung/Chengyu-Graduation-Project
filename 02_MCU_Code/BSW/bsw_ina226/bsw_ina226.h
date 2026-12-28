/**
 * @file    bsw_ina226.h
 * @brief   INA226 电流/电压/功率监测 - BSW 层
 * @note    基于 mcal_i2c 实现 TI INA226 协议：
 *          - 7-bit I2C 地址 0x40（A0=A1=GND，本机硬件定稿）
 *          - 16 位寄存器，MSB 在前；BusV/Power/Current 分别独立寻址读取
 *          - 分流电阻 R30=10mΩ 串在电池(+24V)与负载(VDDP)之间，测整机总电流
 *          - 母线电压 (mV) + 电流 (mA) + 功率 (mW) 物理量输出
 *
 *          BSW 层额外提供（与 bsw_bmp581 同构）：
 *          - 设备状态机（UNINIT / OK / ERR）
 *          - 最近一次有效数据缓存
 *          - 连续失败计数 → 自动标记离线（ERR 态 read 即恢复探测）
 *          - 时间戳注入（与平台解耦）
 *
 * @note    物理量不做范围校验：采集到什么数据就直接输出，
 *          由 App 层自行判定有效性（per-field valid）。
 *          电压→电量百分比换算属业务规则，归 App 层（app_sensor）。
 *
 * @dependency  mcal_i2c  (HAL I2C 字节/缓冲区/16位写原语)
 *
 * @note        时间戳来源由上层注入（bsw_ina226_set_tick_source），
 *              本模块不直接调 HAL / FreeRTOS，保持 BSW 层与平台无关。
 */

#ifndef BSW_INA226_H
#define BSW_INA226_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ========== 硬件配置常量 ========== */
#define BSW_INA226_I2C_ADDR_0x40        0x40U   /* A0=A1=GND（本机硬件定稿） */
#define BSW_INA226_MFR_ID_EXPECTED      0x5449U /* INA226 Manufacturer ID 寄存器(0xFE)固定值（TI） */
#define BSW_INA226_MAX_CONSEC_ERR       3U      /* 连续读失败阈值：达到即置 ERR 离线 */

/* ========== ALERT 告警配置（Mask/Enable 06h + Alert Limit 07h） ==========
 * 依据手册 ZHCS078C §6.3.1.2/§7.1.7：ALERT 为开漏输出，一次只监控一个告警功能
 * （多个使能时最高位 D15-D11 优先），门限为单一 Alert Limit 寄存器，按被监控
 * 寄存器原始值比较：母线电压 LSB 1.25mV / 分流电压 LSB 2.5µV / 功率 LSB 6.25mW。
 * 上电默认 M/E=0x0000（告警全禁），init 必须显式使能。
 * 默认 BUL 母线欠压：14400 × 1.25mV = 18.0V，与 APP_BATT_EMPTY_MV 空电阈值一致；
 * APOL=0 低有效（匹配板载 R23 上拉），LEN=0 透明模式（故障消失自动解除）。
 * 换告警源只改这两个宏，如 SOL 过流 8A：MASK=(1U<<15)，LIMIT=32000。 */
#define BSW_INA226_ALERT_MASK           (1U << 12)  /* BUL：母线电压低于门限即告警 */
#define BSW_INA226_ALERT_LIMIT          14400U      /* 14400 × 1.25mV = 18.0V */

/* ========== 返回码定义 ========== */
typedef enum {
    BSW_INA226_OK              =  0,
    BSW_INA226_ERR_PARAM       = -1,   /* 参数错误 / NULL 指针 */
    BSW_INA226_ERR_I2C         = -2,   /* I2C 读写失败 */
    BSW_INA226_ERR_CHIP_ID     = -3,   /* Manufacturer ID 不匹配 (非 0x5449) */
    BSW_INA226_ERR_NOT_INIT    = -4,   /* 未初始化就调用 read */
} bsw_ina226_ret_t;

/* ========== 状态定义 ========== */
typedef enum {
    BSW_INA226_STATE_UNINIT = 0,   /* 未初始化 */
    BSW_INA226_STATE_OK     = 1,   /* 在线（最近一次读成功） */
    BSW_INA226_STATE_ERR    = 2,   /* 离线（连续失败次数超阈） */
} bsw_ina226_state_t;

/* ========== 数据结构 ==========
 * 母线电压单位：mV（LSB 1.25mV 换算，截断到 mV）
 * 电流单位：mA（LSB 250µA，放电为正，满量程 ±8192mA）
 * 功率单位：mW（LSB 6.25mW = 25 × Current_LSB）
 */
typedef struct {
    uint32_t           bus_voltage_mv;
    int32_t            current_ma;
    uint32_t           power_mw;
    uint32_t           timestamp;          /* 采样时刻（毫秒，单调递增） */
    bsw_ina226_state_t state;
    uint8_t            alert_active;       /* ALERT 引脚状态：1=告警有效（PB2 低），仅 read 成功后更新 */
    uint16_t           alert_flags;        /* 告警时 Mask/Enable 读回（AFF/OVF 等）；非告警=0，0xFFFF=标志读失败 */
} bsw_ina226_data_t;

/* ========== 时间戳注入接口 ==========
 * 由上层 (通常是 bsw_init) 在 bsw_ina226_init() 之前注入。
 * 示例: bsw_ina226_set_tick_source(HAL_GetTick);
 * 注意：若不注入或传 NULL，缓存中的 timestamp 字段将保持为 0。
 */
typedef uint32_t (*bsw_ina226_tick_fn)(void);
void bsw_ina226_set_tick_source(bsw_ina226_tick_fn fn);

/* ========== 函数声明 ========== */

/**
 * @brief   INA226 BSW 层初始化
 * @param   i2c_id        mcal_i2c 总线号 (如 I2C_ID_1)
 * @param   dev_addr_7bit 7-bit I2C 设备地址 (本机 0x40)
 * @retval  BSW_INA226_OK            成功
 *          BSW_INA226_ERR_I2C       I2C 通信失败
 *          BSW_INA226_ERR_CHIP_ID   Manufacturer ID 不匹配
 *
 * @note    前置条件：mcal_i2c_init() 必须先完成。
 *          流程：Manufacturer ID 校验 → 写 CAL(0x0800) → 写 Config(0x4527)。
 *          INA226 无软复位寄存器；上电默认 CAL=0（电流/功率恒 0），
 *          必须先写 CAL 才能读电流/功率。init 显式覆盖 CAL+Config，
 *          热重启（MCU 复位、INA226 不断电）残留配置被清除，确定性就绪。
 */
bsw_ina226_ret_t bsw_ina226_init(uint8_t i2c_id, uint8_t dev_addr_7bit);

/**
 * @brief   读取母线电压 + 电流 + 功率（三个独立寄存器事务，取最近均值结果）
 * @param   out  输出数据结构
 * @retval  BSW_INA226_OK            成功
 *          BSW_INA226_ERR_PARAM     out 为 NULL
 *          BSW_INA226_ERR_NOT_INIT  未初始化
 *          BSW_INA226_ERR_I2C       I2C 读失败（连续失败 ≥ BSW_INA226_MAX_CONSEC_ERR 置 ERR 离线）
 *
 * @note    ERR（离线）态仍尝试读取作恢复探测，成功自动清 ERR 回 OK。
 *          器件配置为 16 次均值 / 35.2ms 刷新，读数反映最近一个均值窗口。
 *          读成功时同步采样 ALERT 引脚（PB2）；告警有效则读 Mask/Enable
 *          取 AFF/OVF 标志，告警产生/解除沿各打一条日志（透明模式自动解除）。
 */
bsw_ina226_ret_t bsw_ina226_read(bsw_ina226_data_t *out);

/**
 * @brief   获取最近一次有效数据（不触发新测量）
 * @param   out  输出数据结构
 * @retval  BSW_INA226_OK            成功
 *          BSW_INA226_ERR_PARAM     out 为 NULL
 *          BSW_INA226_ERR_NOT_INIT  缓存为空（从未成功读过一次）
 */
bsw_ina226_ret_t bsw_ina226_get_cached(bsw_ina226_data_t *out);

/**
 * @brief   检查设备是否在线
 * @retval  1=在线  0=离线/未初始化
 */
int bsw_ina226_is_online(void);

#ifdef __cplusplus
}
#endif

#endif /* BSW_INA226_H */
