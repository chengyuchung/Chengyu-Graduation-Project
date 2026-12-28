/**
 * @file    bsw_ina226.c
 * @brief   INA226 电流/电压/功率监测 - BSW 层实现
 *
 * 本文件包含所有 INA226 协议逻辑：
 *   - 16 位寄存器读/写（基于 mcal_i2c，MSB 在前）
 *   - 标定（CAL=0x0800，Current_LSB=250µA，Rshunt=10mΩ）
 *   - 配置（16 次均值，分流+母线连续转换，35.2ms 刷新）
 *   - ALERT 告警（BUL 母线欠压 18V，透明模式）+ PB2 引脚采样与边沿日志
 *
 * BSW 层职责（与 bsw_bmp581 同构）：
 *   - 设备在线状态机
 *   - 最近一次有效数据缓存
 *   - 连续失败计数 → 自动标记离线
 *   - 时间戳注入（与平台解耦）
 *
 * 注：MCAL 层只提供 mcal_i2c_* 的寄存器读写原语。
 *     mcal_i2c_read_buf() 返回 0=成功/-1=失败（100ms 有限超时），
 *     read 连续失败 ≥ BSW_INA226_MAX_CONSEC_ERR 置 ERR 离线；
 *     ERR 态仍尝试读取作恢复探测，成功自动回 OK。
 */

#include "bsw_ina226.h"
#include "mcal_i2c.h"
#include "mcal_gpio.h"
#include "bsw_log.h"
#include <stddef.h>

/* ========== INA226 寄存器地址（16 位，MSB 在前） ========== */
#define INA226_REG_CONFIG         0x00U   /* 配置：均值/转换时间/工作模式 */
#define INA226_REG_BUSV           0x02U   /* 母线电压 */
#define INA226_REG_POWER          0x03U   /* 功率 */
#define INA226_REG_CURRENT        0x04U   /* 电流（二进制补码） */
#define INA226_REG_CAL            0x05U   /* 标定：决定电流/功率 LSB */
#define INA226_REG_MASK_ENABLE    0x06U   /* 屏蔽/使能：告警源选择 + AFF/CVRF/OVF 标志 */
#define INA226_REG_ALERT_LIMIT    0x07U   /* 警报限值：与所选告警源寄存器原始值比较 */
#define INA226_REG_MFRID          0xFEU   /* Manufacturer ID（固定 0x5449，TI） */

/* ========== 标定值 ==========
 * CAL = 0.00512 / (Current_LSB × Rshunt)
 *     = 0.00512 / (250µA × 10mΩ) = 2048 = 0x0800
 * Current_LSB=250µA → 电流满量程 ±32768×250µA = ±8.192A（覆盖最坏 ~6A）
 * Power_LSB = 25 × Current_LSB = 6.25mW
 * 上电默认 CAL=0（电流/功率恒 0），读电流/功率前必须先写本值。 */
#define INA226_CAL_VALUE          0x0800U

/* ========== 配置寄存器位域（复位值 0x4127） ==========
 * [15:12] 保留（复位 0100，保持）  AVG[11:9]  VBUSCT[8:6]  VSHCT[5:3]  MODE[2:0]
 * AVG=16（010）：均值抑制功放脉冲抖动
 * VBUSCT/VSHCT=1.1ms（100）：单次转换时间
 * MODE=111：分流+母线连续转换
 * 刷新周期 = 16 × (1.1+1.1)ms = 35.2ms */
#define INA226_CFG_RESERVED             0x4000U
#define INA226_CFG_AVG_16               (0x02U << 9)
#define INA226_CFG_VBUSCT_1_1MS         (0x04U << 6)
#define INA226_CFG_VSHCT_1_1MS          (0x04U << 3)
#define INA226_CFG_MODE_SHUNT_BUS_CONT  0x07U
#define INA226_CONFIG_VALUE             (INA226_CFG_RESERVED | INA226_CFG_AVG_16 | \
                                         INA226_CFG_VBUSCT_1_1MS | INA226_CFG_VSHCT_1_1MS | \
                                         INA226_CFG_MODE_SHUNT_BUS_CONT)

/* ========== 内部状态 ==========
 * @rationale: 设备配置/状态机/缓存需跨函数调用持久化，必须文件作用域静态。
 * @thread-safe: init 在调度器启动前（bsw_init_all）；read 仅 Sensor 任务；
 *               get_cached/is_online 跨任务只读沿用 app_sensor 既有快照模式。 */
static uint8_t             s_i2c_id     = 0U;
static uint8_t             s_dev_addr   = BSW_INA226_I2C_ADDR_0x40;
static bsw_ina226_state_t  s_state      = BSW_INA226_STATE_UNINIT;
static uint8_t             s_consec_err = 0U;    /* 连续读失败计数（达阈置 ERR 离线） */
static bsw_ina226_data_t   s_cached     = {0};
static uint8_t             s_has_cached = 0U;
static bsw_ina226_tick_fn  s_tick_fn    = 0;
static uint8_t             s_alert_prev = 0U;   /* 上轮 ALERT 状态（仅边沿打日志） */

/* INA226 没有多寄存器自动递增突发读语义，每个 16 位寄存器必须独立寻址。 */
static int32_t _read_reg16(uint8_t reg, uint16_t *p_value)
{
    uint8_t raw[2] = {0U, 0U};
    if (mcal_i2c_read_buf(s_i2c_id, s_dev_addr, reg, raw, sizeof(raw)) != 0)
    {
        return -1;
    }
    *p_value = (uint16_t)((uint16_t)raw[0] << 8 | raw[1]);
    return 0;
}

/* ========== 时间戳注入 ========== */
void bsw_ina226_set_tick_source(bsw_ina226_tick_fn fn)
{
    s_tick_fn = fn;
}

/* ========== 初始化 ========== */
bsw_ina226_ret_t bsw_ina226_init(uint8_t i2c_id, uint8_t dev_addr_7bit)
{
    s_i2c_id     = i2c_id;
    s_dev_addr   = dev_addr_7bit;
    s_state      = BSW_INA226_STATE_UNINIT;
    s_consec_err = 0U;
    s_has_cached = 0U;
    s_alert_prev = 0U;

    /* Manufacturer ID 校验（read_buf 带 status：无应答/读失败归 ERR_I2C，ID 不匹配归 ERR_CHIP_ID） */
    uint8_t id_buf[2] = {0};
    if (mcal_i2c_read_buf(s_i2c_id, s_dev_addr, INA226_REG_MFRID, id_buf, 2) != 0)
    {
        s_state = BSW_INA226_STATE_ERR;
        return BSW_INA226_ERR_I2C;
    }
    uint16_t mfr_id = (uint16_t)((uint16_t)id_buf[0] << 8 | id_buf[1]);
    if (mfr_id != BSW_INA226_MFR_ID_EXPECTED)
    {
        s_state = BSW_INA226_STATE_ERR;
        return BSW_INA226_ERR_CHIP_ID;
    }

    /* 先写 CAL：上电默认 CAL=0 时电流/功率恒 0；热重启残留配置在此被覆盖 */
    if (mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_CAL, INA226_CAL_VALUE) != 0)
    {
        s_state = BSW_INA226_STATE_ERR;
        return BSW_INA226_ERR_I2C;
    }

    /* Config：16 次均值 + 1.1ms 转换 + 分流/母线连续，35.2ms 刷新（写入即生效，无复位等待） */
    if (mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_CONFIG, INA226_CONFIG_VALUE) != 0)
    {
        s_state = BSW_INA226_STATE_ERR;
        return BSW_INA226_ERR_I2C;
    }

    /* Alert Limit + Mask/Enable：BUL 母线欠压 18V，APOL=0 低有效、LEN=0 透明。
     * 上电默认 M/E=0（告警全禁），必须显式使能；热重启残留配置在此被覆盖。 */
    if (mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_ALERT_LIMIT, BSW_INA226_ALERT_LIMIT) != 0
        || mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_MASK_ENABLE, BSW_INA226_ALERT_MASK) != 0)
    {
        s_state = BSW_INA226_STATE_ERR;
        return BSW_INA226_ERR_I2C;
    }

    s_state = BSW_INA226_STATE_OK;
    return BSW_INA226_OK;
}

/* ========== 读取（独立读 V/P/I，取最近一次均值转换结果） ========== */
bsw_ina226_ret_t bsw_ina226_read(bsw_ina226_data_t *out)
{
    if (out == NULL)
    {
        return BSW_INA226_ERR_PARAM;
    }
    if (s_state == BSW_INA226_STATE_UNINIT)
    {
        return BSW_INA226_ERR_NOT_INIT;
    }

    /* 三次独立寄存器事务；任一失败都终止本轮，失败计数每轮最多增加一次。 */
    uint16_t busv_raw = 0U;
    uint16_t pwr_raw = 0U;
    uint16_t cur_raw_u = 0U;
    if (_read_reg16(INA226_REG_BUSV, &busv_raw) != 0
        || _read_reg16(INA226_REG_POWER, &pwr_raw) != 0
        || _read_reg16(INA226_REG_CURRENT, &cur_raw_u) != 0)
    {
        /* 连续失败计数：达到阈值才置 ERR 离线（避免单次抖动误判） */
        if (s_consec_err < BSW_INA226_MAX_CONSEC_ERR)
        {
            s_consec_err++;
        }
        if (s_consec_err >= BSW_INA226_MAX_CONSEC_ERR && s_state != BSW_INA226_STATE_ERR)
        {
            s_state = BSW_INA226_STATE_ERR;
            /* 仅 OK→ERR 沿打一次，避免离线期间每次 read 刷屏 */
            bsw_log("[INA226] offline: %u consecutive I2C read failures\r\n",
                    (unsigned)s_consec_err);
        }
        return BSW_INA226_ERR_I2C;
    }
    /* ERR→OK 恢复沿：器件可能已掉电复位（CAL=0 → 电流/功率恒 0，M/E=0 → 告警全禁）
     * 或 init 曾失败（CAL 从未写入），必须重写 CAL+Config+Alert。本帧数据采于旧配置，
     * 作废；下帧在新配置下读取有效数据（避免忙等 35ms 均值窗）。 */
    if (s_state == BSW_INA226_STATE_ERR)
    {
        if (mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_CAL, INA226_CAL_VALUE) != 0
            || mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_CONFIG, INA226_CONFIG_VALUE) != 0
            || mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_ALERT_LIMIT, BSW_INA226_ALERT_LIMIT) != 0
            || mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_MASK_ENABLE, BSW_INA226_ALERT_MASK) != 0)
        {
            return BSW_INA226_ERR_I2C;   /* 配置失败：保持 ERR，下帧重试恢复 */
        }
        s_consec_err = 0U;
        s_state = BSW_INA226_STATE_OK;
        bsw_log("[INA226] recovered: CAL/Config/Alert rewritten\r\n");
        return BSW_INA226_ERR_I2C;       /* 本帧作废，下帧取新配置数据 */
    }
    s_consec_err = 0U;

    /* Current 寄存器为 16 位二进制补码，先保位再解释符号。 */
    int16_t cur_raw = (int16_t)cur_raw_u;

    /* 物理量换算（整数精确运算，中间量均无溢出）：
     *   BusV LSB 1.25mV → mV：raw×5/4（≤327675）
     *   Current LSB 250µA=0.25mA → mA：raw/4（±8192）
     *   Power LSB 6.25mW → mW：raw×25/4（≤1638375） */
    s_cached.bus_voltage_mv = (uint32_t)busv_raw * 5U / 4U;
    s_cached.current_ma     = (int32_t)cur_raw / 4;
    s_cached.power_mw       = (uint32_t)pwr_raw * 25U / 4U;
    s_cached.timestamp      = (s_tick_fn != 0) ? s_tick_fn() : 0U;
    s_cached.state          = BSW_INA226_STATE_OK;
    s_has_cached            = 1U;

    /* ALERT 引脚采样（PB2，开漏低有效）：告警时读 Mask/Enable 取 AFF/OVF 标志。
     * 引脚电平权威；标志读失败不废测量数据，置 0xFFFF 哨兵供上层区分
     * （正常读回必含已使能的告警位，不可能为 0xFFFF）。 */
    uint8_t alert = (mcal_gpio_read(GPIO_PIN_INA226_ALERT) == GPIO_LOW) ? 1U : 0U;
    uint16_t flags = 0U;
    if (alert != 0U)
    {
        uint16_t me_raw = 0U;
        flags = (_read_reg16(INA226_REG_MASK_ENABLE, &me_raw) == 0) ? me_raw : 0xFFFFU;
    }
    /* 边沿日志：仅告警产生/解除沿各打一次，避免持续告警期间刷屏 */
    if (alert != 0U && s_alert_prev == 0U)
    {
        bsw_log("[INA226] ALERT asserted: ME=0x%04X\r\n", (unsigned)flags);
    }
    else if (alert == 0U && s_alert_prev != 0U)
    {
        bsw_log("[INA226] ALERT deasserted\r\n");
    }
    s_alert_prev          = alert;
    s_cached.alert_active = alert;
    s_cached.alert_flags  = flags;

    *out    = s_cached;
    s_state = BSW_INA226_STATE_OK;
    return BSW_INA226_OK;
}

/* ========== 缓存读取 ========== */
bsw_ina226_ret_t bsw_ina226_get_cached(bsw_ina226_data_t *out)
{
    if (out == NULL)
    {
        return BSW_INA226_ERR_PARAM;
    }
    if (s_has_cached == 0U)
    {
        return BSW_INA226_ERR_NOT_INIT;
    }
    *out = s_cached;
    return BSW_INA226_OK;
}

/* ========== 在线状态 ========== */
int bsw_ina226_is_online(void)
{
    return (s_state == BSW_INA226_STATE_OK) ? 1 : 0;
}
