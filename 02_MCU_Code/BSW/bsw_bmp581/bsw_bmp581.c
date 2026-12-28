/**
 * @file    bsw_bmp581.c
 * @brief   BMP581 气压/温度传感器 - BSW 层实现（替代原 BMP280）
 *
 * 本文件包含所有 BMP581 协议逻辑：
 *   - 寄存器读/写（基于 mcal_i2c）
 *   - 上电自检（CHIP_ID / STATUS.nvm_rdy / INT_STATUS.por，手册 §4.3.9）
 *   - 定点数据换算（器件内部已补偿，无需 BMP280 式补偿算法）：
 *       温度 signed24 小数16位 → °C = raw/65536（手册 §7.11~7.13）
 *       压力 signed24 小数6位  → Pa = raw/64   （手册 §7.14~7.16）
 *
 * BSW 层职责（与 bsw_ina226 同构）：
 *   - 设备在线状态机
 *   - 最近一次有效数据缓存
 *   - 连续失败计数 → 自动标记离线
 *   - 时间戳注入（与平台解耦）
 *
 * 注：MCAL 层只提供 mcal_i2c_* 的寄存器读写原语。
 *     mcal_i2c_read_buf() 返回 0=成功/-1=失败（100ms 有限超时），
 *     read 连续失败 ≥ BSW_BMP581_MAX_CONSEC_ERR 置 ERR 离线；
 *     ERR 态仍尝试读取作恢复探测，成功自动回 OK。
 */

#include "bsw_bmp581.h"
#include "mcal_i2c.h"
#include "mcal_timer.h"   /* mcal_timer_delay_ms：软复位后等待 t_soft_res */
#include "bsw_log.h"
#include <stddef.h>

/* ========== BMP581 寄存器地址 ========== */
#define BMP581_REG_CHIP_ID        0x01U
#define BMP581_REG_INT_STATUS     0x27U   /* 清读：por(bit4)=POR/软复位完成 */
#define BMP581_REG_STATUS         0x28U   /* nvm_rdy(bit1) / nvm_err(bit2) */
#define BMP581_REG_TEMP_XLSB      0x1DU   /* 突发读起点：T(3字节)+P(3字节)，地址自动递增 */
#define BMP581_REG_OSR_CONFIG     0x36U   /* press_en(bit6) osr_p(bit5:3) osr_t(bit2:0) */
#define BMP581_REG_ODR_CONFIG     0x37U   /* deep_dis(bit7) odr(bit6:2) pwr_mode(bit1:0) */
#define BMP581_REG_CMD            0x7EU
#define BMP581_CMD_SOFT_RESET     0xB6U   /* 软复位魔数（手册 §7.36） */

/* ========== 配置（采样/工作模式） ==========
 * OSR：press_en=1 使能压力测量（温度恒测），osr_p=0b010 ×4 标准分辨率，
 *      osr_t=0b000 ×1（手册 §7.33；1Hz ODR 下远低于最大 ODR 限制，配置有效）。
 * ODR：deep_dis=1 禁止深度待机（与复位默认一致，避免深待机唤醒时序），
 *      odr=0x1C → 1.000Hz（手册 §7.34 ODR 表），pwr_mode=0b01 NORMAL 模式。
 *      NORMAL 模式按 ODR 周期测量，数据寄存器随时可读，替代 BMP280 的
 *      normal+1s 待机节奏。IIR 滤波保持复位默认 bypass（DSP_IIR=0x00）。
 * 配置寄存器仅 STANDBY 态可写（手册 §4.3.8）：软复位后器件处于 STANDBY，
 * 先写 OSR 再写 ODR（含模式切换），一次写入完成配置+启动。
 */
#define BMP581_OSR_CONFIG_VALUE   0x50U   /* press_en | osr_p=2(×4)<<3 | osr_t=0 */
#define BMP581_ODR_CONFIG_VALUE   0xF1U   /* deep_dis | odr=0x1C(1Hz)<<2 | pwr_mode=1(NORMAL) */

/* ========== 内部状态 ========== */
static uint8_t              s_i2c_id      = 0U;
static uint8_t              s_dev_addr    = BSW_BMP581_I2C_ADDR_0x46;

static bsw_bmp581_state_t   s_state       = BSW_BMP581_STATE_UNINIT;
static uint8_t              s_consec_err  = 0U;    /* 连续读失败计数（达阈置 ERR 离线） */
static bsw_bmp581_data_t    s_cached      = {0};
static uint8_t              s_has_cached  = 0U;
static bsw_bmp581_tick_fn   s_tick_fn     = 0;

/* ========== 24-bit 有符号拼装 ==========
 * 数据寄存器小端（XLSB/LSB/MSB），signed24 需符号扩展到 int32。
 */
static int32_t bmp581_raw24(const uint8_t *b)
{
    int32_t v = (int32_t)((uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16));
    if ((v & 0x800000L) != 0L) {
        v -= 0x1000000L;
    }
    return v;
}

/* ================================================================ */
/*                           公共接口实现                              */
/* ================================================================ */

void bsw_bmp581_set_tick_source(bsw_bmp581_tick_fn fn)
{
    s_tick_fn = fn;   /* 允许传 NULL，等效于不启用 timestamp */
}

bsw_bmp581_ret_t bsw_bmp581_init(uint8_t i2c_id, uint8_t dev_addr_7bit)
{
    uint8_t chip_id;
    uint8_t status;
    uint8_t int_status;

    /* 保存配置 */
    s_i2c_id     = i2c_id;
    s_dev_addr   = dev_addr_7bit;
    s_state      = BSW_BMP581_STATE_UNINIT;
    s_has_cached = 0U;
    s_consec_err = 0U;

    /* 1) 软复位：回到 STANDBY 并清除上次运行残留配置（热重启场景）。
     * 注意：手册 §7.36 明确 I2C 写 CMD 复位时器件不回 ACK，
     * mcal_i2c_write_reg 会报失败，此处必须忽略返回值，
     * 复位是否生效由后续 CHIP_ID/STATUS 自检判定。 */
    (void)mcal_i2c_write_reg(s_i2c_id, s_dev_addr, BMP581_REG_CMD,
                             BMP581_CMD_SOFT_RESET);
    mcal_timer_delay_ms(3U);   /* t_soft_res=2ms（手册表1）+ 1ms 裕量 */

    /* 2) 上电自检（手册 §4.3.9）：CHIP_ID 非 0 且匹配 */
    chip_id = mcal_i2c_read_reg(s_i2c_id, s_dev_addr, BMP581_REG_CHIP_ID);
    if (chip_id != BSW_BMP581_CHIP_ID_EXPECTED) {
        /* mcal_i2c_read_reg 不返回 status，无应答时通常返回 0，
         * 这里统一归到 ERR_CHIP_ID（含"未应答"语义） */
        s_state = BSW_BMP581_STATE_ERR;
        return BSW_BMP581_ERR_CHIP_ID;
    }

    /* 3) STATUS：nvm_rdy=1 且 nvm_err=0（NVM 校准数据已加载） */
    status = mcal_i2c_read_reg(s_i2c_id, s_dev_addr, BMP581_REG_STATUS);
    if (((status & 0x02U) == 0U) || ((status & 0x04U) != 0U)) {
        s_state = BSW_BMP581_STATE_ERR;
        return BSW_BMP581_ERR_STATUS;
    }

    /* 4) INT_STATUS.por=1：POR/软复位完成（清读，读后标志清除） */
    int_status = mcal_i2c_read_reg(s_i2c_id, s_dev_addr, BMP581_REG_INT_STATUS);
    if ((int_status & 0x10U) == 0U) {
        s_state = BSW_BMP581_STATE_ERR;
        return BSW_BMP581_ERR_STATUS;
    }

    /* 5) STANDBY 态写 OSR_CONFIG：使能压力、压力×4、温度×1 */
    if (mcal_i2c_write_reg(s_i2c_id, s_dev_addr, BMP581_REG_OSR_CONFIG,
                           BMP581_OSR_CONFIG_VALUE) != 0) {
        s_state = BSW_BMP581_STATE_ERR;
        return BSW_BMP581_ERR_I2C;
    }

    /* 6) 写 ODR_CONFIG：1Hz ODR + 切 NORMAL 模式（配置已就位，首次测量随即启动） */
    if (mcal_i2c_write_reg(s_i2c_id, s_dev_addr, BMP581_REG_ODR_CONFIG,
                           BMP581_ODR_CONFIG_VALUE) != 0) {
        s_state = BSW_BMP581_STATE_ERR;
        return BSW_BMP581_ERR_I2C;
    }

    /* 初始化成功 */
    s_state      = BSW_BMP581_STATE_OK;
    s_has_cached = 0U;
    return BSW_BMP581_OK;
}

bsw_bmp581_ret_t bsw_bmp581_read(bsw_bmp581_data_t *out)
{
    uint8_t raw[6] = {0};
    int32_t raw_t, raw_p;
    int64_t centi;
    int32_t pa;

    if (out == NULL) {
        return BSW_BMP581_ERR_PARAM;
    }
    if (s_state == BSW_BMP581_STATE_UNINIT) {
        return BSW_BMP581_ERR_NOT_INIT;
    }

    /* 突发读 6 字节：temperature(3) + pressure(3)，起始 0x1D，地址自动递增。
     * NORMAL 模式数据寄存器持续更新，无需触发测量。
     * 注：不校验物理量范围，井下温压可能远超商业级（可超 1100 hPa / 85°C）
     * ERR 态不拦截：本次读取即恢复探测，成功自动回 OK */
    if (mcal_i2c_read_buf(s_i2c_id, s_dev_addr, BMP581_REG_TEMP_XLSB, raw, 6) != 0) {
        if (++s_consec_err >= BSW_BMP581_MAX_CONSEC_ERR) {
            /* 仅 OK→ERR 离线沿打一条，避免离线期每次重试刷屏 */
            if (s_state != BSW_BMP581_STATE_ERR) {
                bsw_log("[BMP581] offline: %u consecutive I2C read failures\r\n",
                        (unsigned)s_consec_err);
            }
            s_state = BSW_BMP581_STATE_ERR;
        }
        return BSW_BMP581_ERR_I2C;
    }
    s_consec_err = 0U;

    /* ERR→OK 恢复沿：器件可能已掉电复位（回到 STANDBY 且 press_en=0，
     * 数据停更），重跑完整 init（软复位+自检+OSR/ODR 配置）。
     * 本帧数据采于旧状态，作废；init 后首转换需数 ms，下帧读取有效数据。 */
    if (s_state == BSW_BMP581_STATE_ERR)
    {
        if (bsw_bmp581_init(s_i2c_id, s_dev_addr) != BSW_BMP581_OK)
        {
            return BSW_BMP581_ERR_I2C;   /* init 失败已置 ERR，下帧重试 */
        }
        bsw_log("[BMP581] recovered: re-initialized\r\n");
        return BSW_BMP581_ERR_I2C;       /* 本帧作废，下帧取新数据 */
    }

    /* 拼装 signed24 并换算（器件内部已补偿，直接定点换算） */
    raw_t = bmp581_raw24(&raw[0]);
    raw_p = bmp581_raw24(&raw[3]);

    /* 温度：°C = raw/65536 → ×0.01°C = raw*100/65536（四舍五入，int64 防溢出） */
    centi = ((int64_t)raw_t * 100 + ((raw_t >= 0) ? 32768 : -32768)) / 65536;
    out->temperature_centi_c = (int32_t)centi;

    /* 压力：Pa = raw/64（四舍五入）。负压原始值物理上不可能（绝对压力），
     * 钳位到 0 避免 uint32 回绕出巨值，有效性由 App 层判定。 */
    pa = (int32_t)(((int64_t)raw_p + 32) / 64);
    out->pressure_pa = (pa > 0) ? (uint32_t)pa : 0U;

    out->timestamp = (s_tick_fn != 0) ? s_tick_fn() : 0U;
    out->state     = BSW_BMP581_STATE_OK;

    /* 更新缓存 + 标记在线 */
    s_cached     = *out;
    s_has_cached = 1U;
    s_state      = BSW_BMP581_STATE_OK;

    return BSW_BMP581_OK;
}

bsw_bmp581_ret_t bsw_bmp581_get_cached(bsw_bmp581_data_t *out)
{
    if (out == NULL) {
        return BSW_BMP581_ERR_PARAM;
    }
    if (s_has_cached == 0U) {
        return BSW_BMP581_ERR_NOT_INIT;
    }
    *out = s_cached;
    return BSW_BMP581_OK;
}

int bsw_bmp581_is_online(void)
{
    return (s_state == BSW_BMP581_STATE_OK) ? 1 : 0;
}
