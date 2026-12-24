/**
 * @file    bsw_init.c
 * @brief   BSW 层初始化聚合实现
 *
 * 将原 app_main_init() 中的 BSW 模块初始化收敛到本层，
 * 消除 APP 层对 BSW 的跨层编排。顺序与参数必须保持原样。
 */

#include "bsw_init.h"

#include "main.h"               /* HAL_GetTick（时间戳注入，CubeMX 约定） */

#include "bsw_ds18b20.h"
#include "bsw_bmp280.h"
#include "bsw_ina226.h"
#include "bsw_power_ctrl.h"
#include "bsw_dac_wave.h"
#include "bsw_adc_ringbuf.h"
#include "bsw_bfsk_mod.h"
#include "bsw_bfsk_demod.h"
#include "bsw_freq_storage.h"
#include "bsw_log.h"            /* 启动初始化失败诊断 */

#include "mcal_i2c.h"           /* I2C_ID_1 宏 */

void bsw_init_all(void)
{
    /* 日志服务初始化（创建跨任务打印互斥量，先于任何 bsw_log 与调度器启动） */
    bsw_log_init();

    /* BSW 传感器驱动需要时间戳 → 注入 HAL_GetTick 入口（CubeMX 约定） */
    bsw_ds18b20_set_tick_source(HAL_GetTick);
    bsw_bmp280_set_tick_source(HAL_GetTick);
    bsw_ina226_set_tick_source(HAL_GetTick);

    /* DS18B20 初始化（1-Wire 复位存在性检测；3.3V 常开域供电）
     * 失败不阻断启动：模块置离线态，app_sensor 按温度无效降级处理 */
    int ds18b20_ret = bsw_ds18b20_init();
    if (ds18b20_ret != DS18B20_OK)
    {
        bsw_log("[INIT] DS18B20 init failed ret=%d, offline at boot\r\n", ds18b20_ret);
    }

    /* 电源控制模块初始化（管理功放等电源开关）
     * 必须在所有需要供电的外设初始化之前调用！
     * 初始化后所有通道默认关闭（安全上电） */
    bsw_power_ctrl_init();

    /* BMP280 初始化（地址 0x76，SDO 拉低；如硬件 SDO 接 VDD 改为 0x77） */
    bsw_bmp280_ret_t bmp280_ret = bsw_bmp280_init(I2C_ID_1, BSW_BMP280_I2C_ADDR_0x76);
    if (bmp280_ret != BSW_BMP280_OK)
    {
        bsw_log("[INIT] BMP280 init failed ret=%d, offline at boot\r\n", (int)bmp280_ret);
    }

    /* INA226 初始化（地址 0x40，A0=A1=GND；VS=3.3V 常开域，VBUS=电池常接，
     * 与 BMP280 同 I2C1 总线同供电域，不依赖继电器）
     * 失败不阻断启动：模块置离线态，app_sensor 按电池无效降级处理 */
    bsw_ina226_ret_t ina226_ret = bsw_ina226_init(I2C_ID_1, BSW_INA226_I2C_ADDR_0x40);
    if (ina226_ret != BSW_INA226_OK)
    {
        bsw_log("[INIT] INA226 init failed ret=%d, offline at boot\r\n", (int)ina226_ret);
    }

    /* DAC 波形发生器初始化（STM32L476 内置 DAC1_CH1/PA4，替代外置 AD9833）
     * 必须在 mcal_dac_init() 之后调用（依赖 DAC/TIM4/DMA 句柄） */
    bsw_dac_wave_ret_t dac_wave_ret = bsw_dac_wave_init();
    if (dac_wave_ret != BSW_DAC_WAVE_OK)
    {
        bsw_log("[INIT] DAC wave init failed ret=%d, no TX carrier\r\n", (int)dac_wave_ret);
    }

    /* ADC1 环形缓冲区采集启动（5V 母线由硬件直供常开，继电器已取消，无需等待上电时序）
     * 启动后约一个容量时长（当前 512 点 / 1000Hz = 512ms）环形 buffer 一圈采样满，
     * 之后上层方可信任 snapshot() 返回值。 */
    bsw_adc_ringbuf_ret_t adc_ringbuf_ret = bsw_adc_ringbuf_init();
    if (adc_ringbuf_ret != BSW_ADC_RINGBUF_OK)
    {
        bsw_log("[INIT] ADC ringbuf init failed ret=%d, RX deaf\r\n", (int)adc_ringbuf_ret);
    }

    /* 通信链路底层模块（注册定时器回调 + 状态机复位，须在状态机首次进入前就绪） */
    (void)bsw_bfsk_mod_init();
    (void)bsw_bfsk_demod_init();

    /* Flash 频点存储（本机地址频点掉电持久化） */
    bsw_freq_storage_init();
}
