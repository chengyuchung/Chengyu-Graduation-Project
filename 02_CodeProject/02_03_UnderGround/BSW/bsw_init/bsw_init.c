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
#include "bsw_power_ctrl.h"
#include "bsw_ad9833.h"
#include "bsw_adc_ringbuf.h"
#include "bsw_bfsk_mod.h"
#include "bsw_bfsk_demod.h"
#include "bsw_freq_storage.h"

#include "mcal_i2c.h"           /* I2C_ID_1 宏 */

void bsw_init_all(void)
{
    /* BSW 传感器驱动需要时间戳 → 注入 HAL_GetTick 入口（CubeMX 约定） */
    bsw_ds18b20_set_tick_source(HAL_GetTick);
    bsw_bmp280_set_tick_source(HAL_GetTick);

    /* 电源控制模块初始化（管理继电器、功放等所有电源开关）
     * 必须在所有需要供电的外设初始化之前调用！
     * 初始化后所有通道默认关闭（安全上电） */
    bsw_power_ctrl_init();

    /* BMP280 初始化（地址 0x76，SDO 拉低；如硬件 SDO 接 VDD 改为 0x77） */
    bsw_bmp280_init(I2C_ID_1, BSW_BMP280_I2C_ADDR_0x76);

    /* AD9833 初始化（板上 MCLK = 25 MHz，FSYNC = PC4）
     * 必须在 mcal_spi_init(SPI_ID_1) 之后调用（依赖 SPI1 句柄） */
    bsw_ad9833_init(25000000U);

    /* 5V 母线上电（此时外设全部初始化完毕） */
    bsw_power_ctrl_on(POWER_CH_RELAY);

    /* ADC1 环形缓冲区采集启动（必须在 5V 稳态下开始，避免上电尖峰污染前 40 ms 窗口）
     * 启动后 ~51 ms 环形 buffer 一圈采样满（约 4 次协议窗口叠加），
     * 之后上层方可信任 snapshot() 返回值。 */
    bsw_adc_ringbuf_init();

    /* 通信链路底层模块（注册定时器回调 + 状态机复位，须在状态机首次进入前就绪） */
    (void)bsw_bfsk_mod_init();
    (void)bsw_bfsk_demod_init();

    /* Flash 频点存储（本机地址频点掉电持久化） */
    bsw_freq_storage_init();
}
