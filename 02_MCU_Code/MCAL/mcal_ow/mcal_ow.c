/**
 * @file    mcal_ow.c
 * @brief   1-Wire (单总线) 时序驱动 - MCAL 层实现
 * @note    严格遵循 Maxim/Dallas 1-Wire 时序规范：
 *          - Reset: 主机拉低 ≥480us，采样 15~60us 区段
 *          - Write 1: 拉低 ~6us 后释放
 *          - Write 0: 拉低 ~60us 后释放
 *          - Read:    拉低 ~6us 后释放，在 ~15us 处采样
 *
 *          使用开漏输出模式，避免多设备总线冲突。
 *
 *          时序敏感段（写/读 slot 的拉低→释放/采样、reset 的 presence 采样窗）
 *          用 PRIMASK 关中断保护（≤70µs，保存/恢复掩码支持嵌套）；
 *          reset 480µs 低脉冲与各 recovery 段不关中断（被拉长无副作用）。
 */

#include "mcal_ow.h"
#include "mcal_gpio.h"
#include "mcal_timer.h"

/* ========== 1-Wire 时序参数（单位：微秒） ========== */
#define OW_DELAY_US_RESET     480
#define OW_DELAY_US_PRESENCE  70
#define OW_DELAY_US_RECOVERY  410
#define OW_DELAY_US_WRITE1_L  6
#define OW_DELAY_US_WRITE1_H  64
#define OW_DELAY_US_WRITE0_L  60
#define OW_DELAY_US_WRITE0_H  10
#define OW_DELAY_US_READ_INIT 6
#define OW_DELAY_US_READ_SAMP 9
#define OW_DELAY_US_READ_END  55

/* ================================================================ */
/*                           公共接口实现                              */
/* ================================================================ */

ow_ret_t mcal_ow_reset(void)
{
    int presence;

    /* 主机发 reset 脉冲：拉低 480us。
     * 本段不关中断：规范要求 ≥480µs，被抢占拉长低脉冲反而更安全，
     * 避免 480µs 长关中断屏蔽解调/采样 ISR。 */
    mcal_gpio_set_output_od(GPIO_PIN_DS18B20);  /* 开漏输出 */
    mcal_gpio_write(GPIO_PIN_DS18B20, GPIO_LOW);
    mcal_timer_delay_us(OW_DELAY_US_RESET);

    /* 释放→presence 采样窗关中断：DS18B20 在释放后 15~60µs 拉低，
     * 采样点（~70µs）被抢占推迟会漏检 presence → 假 NO_DEVICE。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    mcal_gpio_set_input(GPIO_PIN_DS18B20);
    mcal_timer_delay_us(OW_DELAY_US_PRESENCE);

    presence = mcal_gpio_read(GPIO_PIN_DS18B20);

    __set_PRIMASK(primask);

    /* 等待时隙结束，再处理下一个动作（总线已释放，开中断） */
    mcal_timer_delay_us(OW_DELAY_US_RECOVERY);

    return (presence == 0) ? OW_OK : OW_ERR_NO_DEVICE;
}

void mcal_ow_write_bit(uint8_t bit)
{
    uint32_t recovery_us;

    /* 拉低→释放段关中断：write-1 低脉冲仅 ~6µs，被 ISR/同优先级时间片
     * 抢占拉宽 >15µs 会被 DS18B20 判为写 0。释放后 recovery 段总线靠
     * 上拉维持高，延长无副作用，开中断执行。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    mcal_gpio_set_output_od(GPIO_PIN_DS18B20);
    mcal_gpio_write(GPIO_PIN_DS18B20, GPIO_LOW);

    if (bit) {
        /* Write 1: 拉低 ~6us 后释放，靠上拉电阻维持高 */
        mcal_timer_delay_us(OW_DELAY_US_WRITE1_L);
        mcal_gpio_set_input(GPIO_PIN_DS18B20);
        recovery_us = OW_DELAY_US_WRITE1_H;
    } else {
        /* Write 0: 拉低 ~60us 全程 */
        mcal_timer_delay_us(OW_DELAY_US_WRITE0_L);
        mcal_gpio_set_input(GPIO_PIN_DS18B20);
        recovery_us = OW_DELAY_US_WRITE0_H;
    }

    __set_PRIMASK(primask);

    mcal_timer_delay_us(recovery_us);
}

uint8_t mcal_ow_read_bit(void)
{
    uint8_t bit;

    /* 拉低 init→释放→采样段关中断：采样点须在释放后 ~15µs 内，
     * 被抢占推迟会采到错误电平。采样后 recovery 开中断。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    mcal_gpio_set_output_od(GPIO_PIN_DS18B20);
    mcal_gpio_write(GPIO_PIN_DS18B20, GPIO_LOW);
    mcal_timer_delay_us(OW_DELAY_US_READ_INIT);   /* 拉低 ~6us */

    mcal_gpio_set_input(GPIO_PIN_DS18B20);        /* 释放 */
    mcal_timer_delay_us(OW_DELAY_US_READ_SAMP);   /* ~15us 处采样 */

    bit = mcal_gpio_read(GPIO_PIN_DS18B20);

    __set_PRIMASK(primask);

    mcal_timer_delay_us(OW_DELAY_US_READ_END);     /* 完成 slot */
    return bit;
}

void mcal_ow_write_byte(uint8_t data)
{
    for (uint8_t i = 0; i < 8; i++) {
        mcal_ow_write_bit(data & 0x01u);
        data >>= 1;
    }
}

uint8_t mcal_ow_read_byte(void)
{
    uint8_t data = 0;
    for (uint8_t i = 0; i < 8; i++) {
        data >>= 1;
        if (mcal_ow_read_bit()) {
            data |= 0x80u;
        }
    }
    return data;
}
