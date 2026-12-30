/**
 * @file    mcal_gpio.h
 * @brief   GPIO 驱动 - MCAL 层
 * @note    统一 GPIO 读写接口，供功放/DS18B20/LED 等使用
 */

#ifndef MCAL_GPIO_H
#define MCAL_GPIO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ========== 宏定义：引脚编号（按项目实际分配） ========== */
#define GPIO_PIN_AMP_EN        0    /* 功放使能 */
#define GPIO_PIN_DS18B20       1    /* DS18B20 单总线数据脚 */
#define GPIO_PIN_LED_LISTEN    2    /* LED1：扫频监听态指示灯（PB5，常亮） */
#define GPIO_PIN_LED_RESERVED  3    /* LED2：预留（PB4，原预链接子状态指示已取消，保持熄灭） */
#define GPIO_PIN_LED_LINK      4    /* LED3：工作态指示灯（PB3，常亮） */
#define GPIO_PIN_LED_SCAN      5    /* LED4：扫频模式指示灯（PD2，常亮） */
#define GPIO_PIN_LED_ERROR     6    /* LED5：故障模式指示灯（PC12，常亮） */
#define GPIO_PIN_AD9833_FSYNC  7    /* PC4 - 预留：AD9833 备用方案片选 */
#define GPIO_PIN_PA_POWER      8    /* 功率放大器电源控制（PC8） */
#define GPIO_PIN_AP_ERRO       9    /* 功放故障检测输入（PC7，TPA3116D2 FAULTZ：高=正常/低=故障） */
#define GPIO_PIN_INA226_ALERT  10   /* 电量计告警检测输入（PB2，INA226 ALERT：高=正常/低=告警） */
#define GPIO_PIN_TR_CTL        11   /* PE0 收发切换 TR_CTL：高=调制/发射(先于功放)，低(默认)=解调/接收 */

/* ========== 宏定义：电平 ========== */
#define GPIO_LOW   0U
#define GPIO_HIGH  1U

/* ========== 函数声明 ========== */

/**
 * @brief   GPIO 初始化
 * @note    在 CubeMX 生成后调用，配置各引脚模式
 */
void mcal_gpio_init(void);

/**
 * @brief   设置引脚电平
 * @param   pin   引脚编号
 * @param   level GPIO_LOW / GPIO_HIGH
 */
void mcal_gpio_write(uint8_t pin, uint8_t level);

/**
 * @brief   读取引脚电平
 * @param   pin   引脚编号
 * @retval  GPIO_LOW / GPIO_HIGH
 */
uint8_t mcal_gpio_read(uint8_t pin);

/**
 * @brief   配置引脚为输出
 * @param   pin   引脚编号
 */
void mcal_gpio_set_output(uint8_t pin);

/**
 * @brief   配置引脚为开漏输出（1-Wire 等总线使用）
 * @param   pin   引脚编号
 * @note    开漏 + 内部上拉，可避免多设备总线冲突
 *          DS18B20 等 1-Wire 设备必须使用此模式
 */
void mcal_gpio_set_output_od(uint8_t pin);

/**
 * @brief   配置引脚为输入
 * @param   pin   引脚编号
 */
void mcal_gpio_set_input(uint8_t pin);

#ifdef __cplusplus
}
#endif

#endif /* MCAL_GPIO_H */
