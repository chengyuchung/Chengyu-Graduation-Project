/**
 * @file    mcal_gpio.c
 * @brief   GPIO 驱动 - MCAL 层实现
 * @note    本工程无 CubeMX 生成的 MX_GPIO_Init()，输出引脚由 mcal_gpio_init()
 *          手动初始化，向上提供统一引脚编号接口
 */

#include "mcal_gpio.h"

/* ========== CubeMX 引脚映射表 ========== */
/* 索引 = mcal_gpio.h 中的 GPIO_PIN_xxx 编号 */
typedef struct {
    GPIO_TypeDef *port;  /* GPIO 端口 */
    uint16_t      pin;   /* 引脚号 (GPIO_PIN_x) */
} gpio_pin_map_t;

static const gpio_pin_map_t s_gpio_map[] = {
    [GPIO_PIN_AMP_EN]        = {0,                            0},                      /* 预留，BFSK 模块定义 */
    [GPIO_PIN_DS18B20]       = {DS18B20_GPIO_Port,            DS18B20_Pin},            /* PA2  */
    [GPIO_PIN_LED_LISTEN]    = {GPIOB,                        GPIO_PIN_5},             /* PB5 LED1：扫频监听态 */
    [GPIO_PIN_LED_RESERVED]  = {GPIOB,                        GPIO_PIN_4},             /* PB4 LED2：预留（保持熄灭） */
    [GPIO_PIN_LED_LINK]      = {GPIOB,                        GPIO_PIN_3},             /* PB3 LED3：工作态 */
    [GPIO_PIN_LED_SCAN]      = {GPIOD,                        GPIO_PIN_2},             /* PD2 LED4：扫频模式 */
    [GPIO_PIN_LED_ERROR]     = {GPIOC,                        GPIO_PIN_12},            /* PC12 LED5：故障模式 */
    [GPIO_PIN_AD9833_FSYNC]  = {AD9833_FSYNC_GPIO_Port,       AD9833_FSYNC_Pin},       /* PC4 预留：AD9833 备用方案 */
    [GPIO_PIN_PA_POWER]      = {GPIOC,                        GPIO_PIN_8},             /* PC8 功率放大器电源控制 */
    [GPIO_PIN_AP_ERRO]       = {GPIOC,                        GPIO_PIN_7},             /* PC7 功放故障检测输入（FAULTZ） */
    [GPIO_PIN_INA226_ALERT]  = {GPIOB,                        GPIO_PIN_2},             /* PB2 电量计告警检测输入（ALERT） */
    [GPIO_PIN_TR_CTL]        = {GPIOE,                        GPIO_PIN_0},             /* PE0 收发切换 TR_CTL（K1 线圈经 Q3） */
};

/* ========== 引脚数量 ========== */
#define GPIO_PIN_COUNT (sizeof(s_gpio_map) / sizeof(s_gpio_map[0]))

/* ========== 内部辅助 ========== */
static GPIO_PinState _to_hal_level(uint8_t level)
{
    return (level == GPIO_HIGH) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

/* ================================================================ */
/*                           公共接口实现                            */
/* ================================================================ */

void mcal_gpio_init(void)
{
    /* 本工程无 CubeMX 生成的 MX_GPIO_Init()，输出引脚在此手动初始化（默认低，安全上电），输入引脚在此配置模式 */
    
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    /* 端口时钟使能：GPIOA（DS18B20/PA2，mcal_ow 动态切换模式）、
       GPIOC（PC8 功放电源 / PC7 故障检测 / PC12 故障 LED） */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    
    /* PC8（功率放大器电源控制）：CubeMX 未配置，需要手动初始化 */
    GPIO_InitStruct.Pin   = GPIO_PIN_8;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);  /* 初始状态：功放断电 */

    /* PC7（AP_ERRO 功放故障检测）：输入。TPA3116D2 FAULTZ 为开漏输出，
       板载 R25 10kΩ 上拉到 3.3V，无需内部上下拉；高=正常，低=故障 */
    GPIO_InitStruct.Pin   = GPIO_PIN_7;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    
    /* PC12（LED_ERROR 故障指示灯）：CubeMX 未配置，需要手动初始化 */
    GPIO_InitStruct.Pin   = GPIO_PIN_12;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_12, GPIO_PIN_RESET);
    
    /* PB3/PB5（在用 LED）+ PB4（LED2 预留）：CubeMX 可能只配置了 PB5，手动全部初始化为输出低 */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitStruct.Pin   = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);

    /* PB2（INA226_ALERT 电量计告警检测）：输入。INA226 ALERT 为开漏输出，
       板载 R23 10kΩ 上拉到 3.3V，无需内部上下拉；高=正常，低=告警 */
    GPIO_InitStruct.Pin   = GPIO_PIN_2;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    
    /* PD2（LED_SCAN 扫频指示灯）：CubeMX 未配置，需要手动初始化 */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitStruct.Pin   = GPIO_PIN_2;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET);

    /* PE0（TR_CTL 收发切换控制）：推挽输出，初始低=接收态（安全上电）。
       高=调制/发射通路（须先于功放使能 PC8 置高），低=解调/接收通路。
       板载 R46 下拉保证复位/高阻期低电平；经 NMOS Q3 驱动 K1 线圈。 */
    __HAL_RCC_GPIOE_CLK_ENABLE();
    GPIO_InitStruct.Pin   = GPIO_PIN_0;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_RESET);
}

void mcal_gpio_write(uint8_t pin, uint8_t level)
{
    if (pin >= GPIO_PIN_COUNT) return;
    if (s_gpio_map[pin].port == 0) return;  /* 未定义引脚 */

    HAL_GPIO_WritePin(s_gpio_map[pin].port,
                      s_gpio_map[pin].pin,
                      _to_hal_level(level));
}

uint8_t mcal_gpio_read(uint8_t pin)
{
    if (pin >= GPIO_PIN_COUNT) return 0;
    if (s_gpio_map[pin].port == 0) return 0;  /* 未定义引脚 */

    GPIO_PinState state = HAL_GPIO_ReadPin(s_gpio_map[pin].port,
                                           s_gpio_map[pin].pin);
    return (state == GPIO_PIN_SET) ? GPIO_HIGH : GPIO_LOW;
}

void mcal_gpio_set_output(uint8_t pin)
{
    /* DS18B20 需要动态切换输入/输出模式 */
    /* 其他引脚由 CubeMX 配置，MCAL 层不需要重复设置 */
    if (pin >= GPIO_PIN_COUNT) return;
    if (s_gpio_map[pin].port == 0) return;

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin   = s_gpio_map[pin].pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(s_gpio_map[pin].port, &GPIO_InitStruct);
}

void mcal_gpio_set_output_od(uint8_t pin)
{
    if (pin >= GPIO_PIN_COUNT) return;
    if (s_gpio_map[pin].port == 0) return;

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin   = s_gpio_map[pin].pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;  /* 开漏：1-Wire 总线必须 */
    GPIO_InitStruct.Pull  = GPIO_PULLUP;          /* 内部上拉，总线空闲时为高 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(s_gpio_map[pin].port, &GPIO_InitStruct);
}

void mcal_gpio_set_input(uint8_t pin)
{
    if (pin >= GPIO_PIN_COUNT) return;
    if (s_gpio_map[pin].port == 0) return;

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin   = s_gpio_map[pin].pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;  /* DS18B20 需要上拉 */

    HAL_GPIO_Init(s_gpio_map[pin].port, &GPIO_InitStruct);
}
