/**
 * @file    mcal_i2c.c
 * @brief   I2C 驱动 - MCAL 层实现
 * @note    原 main.c 的 MX_I2C1_Init() 已移植到本文件
 *          - I2C1: 7-bit 地址模式，时序 0x10D19CE4（BMP280 / INA226 共用）
 *          - 引脚: PB8=SCL, PB9=SDA
 */

#include "mcal_i2c.h"
#include "mcal_timer.h"   /* mcal_timer_delay_us：总线恢复位 bang 时序 */

extern void Error_Handler(void);

/* ========== 传输超时 ==========
 * 有限超时：BMP280 单次寄存器/突发读正常 <10ms，100ms 足够覆盖正常传输，
 * 又能在 I2C 总线挂死时快速收敛，避免 Sensor 任务被无限阻塞。 */
#define MCAL_I2C_XFER_TIMEOUT_MS  100U

/* ========== 内部句柄 ========== */
static I2C_HandleTypeDef s_hi2c1;

/* ========== Getter ========== */
I2C_HandleTypeDef *mcal_i2c_get_handle1(void) { return &s_hi2c1; }

/* ========== HAL I2C MSP 重写 ========== */
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if (hi2c == &s_hi2c1) {
        /* I2C1 内核时钟必须使能，否则寄存器写入无效、BMP280 每次传输 100ms 超时失败 */
        __HAL_RCC_I2C1_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        GPIO_InitStruct.Pin       = GPIO_PIN_8 | GPIO_PIN_9;   /* PB8=SCL, PB9=SDA */
        GPIO_InitStruct.Mode      = GPIO_MODE_AF_OD;
        GPIO_InitStruct.Pull      = GPIO_NOPULL;              /* 外部上拉 */
        GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    }
}

/* ================================================================ */
/*              原 MX_I2C1_Init 内容（移植）                          */
/* ================================================================ */
static void _i2c1_init(void)
{
    s_hi2c1.Instance              = I2C1;
    s_hi2c1.Init.Timing           = 0x10D19CE4;
    s_hi2c1.Init.OwnAddress1      = 0;
    s_hi2c1.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    s_hi2c1.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    s_hi2c1.Init.OwnAddress2      = 0;
    s_hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    s_hi2c1.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    s_hi2c1.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&s_hi2c1) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_I2CEx_ConfigAnalogFilter(&s_hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_I2CEx_ConfigDigitalFilter(&s_hi2c1, 0) != HAL_OK) {
        Error_Handler();
    }
}

/* ================================================================ */
/*                           总线恢复                                 */
/* ================================================================ */

/**
 * @brief I2C1 总线恢复（传输失败后调用）
 * @details 从机可能在被打断的读传输中拉住 SDA 不放，导致后续所有传输超时。
 *          标准恢复流程：禁外设（PE=0 复位内部状态机）→ SCL/SDA 切 GPIO 开漏
 *          → 最多 9 个 SCL 时钟把从机残留位移 out → STOP → 重初始化外设。
 *          仅 Sensor 任务上下文调用（BMP280/INA226 均仅 Sensor 任务访问），无跨任务竞态。
 *          尽力而为：重初始化失败不致命，后续传输会再次失败并重新触发恢复。
 */
static void _i2c1_bus_recover(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* 1) 禁外设：PE=0 复位 I2C 内部状态机、清 BUSY，释放总线控制 */
    __HAL_I2C_DISABLE(&s_hi2c1);

    /* 2) SCL/SDA 切 GPIO 开漏（外部上拉），先释放两线 */
    gpio.Pin   = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    mcal_timer_delay_us(5U);

    /* 3) SDA 仍被拉低时：最多 9 个 SCL 时钟让从机移完残留位 */
    for (uint8_t i = 0U; i < 9U; i++) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET) {
            break;   /* SDA 已释放 */
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        mcal_timer_delay_us(5U);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        mcal_timer_delay_us(5U);
    }

    /* 4) 产生 STOP：SCL 低时拉低 SDA → SCL 拉高 → SDA 上升沿 = STOP，总线回空闲 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    mcal_timer_delay_us(5U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    mcal_timer_delay_us(5U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    mcal_timer_delay_us(5U);

    /* 5) 重初始化：DeInit 清句柄态，Init 重配时序/滤波器，MspInit 恢复引脚 AF4 */
    (void)HAL_I2C_DeInit(&s_hi2c1);
    if (HAL_I2C_Init(&s_hi2c1) == HAL_OK) {
        (void)HAL_I2CEx_ConfigAnalogFilter(&s_hi2c1, I2C_ANALOGFILTER_ENABLE);
        (void)HAL_I2CEx_ConfigDigitalFilter(&s_hi2c1, 0);
    }
}

/* ================================================================ */
/*                           公共接口实现                              */
/* ================================================================ */
void mcal_i2c_init(uint8_t id)
{
    switch (id) {
        case I2C_ID_1: _i2c1_init(); break;
        default: break;
    }
}

int mcal_i2c_write_reg(uint8_t id, uint8_t dev_addr, uint8_t reg, uint8_t data)
{
    I2C_HandleTypeDef *hi2c = NULL;
    switch (id) {
        case I2C_ID_1: hi2c = &s_hi2c1; break;
        default: return -1;
    }
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(hi2c, dev_addr << 1, reg,
                                             I2C_MEMADD_SIZE_8BIT,
                                             &data, 1, MCAL_I2C_XFER_TIMEOUT_MS);
    if (st != HAL_OK) {
        _i2c1_bus_recover();
        return -1;
    }
    return 0;
}

int mcal_i2c_write_reg16(uint8_t id, uint8_t dev_addr, uint8_t reg, uint16_t data)
{
    I2C_HandleTypeDef *hi2c = NULL;
    switch (id) {
        case I2C_ID_1: hi2c = &s_hi2c1; break;
        default: return -1;
    }
    /* INA226 等 16 位寄存器器件：高字节在前（MSB first） */
    uint8_t buf[2] = { (uint8_t)(data >> 8), (uint8_t)(data & 0xFFU) };
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(hi2c, dev_addr << 1, reg,
                                             I2C_MEMADD_SIZE_8BIT,
                                             buf, 2, MCAL_I2C_XFER_TIMEOUT_MS);
    if (st != HAL_OK) {
        _i2c1_bus_recover();
        return -1;
    }
    return 0;
}

uint8_t mcal_i2c_read_reg(uint8_t id, uint8_t dev_addr, uint8_t reg)
{
    I2C_HandleTypeDef *hi2c = NULL;
    switch (id) {
        case I2C_ID_1: hi2c = &s_hi2c1; break;
        default: return 0;
    }
    uint8_t val = 0;
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(hi2c, dev_addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
                                            &val, 1, MCAL_I2C_XFER_TIMEOUT_MS);
    if (st != HAL_OK) {
        _i2c1_bus_recover();
        return 0;
    }
    return val;
}

int mcal_i2c_read_buf(uint8_t id, uint8_t dev_addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    I2C_HandleTypeDef *hi2c = NULL;
    switch (id) {
        case I2C_ID_1: hi2c = &s_hi2c1; break;
        default: return -1;
    }
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(hi2c, dev_addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
                                            buf, len, MCAL_I2C_XFER_TIMEOUT_MS);
    if (st != HAL_OK) {
        _i2c1_bus_recover();
        return -1;
    }
    return 0;
}
