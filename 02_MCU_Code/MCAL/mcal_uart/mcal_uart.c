/**
 * @file    mcal_uart.c
 * @brief   UART 驱动 - MCAL 层实现
 * @note    原 main.c 的 MX_USART1_UART_Init() 已移植到本文件
 *          - USART1: 调试串口，默认 115200bps，TX:PA9 / RX:PA10
 *
 *          本层只提供字节流原语（putc/puts/write）；
 *          格式化输出由 BSW 层（bsw_log）负责。
 */

#include "mcal_uart.h"

extern void Error_Handler(void);

/* ========== 内部宏 ========== */
#define MCAL_UART_MAX_CH  3
#define MCAL_UART_RX_BUF_SIZE  128u

/* fatal 可能已关中断，不能依赖 HAL_GetTick；以有界轮询保证必然退出。 */
#define MCAL_UART_TX_POLL_LIMIT  400000U

/* ========== 内部类型 ========== */
typedef struct {
    UART_HandleTypeDef *huart;
    uint8_t             inited;
} mcal_uart_ch_t;

/* ========== 内部句柄 ========== */
static UART_HandleTypeDef s_huart1;

/* ========== 接收环形缓冲（ISR 写、任务读） ========== */
static uint8_t  s_rx_byte;                                   /* HAL 单字节接收目标 */
static uint8_t  s_rx_buf[MCAL_UART_RX_BUF_SIZE];             /* 环形缓冲 */
static volatile uint16_t s_rx_head = 0;                      /* ISR 写索引 */
static volatile uint16_t s_rx_tail = 0;                      /* 任务读索引 */

/* ========== Getter ========== */
UART_HandleTypeDef *mcal_uart_get_handle1(void) { return &s_huart1; }

/* ========== 通道表 ========== */
static mcal_uart_ch_t s_uart_ch[MCAL_UART_MAX_CH] = {0};

/* ========== HAL UART MSP 重写 ========== */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if (huart == &s_huart1) {
        /* USART1 内核时钟必须使能，否则 HAL_UART_Init 等 TEACK/REACK 超时 → Error_Handler 开机挂死 */
        __HAL_RCC_USART1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        GPIO_InitStruct.Pin       = GPIO_PIN_9 | GPIO_PIN_10;   /* PA9=TX, PA10=RX */
        GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull      = GPIO_NOPULL;
        GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        /* USART1 接收中断：NVIC 使能（原 MSP 覆盖后未开，需在此补上） */
        HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    }
}

/* ================================================================ */
/*              原 MX_USART1_UART_Init 内容（移植）                  */
/* ================================================================ */
static void _usart1_init(uint32_t baud)
{
    s_huart1.Instance             = USART1;
    s_huart1.Init.BaudRate        = baud;
    s_huart1.Init.WordLength      = UART_WORDLENGTH_8B;
    s_huart1.Init.StopBits        = UART_STOPBITS_1;
    s_huart1.Init.Parity          = UART_PARITY_NONE;
    s_huart1.Init.Mode            = UART_MODE_TX_RX;
    s_huart1.Init.HwFlowCtl       = UART_HWCONTROL_NONE;
    s_huart1.Init.OverSampling    = UART_OVERSAMPLING_16;
    s_huart1.Init.OneBitSampling  = UART_ONE_BIT_SAMPLE_DISABLE;
    s_huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&s_huart1) != HAL_OK) {
        Error_Handler();
    }

    /* 开启中断接收（单字节循环重装），字节落入环形缓冲供 rx_getc 取走 */
    HAL_UART_Receive_IT(&s_huart1, &s_rx_byte, 1);
}

static int32_t _wait_tx_flag_bounded(USART_TypeDef *p_uart, uint32_t flag)
{
    uint32_t budget = MCAL_UART_TX_POLL_LIMIT;
    while ((p_uart->ISR & flag) == 0U)
    {
        if (budget == 0U)
        {
            return -1;
        }
        --budget;
    }
    return 0;
}

/* ================================================================ */
/*                           公共接口实现                              */
/* ================================================================ */
void mcal_uart_init(uint8_t id, uint32_t baud)
{
    if (id >= MCAL_UART_MAX_CH) {
        return;
    }

    switch (id) {
        case UART_ID_DEBUG:
            _usart1_init(baud);
            s_uart_ch[id].huart  = &s_huart1;
            s_uart_ch[id].inited = 1;
            break;
        default:
            return;
    }
}

mcal_uart_ret_t mcal_uart_putc(uint8_t id, uint8_t data)
{
    if (id >= MCAL_UART_MAX_CH || !s_uart_ch[id].inited) {
        return MCAL_UART_ERR_PARAM;
    }

    USART_TypeDef *p_uart = s_uart_ch[id].huart->Instance;
    if (_wait_tx_flag_bounded(p_uart, UART_FLAG_TXE) != 0)
    {
        return MCAL_UART_ERR_TX;
    }
    p_uart->TDR = data;
    return (_wait_tx_flag_bounded(p_uart, UART_FLAG_TC) == 0)
           ? MCAL_UART_OK : MCAL_UART_ERR_TX;
}

mcal_uart_ret_t mcal_uart_puts(uint8_t id, const char *str)
{
    if (id >= MCAL_UART_MAX_CH || !s_uart_ch[id].inited || str == NULL) {
        return MCAL_UART_ERR_PARAM;
    }

    USART_TypeDef *p_uart = s_uart_ch[id].huart->Instance;
    while (*str != '\0')
    {
        if (_wait_tx_flag_bounded(p_uart, UART_FLAG_TXE) != 0)
        {
            return MCAL_UART_ERR_TX;
        }
        p_uart->TDR = (uint8_t)*str;
        ++str;
    }
    return (_wait_tx_flag_bounded(p_uart, UART_FLAG_TC) == 0)
           ? MCAL_UART_OK : MCAL_UART_ERR_TX;
}

mcal_uart_ret_t mcal_uart_write(uint8_t id, const uint8_t *buf, uint16_t len)
{
    if (id >= MCAL_UART_MAX_CH || !s_uart_ch[id].inited || buf == NULL || len == 0) {
        return MCAL_UART_ERR_PARAM;
    }
    return (HAL_UART_Transmit(s_uart_ch[id].huart,
                              buf,
                              len,
                              MCAL_UART_TX_TIMEOUT_MS) == HAL_OK)
           ? MCAL_UART_OK : MCAL_UART_ERR_TX;
}

int16_t mcal_uart_rx_getc(uint8_t id)
{
    if (id >= MCAL_UART_MAX_CH || !s_uart_ch[id].inited) {
        return -1;
    }

    if (s_rx_head == s_rx_tail) {
        return -1;  /* 无可用字节 */
    }

    uint8_t c = s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) % MCAL_UART_RX_BUF_SIZE);
    return (int16_t)c;
}

/* ================================================================ */
/*                 HAL 接收完成回调（弱实现被本强实现覆盖）           */
/* ================================================================ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &s_huart1) {
        uint16_t next = (uint16_t)((s_rx_head + 1u) % MCAL_UART_RX_BUF_SIZE);
        if (next != s_rx_tail) {
            /* 缓冲未满才写入，满则丢弃最新字节（不覆盖未读数据） */
            s_rx_buf[s_rx_head] = s_rx_byte;
            s_rx_head = next;
        }
        /* 重装下一次单字节接收 */
        HAL_UART_Receive_IT(&s_huart1, &s_rx_byte, 1);
    }
}

/* ================================================================ */
/*                 HAL 错误回调（弱实现被本强实现覆盖）               */
/* ================================================================ */
/* ORE 等阻塞错误会被 HAL 中止接收（RxState=READY），必须在此清错误
 * 标志并重装单字节中断接收，否则串口接收永久停摆。
 * 非阻塞错误（FE/NE）时接收仍在进行，Receive_IT 返回 HAL_BUSY 无副作用。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &s_huart1)
    {
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                                     UART_CLEAR_PEF | UART_CLEAR_FEF);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        (void)HAL_UART_Receive_IT(huart, &s_rx_byte, 1);
    }
}
