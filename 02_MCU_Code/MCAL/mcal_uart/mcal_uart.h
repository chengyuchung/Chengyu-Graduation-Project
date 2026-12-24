/**
 * @file    mcal_uart.h
 * @brief   UART 驱动 - MCAL 层
 * @note    MCAL 层只暴露字节流原语（putc/puts/write）；
 *          printf 风格的格式化输出属于 BSW 层（见 bsw_log.h）。
 */

#ifndef MCAL_UART_H
#define MCAL_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ========== 宏定义 ========== */
#define UART_ID_DEBUG  1   /* 调试串口 */

/* 115200bps 下 128 字节约 11.2ms；20ms 覆盖完整日志并保证故障有限退出。 */
#define MCAL_UART_TX_TIMEOUT_MS  20U

typedef enum
{
    MCAL_UART_OK = 0,
    MCAL_UART_ERR_PARAM = -1,
    MCAL_UART_ERR_TX = -2
} mcal_uart_ret_t;

/* ========== 函数声明 ========== */

/**
 * @brief   UART 初始化
 * @param   id   UART 号
 * @param   baud 波特率
 */
void mcal_uart_init(uint8_t id, uint32_t baud);

/**
 * @brief   UART 发送一个字节
 * @param   id    UART 号
 * @param   data  数据
 * @return  MCAL_UART_OK 成功；参数错误或有界轮询耗尽返回负值
 * @note    不依赖 HAL_GetTick，可在 fatal 关中断上下文使用。
 */
mcal_uart_ret_t mcal_uart_putc(uint8_t id, uint8_t data);

/**
 * @brief   UART 发送字符串（不含自动换行）
 * @param   id    UART 号
 * @param   str   字符串
 * @return  MCAL_UART_OK 成功；参数错误或有界轮询耗尽返回负值
 * @note    不依赖 HAL_GetTick，可在 fatal 关中断上下文使用。
 */
mcal_uart_ret_t mcal_uart_puts(uint8_t id, const char *str);

/**
 * @brief   UART 字节流发送（通用原语）
 * @param   id    UART 号
 * @param   buf   数据缓冲区
 * @param   len   长度
 * @return  MCAL_UART_OK 成功；参数错误/发送失败或 20ms 超时返回负值
 * @note    BSW 层（如 bsw_log）应优先使用本接口；fatal 路径可显式忽略结果，
 *          尽力输出后继续既定复位，发送失败不得阻断故障出口。
 */
mcal_uart_ret_t mcal_uart_write(uint8_t id, const uint8_t *buf, uint16_t len);

/* ========== 接收（中断驱动，环形缓冲） ========== */

/**
 * @brief  取一个已接收字节（非阻塞）
 * @param  id  UART 号
 * @return  0~255 = 字节值；-1 = 当前无可用字节
 * @note    接收由 mcal_uart_init() 内部开启 RX 中断，字节进入环形缓冲，
 *          本接口由任务上下文从缓冲取走。
 */
int16_t mcal_uart_rx_getc(uint8_t id);

/* ========== Getter（给 stm32l4xx_it.c 用） ========== */
UART_HandleTypeDef *mcal_uart_get_handle1(void);

#ifdef __cplusplus
}
#endif

#endif /* MCAL_UART_H */
