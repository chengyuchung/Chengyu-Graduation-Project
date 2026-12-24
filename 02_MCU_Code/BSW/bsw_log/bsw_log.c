/**
 * @file    bsw_log.c
 * @brief   日志服务 - BSW 层实现
 *
 * 把格式化 + 字符串处理放在 BSW 层；
 * 最终调 mcal_uart_write() 把字节流交给 MCAL 发送。
 * 跨任务打印由内部互斥量序列化（bsw_log_init 于调度器启动前创建）。
 */

#include "bsw_log.h"
#include "mcal_uart.h"
#include "cmsis_os.h"   /* osMutex：跨任务打印序列化 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

/* ========== 内部配置 ========== */
#define BSW_LOG_BUF_SIZE  128

/* 互斥获取超时（ms）：单条 UART 发送 ~ms 级，正常 contention 极短；
 * 获取失败丢弃本条日志，不阻塞调用方业务 */
#define BSW_LOG_MUTEX_TIMEOUT_MS  20U

/* 默认输出到调试串口；运行时可通过 bsw_log_set_uart() 切换 */
static uint8_t s_uart_id = UART_ID_DEBUG;

/* 跨任务打印互斥量；NULL = 未创建/创建失败，退化为无锁直发 */
static osMutexId s_log_mutex = NULL;

/* 互斥量定义对象：controlblock=NULL → 动态分配（configSUPPORT_DYNAMIC_ALLOCATION=1）。
 * 为什么不能传 NULL：CMSIS 包装 osMutexCreate 会解引用 mutex_def->controlblock（偏移 4），
 * 传 NULL 将读向量表 0x4（Reset_Handler，非 NULL）误走静态分配、向 Flash 写控制块
 * → 总线错误 HardFault。必须提供有效定义对象。 */
static const osMutexDef_t s_log_mutex_def = { 0, NULL };

/* ================================================================ */
/*                           公共接口实现                              */
/* ================================================================ */
void bsw_log_init(void)
{
    if (s_log_mutex != NULL) {
        return;   /* 幂等 */
    }
    /* 调度器启动前创建（FreeRTOS 允许）；创建失败仅日志，退化为无锁直发 */
    s_log_mutex = osMutexCreate(&s_log_mutex_def);
    if (s_log_mutex == NULL) {
        bsw_log("[LOG] WARN log mutex create fail\r\n");
    }
}

void bsw_log_set_uart(uint8_t uart_id)
{
    s_uart_id = uart_id;
}

void bsw_log(const char *fmt, ...)
{
    char     buf[BSW_LOG_BUF_SIZE];
    va_list  args;
    int      n;
    bool     locked = false;

    if (fmt == NULL) {
        return;
    }

    va_start(args, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (n < 0) {
        return;  /* 格式化错误 */
    }
    if ((uint32_t)n >= sizeof(buf)) {
        n = (int)(sizeof(buf) - 1U);  /* 截断 */
    }

    /* 序列化跨任务打印：消除并发 HAL_BUSY 整条静默丢与字节交织。
     * 仅任务上下文调用（ISR 禁用）；获取超时丢弃本条，不阻塞业务。 */
    if (s_log_mutex != NULL) {
        locked = (osMutexWait(s_log_mutex, BSW_LOG_MUTEX_TIMEOUT_MS) == osOK);
        if (!locked) {
            return;
        }
    }
    /* 日志是诊断旁路：发送失败/20ms 超时丢弃本条，但必须释放互斥并返回业务。 */
    (void)mcal_uart_write(s_uart_id, (const uint8_t *)buf, (uint16_t)n);
    if (locked) {
        (void)osMutexRelease(s_log_mutex);
    }
}
