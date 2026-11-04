/* app_main.c - 井下节点 APP 层入口
 *
 * 初始化顺序：
 *   MCAL → BSW → APP → app_task_create_all()
 *
 * 注：
 *   - 当前 APP 包含 main / sensor / task 三个模块；
 *   - 所有 FreeRTOS 任务由 app_task 模块统一注册与创建；
 *   - osKernelStart() 由 main.c 调用（CubeMX 模板约定）。
 */

#include "app_main.h"
#include "main.h"

#include "mcal_clock.h"
#include "mcal_gpio.h"
#include "mcal_dma.h"
#include "mcal_adc.h"
#include "mcal_timer.h"
#include "mcal_spi.h"
#include "mcal_uart.h"
#include "mcal_i2c.h"

#include "bsw_log.h"
#include "bsw_power_ctrl.h"
#include "bsw_ds18b20.h"
#include "bsw_bmp280.h"
#include "bsw_ad9833.h"
#include "bsw_adc_ringbuf.h"
#include "bsw_node_id.h"            /* LOCAL_ADDRESS 宏 */
#include "bsw_freq_storage.h"       /* 本机地址 Flash 持久化 */
#include "bsw_bfsk_mod.h"
#include "bsw_bfsk_demod.h"

#include "app_sensor.h"
#include "app_task.h"
#include "../app_node_fsm/app_node_fsm.h"   
#include "app_msg_send.h"
#include "app_frame_handler.h"
#include "app_link.h"
#include "app_scan.h"
#include "app_scan_listen.h"
#include "app_remote_cmd.h"   

/* ========== APP 层初始化入口 ========== */

void app_main_init(void)
{
    /* ============ MCAL 层初始化（按依赖顺序） ============ */
    mcal_clock_init();                       /* 1. 系统时钟先起来 */
    mcal_gpio_init();                        /* 2. GPIO（无依赖） */
    mcal_uart_init(UART_ID_DEBUG, 115200);   /* 3. 调试串口先就绪，方便后续日志 */

    mcal_dma_init();                         /* 4. DMA（ADC 需要） */
    mcal_timer_init();                       /* 5. TIM1/2/6（ADC 触发需要 TIM6） */
    mcal_adc_init();                         /* 6. ADC1+ADC2（依赖 DMA + TIM6） */

    mcal_spi_init(SPI_ID_1);                 /* 7. SPI1（AD9833） */
    mcal_i2c_init(I2C_ID_1);                 /* 8. I2C1（BMP280） */

    /* ============ BSW 层初始化 ============ */
    /* BSW 层需要时间戳 → App 层注入 HAL_GetTick 入口（CubeMX 约定） */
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

    /* ============ APP 层初始化 ============ */
    app_sensor_init();

    /* 通信链路模块初始化（必须在 app_node_fsm_init 之前就绪：
     * - bsw_bfsk_mod/demod：注册定时器回调 + 状态机复位
     * - app_msg_send / app_frame_handler / app_link：发送缓冲与帧处理上下文复位
     * - app_scan / app_scan_listen：扫频与监听的子状态上下文复位
     * app_node_fsm_init 会立刻触发初始状态进入，前置依赖必须已接线） */
    (void)bsw_bfsk_mod_init();
    (void)bsw_bfsk_demod_init();
    app_msg_send_init();
    app_frame_handler_init();
    app_link_init();
    app_scan_init();
    app_scan_listen_init();
    app_remote_cmd_init();

    /* 从 Flash 恢复本机地址（串口可配 + 掉电保存）：
     * Flash 中有有效本机地址则沿用，否则回退编译期默认 LOCAL_ADDRESS。 */
    bsw_freq_storage_init();
    uint8_t local_id = LOCAL_ADDRESS;
    if (bsw_freq_storage_load_local_addr(&local_id) != 0) {
        local_id = LOCAL_ADDRESS;
    }

    /* 节点状态机初始化（必须在所有外设就绪之后）
     * 本机地址优先取 Flash 恢复值，缺省用 LOCAL_ADDRESS（见 bsw_node_id.h），
     * init() 会立即触发 NODE_SCAN_LISTEN 转移，
     * 同步启动 TIM6 + DMA，ADC 链路正式通电。 */
    app_node_fsm_init(local_id, 0);  /* 初始化阶段使用 0，FreeRTOS 尚未启动 */

    /* ============ BSW 日志首发（验证 MCAL UART → BSW log 链路） ============ */
    bsw_log("UnderGround node boot OK (RTOS online)\r\n");

    /* ============ 创建所有 FreeRTOS 任务（任务管理由 app_task 模块负责） ============ */
    app_task_create_all();

    /* 注意：osKernelStart() 由 main.c 调用 */
}
