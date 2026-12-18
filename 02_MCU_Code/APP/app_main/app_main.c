/* app_main.c - 井下节点 APP 层入口
 *
 * 初始化顺序：
 *   MCAL → BSW → APP → app_task_create_all()
 *
 * 初始化采用三层聚合（与分层方向一致）：
 *   mcal_init_all() → bsw_init_all() → app_init_all()
 *
 * 注：
 *   - 所有 FreeRTOS 任务由 app_task 模块统一注册与创建；
 *   - osKernelStart() 由 main.c 调用（CubeMX 模板约定）。
 */

#include "app_main.h"

#include "mcal_init.h"              /* MCAL 层初始化聚合 */
#include "mcal_clock.h"             /* mcal_iwdg_init（看门狗，初始化末尾启动） */
#include "bsw_init.h"               /* BSW 层初始化聚合 */

#include "bsw_log.h"
#include "bsw_node_id.h"            /* LOCAL_ADDRESS 宏 */
#include "bsw_freq_storage.h"       /* 本机地址 Flash 持久化 */

#include "app_sensor.h"
#include "app_task.h"
#include "../app_node_fsm/app_node_fsm.h"
#include "app_msg_send.h"
#include "app_frame_handler.h"
#include "app_link.h"
#include "app_scan.h"
#include "app_scan_listen.h"
#include "app_freq_detector.h"
#include "app_remote_cmd.h"

/* ========== APP 层初始化聚合 ========== */

void app_init_all(void)
{
    app_sensor_init();

    /* 通信链路模块初始化（必须在 app_node_fsm_init 之前就绪：
     * - app_msg_send / app_frame_handler / app_link：发送缓冲与帧处理上下文复位
     * - app_scan / app_scan_listen：扫频与监听的子状态上下文复位
     * app_node_fsm_init 会立刻触发初始状态进入，前置依赖必须已接线） */
    app_msg_send_init();
    app_frame_handler_init();
    app_link_init();
    app_scan_init();
    app_scan_listen_init();
    app_remote_cmd_init();

    /* 频率检测模块初始化（扫频/监听握手的输入源：1010 检测 + 幅度表累积）。
     * 依赖 bsw_init_all() 已完成的 ADC 环形缓冲初始化（本模块 init 仅
     * 复位自身状态与分析器标记）；必须在 app_node_fsm_init 之前就绪：
     * init 会立即触发初始状态进入，扫频阶段随即开始消费检测结果。
     * 失败仅记录不阻断启动（降级为无法建链）。 */
    if (app_freq_detector_init() != APP_FREQ_DETECTOR_OK)
    {
        bsw_log("[MAIN] FAILED to init app_freq_detector\r\n");
    }

    /* 从 Flash 恢复本机地址（串口可配 + 掉电保存）：
     * Flash 中有有效本机地址则沿用，否则回退编译期默认 LOCAL_ADDRESS。 */
    uint8_t local_id = LOCAL_ADDRESS;
    if (bsw_freq_storage_load_local_addr(&local_id) != 0) {
        local_id = LOCAL_ADDRESS;
        bsw_log("[MAIN] local addr not in Flash, fallback to default %u\r\n", (unsigned)local_id);
    }

    /* 节点状态机初始化（必须在所有外设就绪之后）
     * 本机地址优先取 Flash 恢复值，缺省用 LOCAL_ADDRESS（见 bsw_node_id.h），
     * init() 会立即触发 NODE_SCAN_LISTEN 转移，
     * 同步启动 TIM6 + DMA，ADC 链路正式通电。 */
    app_node_fsm_init(local_id, 0);  /* 初始化阶段使用 0，FreeRTOS 尚未启动 */
}

/* ========== APP 层总入口（顶层 boot 编排，线性调用三层 init） ========== */

void app_main_init(void)
{
    mcal_init_all();                 /* MCAL 外设底座 */
    bsw_init_all();                  /* BSW 模块（依赖 MCAL） */
    app_init_all();                  /* APP 模块（依赖 BSW） */

    /* ============ BSW 日志首发（验证 MCAL UART → BSW log 链路） ============ */
    bsw_log("[MAIN] UnderGround node boot OK (RTOS online)\r\n");

    /* ============ 创建所有 FreeRTOS 任务（任务管理由 app_task 模块负责） ============ */
    app_task_create_all();

    /* 所有 MCAL/BSW/APP 初始化与任务创建已完成，最后启动看门狗：
     * 慢初始化（BMP280 I2C / DS18B20）均在开狗前结束，杜绝启动期误复位。
     * 随后 main 调 osKernelStart → idle 运行 → idle hook 首喂（间隔 ms 级 << 2s）。 */
    mcal_iwdg_init();

    /* 注意：osKernelStart() 由 main.c 调用 */
}
