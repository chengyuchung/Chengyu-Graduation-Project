/**
 * @file    app_task.c
 * @brief   APP 层 FreeRTOS 任务统一管理实现（CMSIS-RTOS v1 风格）
 *
 * CMSIS-RTOS v1 vs v2 关键差异（本项目用的是 v1）：
 *   - 句柄类型  : osThreadId        （非 osThreadId_t）
 *   - 入口函数  : void (*)(void const *)  （非 void (*)(void *)）
 *   - 创建函数  : osThreadCreate(def, arg)  （非 osThreadNew）
 *   - 定义宏    : osThreadDef(name, thread, prio, instances, stacksz)
 *                 配合 osThread(name) 取地址
 *
 * 加任务时改三处：
 *   1. 加句柄变量
 *   2. 加 app_task_xxx() 任务入口
 *   3. 在 s_task_table[] 追加一行
 */

#include "app_task.h"

#include "cmsis_os.h"          /* CMSIS-RTOS v1 wrapper */
#include "FreeRTOS.h"          /* xTaskGetTickCount() */

#include "bsw_log.h"
#include "app_sensor.h"
#include "bsw_bfsk_mod.h"
#include "app_msg_send.h"
#include "app_node_fsm.h"
#include "app_freq_detector.h"
#include "app_remote_cmd.h"

/* ========== 任务句柄（集中管理） ========== */

static osThreadId h_task_sensor = NULL;
static osThreadId h_task_cmd = NULL;
static osThreadId h_task_fsm = NULL;
static osThreadId h_task_tx = NULL;
/* TODO: 加任务时在这里追加句柄：
 *  static osThreadId h_task_link = NULL;
 */

/* ========== 任务入口函数 ==========
 *
 * v1 任务签名必须是 void (*)(void const *)，不是 void (*)(void *)
 * 即使我们不用参数，也必须写 void const *。
 *
 * 任务实体保持极简：
 *   - 周期性调业务模块的 *_task(now)
 *   - osDelay() 让出 CPU
 * 复杂业务逻辑交给业务模块，任务层只做调度。
 */

/** Sensor 任务：每隔 APP_TASK_SENSOR_TICK_MS ms（100ms）采样一次 */
static void app_task_sensor(void const *arg)
{
    (void)arg;
    for (;;) {
        /* 使用 FreeRTOS API 获取时间戳，避免 HAL_GetTick() */
        uint32_t now = xTaskGetTickCount();
        app_sensor_task(now);
        osDelay(APP_TASK_SENSOR_TICK_MS);
    }
}

/** Cmd 任务：每隔 APP_TASK_CMD_TICK_MS ms（10ms）跑一次串口命令控制台 */
static void app_task_cmd(void const *arg)
{
    (void)arg;
    for (;;) {
        uint32_t now = xTaskGetTickCount();

        /* 串口命令控制台：取字节累积成行，井上节点解析并触发下行查询 */
        app_remote_cmd_run(now);

        osDelay(APP_TASK_CMD_TICK_MS);
    }
}

/** Fsm 任务：每隔 APP_TASK_FSM_TICK_MS ms（10ms）跑一次频率检测 + 节点主状态机 */
static void app_task_fsm(void const *arg)
{
    (void)arg;
    for (;;) {
        uint32_t now = xTaskGetTickCount();

        /* 1. 频率检测（扫频/监听握手的输入源：1010 检测 + 幅度表累积）。
         *    与状态机同任务串行执行，检测结果（sweep 统计 / 幅度表 /
         *    detected_* 标志）由本任务独占读写，无跨任务竞态。 */
        app_freq_detector_task(now);

        /* 2. 驱动节点主状态机（含 app_link 解调流水线），消费上一步检测结果 */
        app_node_fsm_run(now);

        osDelay(APP_TASK_FSM_TICK_MS);
    }
}

/** Tx 任务：每隔 APP_TASK_TX_TICK_MS ms（10ms）跑一次发送链路 */
static void app_task_tx(void const *arg)
{
    (void)arg;
    for (;;) {
        uint32_t now = xTaskGetTickCount();

        /* 1. 推进调制器状态机（WARMUP → SENDING → COOLDOWN → IDLE） */
        bsw_bfsk_mod_run(now);

        /* 2. 调制器回 IDLE 后逐帧发出暂存帧（单帧串行，fire-and-forget） */
        app_msg_send_pump(now);

        osDelay(APP_TASK_TX_TICK_MS);
    }
}

/* TODO: 加任务时在这里追加入口函数，例如：
 *
 *  static void app_task_link(void const *arg)
 *  {
 *      (void)arg;
 *      for (;;) {
 *          app_link_task(xTaskGetTickCount());
 *          osDelay(50);
 *      }
 *  }
 */

/* ========== 任务定义（v1 宏） ==========
 *
 * osThreadDef(name, thread_func, priority, instances, stack_bytes)
 *   - 生成 const osThreadDef_t os_thread_def_<name>
 *   - 第一个名字会出现在 RTOS 调试器 / 任务名查询里
 *   - stacksize 单位是 BYTES，不是 words
 *
 * 宏会展开成 "const" 变量（非 static），所以名字必须在本编译单元内唯一。
 */

osThreadDef(Sensor, app_task_sensor,
             APP_TASK_SENSOR_PRIORITY, 1, APP_TASK_SENSOR_STACK_BYTES);

osThreadDef(Cmd, app_task_cmd,
             APP_TASK_CMD_PRIORITY, 1, APP_TASK_CMD_STACK_BYTES);

osThreadDef(Fsm, app_task_fsm,
             APP_TASK_FSM_PRIORITY, 1, APP_TASK_FSM_STACK_BYTES);

osThreadDef(Tx, app_task_tx,
             APP_TASK_TX_PRIORITY, 1, APP_TASK_TX_STACK_BYTES);

/* TODO: 加任务时在这里追加，例如：
 *  osThreadDef(Link, app_task_link, osPriorityNormal, 1, 512);
 */

/* ========== 任务注册表 ==========
 *
 * 每加一个任务只追加一行。
 *   name   - 日志/调试用
 *   def    - osThread(NAME) 取得宏生成的描述符地址
 *   handle - 创建后写入句柄
 */

typedef struct {
    const char          *name;
    const osThreadDef_t *def;
    osThreadId          *handle;
} task_desc_t;

static const task_desc_t s_task_table[] = {
    { "Sensor", osThread(Sensor), &h_task_sensor },
    { "Cmd",    osThread(Cmd),    &h_task_cmd    },
    { "Fsm",    osThread(Fsm),    &h_task_fsm    },
    { "Tx",     osThread(Tx),     &h_task_tx     },
};

/* ========== 对外接口 ========== */

void app_task_create_all(void)
{
    const size_t n = sizeof(s_task_table) / sizeof(s_task_table[0]);

    for (size_t i = 0; i < n; ++i) {
        *s_task_table[i].handle = osThreadCreate(s_task_table[i].def, NULL);

        if (*s_task_table[i].handle == NULL) {
            bsw_log("app_task: FAILED to create task '%s'\r\n",
                    s_task_table[i].name);
        }
    }

    bsw_log("app_task: %u task(s) created\r\n", (unsigned)n);
}
