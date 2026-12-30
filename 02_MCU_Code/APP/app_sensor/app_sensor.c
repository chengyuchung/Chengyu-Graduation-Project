/**
 * @file    app_sensor.c
 * @brief   传感器聚合 - APP 层实现
 *
 * 职责：
 *   - 周期性触发 DS18B20 测温 + 读取 BMP581 气压 + 读取 INA226 电池
 *   - 维护最新快照（温度 + 气压 + 电池 + 时间戳 + per-field valid）
 *   - 对外提供单个 get_data() 快照接口
 *
 * 注：
 *   - BSW 层的 init 由 app_main.c 完成（依赖 MCAL 初始化顺序）
 *   - 本模块不做物理量范围校验（井下温压可能远超商业级）
 *   - per-field valid：温度 / 气压 / 电池 任意一方失败不影响另一方缓存
 */

#include "app_sensor.h"
#include "bsw_ds18b20.h"
#include "bsw_bmp581.h"
#include "bsw_ina226.h"
#include "bsw_log.h"
#include "FreeRTOS.h"
#include "task.h"

#include <stddef.h>
#include <string.h>
#include <stdio.h>

/* ========== 内部状态 ========== */
static app_sensor_data_t s_data       = {0};   /* 已发布快照，仅在短临界区内整体替换/复制 */
static app_sensor_data_t s_work       = {0};   /* Sensor 任务私有工作副本，采完后一次性发布 */
static uint32_t          s_next_due   = 0U;    /* 下次采样时刻（HAL_GetTick）*/

/* 两相位非阻塞采集：
 *   IDLE      —— 周期到则读气压 + 启动 DS18B20 转换（trigger，非阻塞）
 *   WAIT_TEMP —— 等转换满 ≥750ms 后立即读温度（get_result，非阻塞）
 * 为什么：DS18B20 12bit 转换须 ~750ms，原 get_result 内部忙等会独占 CPU；
 *         拆成两相位后，等待期间 Sensor 任务每 100ms 醒一次仅查时间即让出。 */
typedef enum {
    SENSOR_PHASE_IDLE = 0,
    SENSOR_PHASE_WAIT_TEMP
} sensor_phase_t;

static sensor_phase_t s_phase      = SENSOR_PHASE_IDLE;
static uint32_t       s_temp_start = 0U;   /* 本帧温度转换启动时刻（HAL_GetTick）*/

/* ========== 采样 ========== */

/**
 * @brief   电压→电量百分比：线性插值 + 钳位（阈值宏见 app_sensor.h）
 * @note    四舍五入；中间量 (mv-EMPTY)*100+span/2 ≤ 723600，uint32 无溢出。
 */
static uint8_t _batt_mv_to_pct(uint32_t mv)
{
    if (mv >= APP_BATT_FULL_MV) {
        return 100U;
    }
    if (mv <= APP_BATT_EMPTY_MV) {
        return 0U;
    }
    uint32_t span = APP_BATT_FULL_MV - APP_BATT_EMPTY_MV;
    return (uint8_t)(((mv - APP_BATT_EMPTY_MV) * 100U + span / 2U) / span);
}

/**
 * @brief   收尾一帧：按本帧有效性设定下次采样时刻，回到 IDLE 相
 * @note    per-field valid：温度/气压/电池任一失败不影响另一方缓存。
 *          正常周期慢采（5min）省能耗；三者全失败则快重试（5s），
 *          避免一次总线瞬时故障导致 5 分钟内都拿不到有效数据。
 *          仅电池失败不触发快重试（电池变化慢，避免单器件故障骚扰总线）。
 */
static void finalize_frame(uint32_t now)
{
    if (s_work.temp_valid || s_work.press_valid || s_work.batt_valid) {
        s_next_due = now + APP_SENSOR_SAMPLE_PERIOD_MS;
    } else {
        s_next_due = now + APP_SENSOR_RETRY_FAST_MS;
    }

    /* 只保护最终结构发布，不在 I2C/1-Wire 操作期间关中断或持锁。 */
    taskENTER_CRITICAL();
    s_data = s_work;
    taskEXIT_CRITICAL();
    s_phase = SENSOR_PHASE_IDLE;
}

/* ================================================================ */
/*                           公共接口实现                              */
/* ================================================================ */

void app_sensor_init(void)
{
    memset(&s_data, 0, sizeof(s_data));
    memset(&s_work, 0, sizeof(s_work));
    s_next_due   = 0U;   /* 第一次 task 调用立即采样，避免启动后等 5 分钟才有首帧数据 */
    s_phase      = SENSOR_PHASE_IDLE;
    s_temp_start = 0U;
}

void app_sensor_task(uint32_t now)
{
    /* —— WAIT_TEMP 相：DS18B20 转换进行中 —— */
    if (s_phase == SENSOR_PHASE_WAIT_TEMP) {
        /* 转换须满 ≥750ms 才可读；未满则让出 CPU，下个 100ms tick 再查（不忙等）。
         * 减法 + int32 转换防 now 回绕。 */
        if ((int32_t)(now - s_temp_start) < (int32_t)BSW_DS18B20_CONVERT_MIN_MS) {
            return;
        }

        /* 满 750ms：立即读 scratchpad（非阻塞），置温度有效位 */
        bsw_ds18b20_data_t t = {0};
        if (bsw_ds18b20_get_result(&t) == 0) {
            s_work.temperature_centi_c = t.raw_value;
            s_work.temp_valid          = 1U;
        } else {
            s_work.temp_valid          = 0U;
        }
        finalize_frame(now);
        return;
    }

    /* —— IDLE 相：周期未到不做事（减法防 now 回绕） —— */
    if ((int32_t)(now - s_next_due) < 0) {
        return;
    }

    /* 新一代先清全部 valid；字段值保留作诊断，但发布前外部仍看到上一完整快照。 */
    s_work.last_update = now;
    s_work.temp_valid  = 0U;
    s_work.press_valid = 0U;
    s_work.batt_valid  = 0U;
    s_work.batt_alert  = 0U;

    /* 气压：BMP581（I2C，有限超时，挂死时快速收敛而非无限阻塞） */
    bsw_bmp581_data_t p = {0};
    if (bsw_bmp581_read(&p) == BSW_BMP581_OK) {
        s_work.pressure_kpa = (uint16_t)(p.pressure_pa / 1000u);  /* Pa → kPa */
        s_work.press_valid  = 1U;
    }

    /* 电池：INA226（同 I2C1 总线，独立读 V/P/I，有限超时） */
    bsw_ina226_data_t bat = {0};
    if (bsw_ina226_read(&bat) == BSW_INA226_OK) {
        s_work.battery_mv = bat.bus_voltage_mv;
        s_work.current_ma = bat.current_ma;
        s_work.batt_pct   = _batt_mv_to_pct(bat.bus_voltage_mv);
        s_work.batt_valid = 1U;
        s_work.batt_alert = bat.alert_active;
    }

    /* 温度：启动 DS18B20 转换（非阻塞），转入 WAIT_TEMP 相等满 750ms 再读。
     * 转换起点取 trigger 成功后的实时 tick，而非任务入口 now：前置 BMP581/INA226
     * 的 I2C 读取可能耗时（单次事务超时可达 100ms），沿用入口 now 会把这段前置
     * 耗时计入 750ms 等待，使实际转换不足 750ms 而读到上一次结果（AUD-021）。
     * xTaskGetTickCount() 与任务入口 now 同源同单位（ms），WAIT_TEMP 相减基准一致。 */
    if (bsw_ds18b20_trigger() == 0) {
        s_temp_start = xTaskGetTickCount();
        s_phase      = SENSOR_PHASE_WAIT_TEMP;
    } else {
        /* 启动失败：本帧温度无效（气压可能已成功），直接收尾 */
        finalize_frame(now);
    }

    /* 诊断日志已关闭（井下场景无人串口观察，省 printf 栈消耗）。
     * 调试期如需观察温压，由通信模块在被查询时调 app_sensor_get_str()
     * 走另一条输出路径，只在"被查询"时才付一次 printf 栈代价。 */
}

int app_sensor_get_data(app_sensor_data_t *out)
{
    if (out == NULL) {
        return -1;
    }
    taskENTER_CRITICAL();
    *out = s_data;
    taskEXIT_CRITICAL();
    return 0;
}

const char *app_sensor_get_str(void)
{
    static char buf[96];
    app_sensor_data_t data;
    (void)app_sensor_get_data(&data);

    /* 温度格式化（绝对值拆分避免负号 + %u 不兼容） */
    int16_t raw_t = data.temperature_centi_c;
    int16_t abs_t = (raw_t < 0) ? (int16_t)(-raw_t) : raw_t;
    int     t_int = abs_t / 100;
    int     t_dec = abs_t % 100;

    /* 气压单位：kPa（1 kPa 精度，Pa 已在采集时除 1000） */
    unsigned p_kpa = (unsigned)data.pressure_kpa;

    /* 电流格式化（绝对值拆分，同温度模式；驱动保证 ±8192mA，取反无溢出） */
    int32_t  raw_i = data.current_ma;
    uint32_t abs_i = (raw_i < 0) ? (uint32_t)(-raw_i) : (uint32_t)raw_i;

    snprintf(buf, sizeof(buf),
             "T=%s%d.%02d C  P=%u kPa  B=%u%% %u.%02uV I=%s%dmA%s%s%s%s",
             (raw_t < 0) ? "-" : "",
             t_int, t_dec,
             p_kpa,
             (unsigned)data.batt_pct,
             (unsigned)(data.battery_mv / 1000U),
             (unsigned)((data.battery_mv % 1000U) / 10U),
             (raw_i < 0) ? "-" : "",
             (int)abs_i,
             data.temp_valid  ? "" : " (T-NA)",
             data.press_valid ? "" : " (P-NA)",
             data.batt_valid  ? "" : " (B-NA)",
             (data.batt_valid && data.batt_alert) ? " (B-ALERT)" : "");

    return buf;
}
