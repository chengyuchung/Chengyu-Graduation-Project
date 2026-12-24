/**
 * @file    app_freq_detector.c
 * @brief   频率检测任务 - APP 层实现
 */

#include "app_freq_detector.h"
#include "bsw_freq_analyzer.h"
#include "bsw_adc_ringbuf.h"
#include "../app_node_fsm/app_node_fsm.h"
#include "app_scan.h"
#include "app_scan_listen.h"
#include "app_msg_freq.h"
#include "bsw_log.h"

#include <string.h>

/* ============================================================================
 * 频率检测配置宏定义
 * ============================================================================ */

#define APP_FREQ_DETECTOR_SNAPSHOT_SIZE     (BSW_ADC_RINGBUF_WINDOW_LEN)   // 快照缓冲点数：按最大窗（扫频窗 400 点 = 400ms）；SCAN 单比特窗 200 点亦容纳
#define APP_FREQ_DETECTOR_UPDATE_INTERVAL_MS (APP_MSG_FREQ_BIT_PERIOD_MS)  // 分析节拍门控 = 1 比特周期（当前 200ms）：每比特做一次快照+Goertzel，避免高重叠窗口冗余计算

/* ============================================================================
 * 私有状态变量
 * ============================================================================ */

/**
 * @brief 模块初始化标志
 * @rationale: 确保单次初始化，防止重入
 */
static uint8_t s_inited = 0;

/**
 * @brief 最后检测到的频率
 * @rationale: 缓存的结果供 app_freq_detector_get_last_freq() 查询
 */
static uint16_t s_last_detected_freq = 0;

/**
 * @brief 最后检测到的信号能量
 * @rationale: 缓存的结果供 app_freq_detector_get_last_energy() 查询
 */
static uint32_t s_last_detected_energy = 0;

/**
 * @brief ADC 快照缓冲（APP_FREQ_DETECTOR_SNAPSHOT_SIZE 个采样点，当前 400，按最大窗）
 * @rationale: 预分配缓冲供频率分析器输入；必须是静态以确保内存位置固定
 */
static uint16_t s_snapshot[APP_FREQ_DETECTOR_SNAPSHOT_SIZE];

/**
 * @brief 频率去重缓存：仅在频率变化时注入 FSM 事件
 * @rationale 防止相同频率的重复状态转换；进入扫频状态时清零
 */
static uint16_t s_prev_freq = 0;

/**
 * @brief 当前接收分析窗长度；0 表示不在需要 Goertzel 的接收子阶段
 * @rationale 用于识别 WAIT_1010 / SELECT_FREQ 的进入与切换，重置去重和节拍
 */
static uint16_t s_active_window_len = 0;

/**
 * @brief 上次快照+分析的 tick（ms，节拍门控用）
 * @rationale 每比特周期分析一次；状态上升沿清 0 以强制立即分析
 */
static uint32_t s_last_update_tick = 0;

/* ============================================================================
 * 公共接口实现
 * ============================================================================ */

/**
 * @brief 初始化频率检测模块
 * @return app_freq_detector_ret_t - 成功返回 APP_FREQ_DETECTOR_OK
 * @note 可以安全地多次调用；后续调用立即返回
 */
app_freq_detector_ret_t app_freq_detector_init(void)
{
    if (s_inited)
    {
        return APP_FREQ_DETECTOR_OK;
    }

    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_last_detected_freq = 0;
    s_last_detected_energy = 0;
    s_prev_freq = 0;
    s_active_window_len = 0;
    s_last_update_tick = 0;

    // 初始化 BSW 频率分析模块：注入 APP 频点表（0.1Hz 单位，唯一权威源）
    const uint16_t *tbl = NULL;
    uint8_t cnt = 0;
    if (app_msg_freq_get_array(&tbl, &cnt) != 0
        || bsw_freq_analyzer_init(tbl, cnt) != BSW_FREQ_ANALYZER_OK)
    {
        return APP_FREQ_DETECTOR_ERROR;  /* 频点表注入失败，不置初始化标志 */
    }

    s_inited = 1;
    bsw_log("[FreqDetector] initialized\r\n");

    return APP_FREQ_DETECTOR_OK;
}

/**
 * @brief 频率检测周期任务
 * @param now_tick 当前系统时刻（用于 FSM 事件时间戳）
 * @note 由 Fsm 任务（app_task.c 的 app_task_fsm）每 10ms 调用，
 *       先于 app_node_fsm_run() 执行
 * @details 仅在 SCAN/WAIT_1010 与 SCAN_LISTEN/SELECT_FREQ 取 ADC 快照分析；
 *          其他子阶段不执行快照、Goertzel 或事件注入
 */
void app_freq_detector_task(uint32_t now_tick)
{
    if (!s_inited)
    {
        return;
    }

    // 主状态 + 子阶段双重门禁：只在两个纯接收阶段运行 Goertzel。
    // SCAN 主动扫频、双方调制握手帧、监听方回发 1010 等阶段均直接返回，
    // 避免无消费者的快照、计算和日志干扰 200ms bit / 400ms 扫频发送节拍。
    node_state_t st = app_node_fsm_get_state();
    uint16_t len = 0U;

    if ((st == NODE_SCAN) && (app_scan_get_phase() == SCAN_PHASE_WAIT_1010))
    {
        len = (uint16_t)MCAL_SYS_CFG_ADC_WINDOW_1BIT_LEN;
    }
    else if ((st == NODE_SCAN_LISTEN)
             && (app_scan_listen_get_phase() == LISTEN_PHASE_SELECT_FREQ))
    {
        len = (uint16_t)MCAL_SYS_CFG_ADC_WINDOW_LEN;
    }
    else
    {
        s_active_window_len = 0U;
        return;
    }

    // 从非分析子阶段进入或接收窗型切换时重置去重和节拍，避免前次会话同频缓存吞掉首个事件。
    if (len != s_active_window_len)
    {
        s_active_window_len = len;
        s_prev_freq = 0U;
        s_last_update_tick = 0U;
    }

    // 节拍门控：每比特周期（UPDATE_INTERVAL_MS）做一次快照+分析；
    // 上方接收子阶段进入检测仍每 tick 跑。窗口长 200~400ms，每 10ms 分析高度重叠、冗余。
    if ((uint32_t)(now_tick - s_last_update_tick) < APP_FREQ_DETECTOR_UPDATE_INTERVAL_MS)
    {
        return;
    }
    s_last_update_tick = now_tick;

    // 步骤 1：WAIT_1010 使用 200 点单比特窗；SELECT_FREQ 使用 400 点扫频窗。
    if (bsw_adc_ringbuf_snapshot_n(s_snapshot, len) != BSW_ADC_RINGBUF_OK)
    {
        return;
    }

    // 步骤 2：执行频率分析
    bsw_freq_analyzer_result_t result = {0};
    bsw_freq_analyzer_ret_t ret = bsw_freq_analyzer_analyze_n(s_snapshot, len, &result);

    if (ret != BSW_FREQ_ANALYZER_OK)
    {
        // 未检测到有效信号，保持前一次结果不变
        return;
    }

    // 步骤 3：缓存分析结果（0.1Hz 单位）
    s_last_detected_freq = result.freq_dhz;
    s_last_detected_energy = result.energy;

    // 步骤 4：注入 FSM 事件。
    // SCAN_LISTEN：每分析窗都注入——幅度表 max-hold 需要同频峰值更新，
    //              去重会吞掉驻留期内更高的满窗幅度（首中常为跨边界部分窗，偏低）；
    //              注入仅喂幅度表（无状态转换），每 200ms 一次安全。
    // SCAN：保持频率变化去重——1010 检测依赖 f0/f1 切换事件，同频无需重复注入。
    if (st == NODE_SCAN_LISTEN || result.freq_dhz != s_prev_freq)
    {
        bool freq_changed = (result.freq_dhz != s_prev_freq);
        s_prev_freq = result.freq_dhz;

        // 用检测到的频率信息调用 FSM 回调（0.1Hz 单位）
        app_node_fsm_on_sweep_detected(result.freq_dhz, result.amplitude, now_tick);

        if (freq_changed)
        {
            bsw_log("[FreqDetector] freq changed: %u.%uHz (energy=%lu)\r\n",
                    (unsigned)(result.freq_dhz / 10U), (unsigned)(result.freq_dhz % 10U),
                    (unsigned long)result.energy);
        }
    }
}

/**
 * @brief 获取最后检测到的频率
 * @return uint16_t 最后检测的频率（0.1Hz 单位）
 * @note 返回缓存值，非阻塞
 */
uint16_t app_freq_detector_get_last_freq(void)
{
    return s_last_detected_freq;
}

/**
 * @brief 获取最后检测到的信号能量
 * @return uint32_t 最后检测的能量值
 * @note 返回缓存值，非阻塞
 */
uint32_t app_freq_detector_get_last_energy(void)
{
    return s_last_detected_energy;
}
