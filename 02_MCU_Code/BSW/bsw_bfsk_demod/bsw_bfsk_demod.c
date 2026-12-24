/**
 * @file    bsw_bfsk_demod.c
 * @brief   BFSK 解调器 - BSW 层实现（半周期测频法）
 *
 * 原理：
 *   - TIM1 CH1 捕获上升沿（时刻 t_rise）
 *   - TIM1 CH2 捕获下降沿（时刻 t_fall）
 *   - 半周期 Δt = t_fall - t_rise（单位：TIM1 tick，5μs @ 200kHz，随扫频范围推导）
 *   - 频率估算：f_est ≈ TIM1计数时钟 / (2 × Δt) Hz
 *   - 频率判定（固定 ±5Hz 容差，频点以 0.1Hz 单位注入）：
 *       |f_est - f0| ≤ 5Hz → bit = 0
 *       |f_est - f1| ≤ 5Hz → bit = 1
 *       否则 → 噪声/错误，丢弃并复位
 *
 * 双流水线结构（拆流重构，逐步演进）：
 *   物理层只有一路比较器 + 一路 TIM1 输入捕获，周期只测一次；
 *   测出的半周期同时喂给两条"频点流水线"各自独立分类/窗口化/攒 bit。
 *   当前阶段（步骤 3）：上行/下行两条流水线按上层注入的频对各自独立启用，
 *   谁先凑出合法帧由上层（app_msg_receive）仲裁。
 *
 * 职责边界（重构后）：
 *   物理层：频率 → bit 流（只输出 bit，不解析帧结构）
 *   协议层：bit 流 → 帧对象（由 bsw_proto 负责）
 *
 * @dependency  bsw_bfsk_demod.h
 *              mcal_timer.h        (TIM1 IC 启停)
 *              stm32l4xx_hal_tim.h (HAL_TIM_IC_CaptureCallback 重写)
 */

#include "bsw_bfsk_demod.h"

#include <stddef.h>   /* NULL 定义 */
#include <string.h>   /* memset */
#include "FreeRTOS.h"  /* xTaskGetTickCountFromISR() */
#include "task.h"      /* FreeRTOS task API */
#include "mcal_timer.h"
#include "mcal_dac.h"   /* MCAL_DAC_FREQ_DECI_PER_HZ（0.1Hz 单位换算） */
#include "mcal_syscfg.h" /* TIM1 捕获计数时钟 / 比特周期 / 步进（扫频范围推导） */
#include "bsw_log.h"    /* 诊断日志（仅任务上下文调用点使用） */

/* ========== 解调配置参数 ========== */
#define DEMOD_TIM1_CLK_HZ         (MCAL_SYS_CFG_TIM1_IC_CNT_CLK_HZ)  /* TIM1 计数时钟（mcal_syscfg 推导，当前 200kHz，须与 mcal_timer.c TIM1 PSC 同源） */
#define DEMOD_HALF_PERIOD_SCALE   (DEMOD_TIM1_CLK_HZ / 2U)  /* 100000：半周期 tick = scale×10 / f_dhz（0.1Hz 单位） */
#define DEMOD_ARR_OVERFLOW        65536UL     /* TIM1 计数器回绕阈值 */
/* 边沿间隙上限（ms）：>此值视为长静默，强制复位管道。
 * 必须 < 327.68ms（65536 tick @200kHz 单次回绕补偿极限，超过则 t_full 混叠可落合法频带），
 * 且 ≫ 合法最大边沿间隙（20Hz 半周期 25ms，bit 边界混合周期 ≤~50ms）。取 300ms。 */
#define DEMOD_MAX_EDGE_GAP_MS     300U
#define DEMOD_FREQ_TOL_DHZ        (MCAL_SYS_CFG_SWEEP_STEP_DHZ / 2U)  /* 频率容差：半步进 ±5Hz（与 APP_MSG_FREQ_TOLERANCE 同源） */
#define DEMOD_PIPE_COUNT          2U          /* 解调流水线数量（上行/下行各一条） */
#define DEMOD_BIT_BUF_SIZE        256U        /* bit 缓冲区大小（256 bit = 32 字节）*/
#define DEMOD_MIN_BIT_DURATION_MS (MCAL_SYS_CFG_BIT_PERIOD_MS * 5U / 8U)  /* bit 最小持续时间（ms）= 62.5% 比特周期，低于此值视为噪声/偏移残留 */
/* A-1：连续 UNKNOWN 复位阈值。连续相位 DAC 切频在 bit 边界产生单个"混合周期"
 * （等效频率落 f0/f1 盲区）→ 单周期 UNKNOWN，是合法跳变的物理伪影而非噪声：
 * 跳过并保持窗口，让下一个纯新频周期经机制 2 正常 push 旧 bit。
 * 仅当连续 UNKNOWN 达本阈值（持续噪声/错频/停发）才复位流水线，提供明确出口。
 * 阈值=2：合法跳变最多 1 个混合周期，绝不会误复位；≥2 连续 UNKNOWN 必为异常。 */
#define DEMOD_UNKNOWN_RESET_STREAK  2U
#define DEMOD_FREQ_NOT_LOCKED     0U          /* 频率未锁定标志 */
/* 注：
 * - bit_period = 200ms（mcal_syscfg 推导），使用 125ms 作为门槛（62.5%）
 * - 低于 125ms → 要么是噪声，要么是启动偏移的尾部残留 → 丢弃
 * - ≥ 125ms → 足够长，说明是真实的 bit → push
 * - 不再依赖周期数判据（最高频点 100Hz 一个周期 10ms，周期数判据不可靠）
 *
 * f0/f1 最小间距由 app_scan_listen._select_freq_pair() 保证 ≥ 20Hz（2 步）。
 * 固定 ±5Hz 容差（50 个 0.1Hz）小于 20Hz 最小间距，故两频点不会误判。
 * TX 侧为 STM32 内置 DAC（TIM4 80MHz 晶振分频 + 100 点正弦表），频点处
 * 频率偏差 < 1Hz，±5Hz 余量充足。 */

/* ========== 静态上下文 ========== */

/* 边沿捕获状态机（完整周期验证） */
typedef enum {
    EDGE_WAIT_RISE1,   /* 等待第一个上升沿（周期起点） */
    EDGE_WAIT_FALL,    /* 等待下降沿（高电平结束） */
    EDGE_WAIT_RISE2,   /* 等待第二个上升沿（低电平结束，周期完整） */
} edge_state_t;

/* 频率识别结果（单个周期） */
typedef enum {
    FREQ_UNKNOWN = 0,  /* 未识别 / 无效 */
    FREQ_IS_F0   = 1,  /* 识别为 f0 */
    FREQ_IS_F1   = 2,  /* 识别为 f1 */
} freq_id_t;

/**
 * @brief 单条解调流水线（每个频点对一个，上行/下行各一条）
 * @details 边沿测量是共享的，但分类/窗口化/攒 bit 彼此独立，
 *          互不干涉，谁先凑出合法帧由上层（app_msg_receive）仲裁。
 */
typedef struct {
    /* 频率配置（从 app_msg_freq 注入本频道频对） */
    uint16_t f0_dhz;            /* 低频点（bit = 0，0.1Hz 单位） */
    uint16_t f1_dhz;            /* 高频点（bit = 1，0.1Hz 单位） */
    uint32_t f0_lo_ticks;       /* f0 +5Hz 对应的半周期 tick（下界） */
    uint32_t f0_hi_ticks;       /* f0 -5Hz 对应的半周期 tick（上界） */
    uint32_t f1_lo_ticks;       /* f1 +5Hz 对应的半周期 tick（下界） */
    uint32_t f1_hi_ticks;       /* f1 -5Hz 对应的半周期 tick（上界） */
    bool     enabled;           /* 该流水线是否启用（建链期可能只锁定一侧频对） */

    /* 时间窗口解调（基于 bit_period_ms + 频率切换同步，每流水线独立） */
    uint32_t window_start_tick;  /* 当前窗口起点（HAL_GetTick 兼容时间戳） */
    freq_id_t window_current_freq;  /* 当前窗口主导频率（用于切换检测） */
    uint16_t window_stable_count;   /* 当前频率连续稳定的周期数 */
    uint8_t  window_bit_pushed;     /* 当前窗口是否已 push bit（防重复） */
    uint8_t  unknown_streak;        /* A-1：连续 UNKNOWN 周期计数（命中已知频率或复位时清零） */

    /* bit 流缓冲（物理层职责：只输出 bit，不解析帧，每流水线独立） */
    uint8_t  bit_buf[DEMOD_BIT_BUF_SIZE];  /* bit 流缓冲 */
    uint16_t bit_count;                     /* 当前累积的 bit 数量 */
    uint16_t consumed_bits;                 /* 已 drain 输出给上层的 bit 数（增量游标） */
    bool     overflow;                      /* M2：本 pipe bit 缓冲曾满并复位（drain 时上报后清） */
    volatile bool session_reset;            /* ISR 复位后置位；任务 drain 原子取走，通知对应协议通道丢弃半帧 */
} demod_pipe_t;

typedef struct {
    bsw_bfsk_demod_state_t state;

    /* 边沿捕获状态机（共享：只有一路比较器 + TIM1，周期只测一次） */
    edge_state_t edge_state;
    uint32_t t_rise1;            /* 第一个上升沿时刻 */
    uint32_t t_fall;             /* 下降沿时刻 */
    uint32_t t_rise2;            /* 第二个上升沿时刻 */
    uint32_t last_edge_tick;     /* 最近一次处理边沿的 ms 时间戳（长间隙检测用） */

    /* 解调流水线（共享测量，各自独立分类/窗口/成帧） */
    demod_pipe_t pipe[DEMOD_PIPE_COUNT];

    /* 时间窗口解调（共享：协议层统一 bit_period） */
    uint32_t bit_period_ms;      /* 每个 bit 持续时间（协议层配置） */
} demod_ctx_t;

static demod_ctx_t s_ctx;  /* 全局静态变量自动零初始化 */

/* ========== 内部辅助函数（前向声明） ========== */
static void _reset_pipe(demod_pipe_t *pipe, uint32_t now_tick);
static void _reset_all(uint32_t now_tick);
static void _push_bit(demod_pipe_t *pipe, uint8_t bit);
static freq_id_t _classify_freq(const demod_pipe_t *pipe, uint32_t half_period);
static void _compute_pipe_bounds(demod_pipe_t *pipe);
static void _process_freq_result(demod_pipe_t *pipe, freq_id_t freq, uint32_t now_tick);
static void _launch(uint32_t now_tick);

/* ========== 内部辅助函数（实现） ========== */

/**
 * @brief   复位单条流水线的窗口与 bit 缓冲（检测到异常频率时调用）
 * @param   pipe     目标流水线
 * @param   now_tick 当前系统时刻（ms）
 *
 * @rationale: 只复位本流水线，不影响边沿测量与其他流水线；
 *             频率 UNKNOWN 只说明该频对没命中，另一频对可能仍然有效。
 */
static void _reset_pipe(demod_pipe_t *pipe, uint32_t now_tick)
{
    pipe->window_start_tick = now_tick;
    pipe->window_current_freq = FREQ_UNKNOWN;
    pipe->window_stable_count = 0;
    pipe->window_bit_pushed = 0;
    pipe->unknown_streak = 0u;

    /* 清空 bit 游标（数据靠覆盖，不 memset） */
    pipe->bit_count = 0;
    pipe->consumed_bits = 0;

    /* 复位即全新开始：清陈旧 overflow，防复位后 drain 误报致上层误丢半帧 */
    pipe->overflow = false;

    /* ISR 只置事件，不直接访问协议层；任务 drain 时复位同一通道的半帧状态。 */
    pipe->session_reset = true;
}

/**
 * @brief   复位共享边沿状态 + 所有流水线（启动 / 静默关闭 / stop 时调用）
 * @param   now_tick 当前系统时刻（ms）
 */
static void _reset_all(uint32_t now_tick)
{
    s_ctx.edge_state = EDGE_WAIT_RISE1;
    s_ctx.last_edge_tick = now_tick;

    for (uint8_t i = 0; i < DEMOD_PIPE_COUNT; ++i)
    {
        _reset_pipe(&s_ctx.pipe[i], now_tick);
    }
}

/**
 * @brief   依据固定 ±5Hz 容差，把实测半周期分到 f0 / f1 / 未知
 * @param   pipe        目标流水线（取其 f0/f1 tick 界）
 * @param   half_period 实测半周期（TIM1 tick）
 * @return  freq_id_t 分类结果
 */
static freq_id_t _classify_freq(const demod_pipe_t *pipe, uint32_t half_period)
{
    if ((half_period >= pipe->f0_lo_ticks) && (half_period <= pipe->f0_hi_ticks))
    {
        return FREQ_IS_F0;
    }
    if ((half_period >= pipe->f1_lo_ticks) && (half_period <= pipe->f1_hi_ticks))
    {
        return FREQ_IS_F1;
    }
    return FREQ_UNKNOWN;
}

/**
 * @brief   计算单条流水线的频点半周期 tick 上/下界（固定 ±5Hz）
 * @param   pipe 目标流水线（写入 f0/f1 的 lo/hi tick 界）
 *
 * @details 频点为 0.1Hz 单位：half_period_tick(f_dhz) = (TIM1时钟/2)×10 / f_dhz；
 *          频率上偏 5Hz（50 个 0.1Hz）→ tick 变小（lo），下偏 5Hz → tick 变大（hi）。
 *          故窗口为 [ticks_per_dhz/(f+tol), ticks_per_dhz/(f-tol)]。
 */
static void _compute_pipe_bounds(demod_pipe_t *pipe)
{
    uint32_t f0 = (uint32_t)pipe->f0_dhz;
    uint32_t f1 = (uint32_t)pipe->f1_dhz;

    /* 半周期 tick / 0.1Hz：(TIM1时钟/2) × 10 = 1_000_000（当前配置，uint32 安全） */
    uint32_t ticks_per_dhz = DEMOD_HALF_PERIOD_SCALE * MCAL_DAC_FREQ_DECI_PER_HZ;

    pipe->f0_lo_ticks = ticks_per_dhz / (f0 + DEMOD_FREQ_TOL_DHZ);
    pipe->f0_hi_ticks = ticks_per_dhz / (f0 - DEMOD_FREQ_TOL_DHZ);
    pipe->f1_lo_ticks = ticks_per_dhz / (f1 + DEMOD_FREQ_TOL_DHZ);
    pipe->f1_hi_ticks = ticks_per_dhz / (f1 - DEMOD_FREQ_TOL_DHZ);
}

/**
 * @brief   处理单个周期的频率判定结果（时间窗口累积 + 频率切换同步）
 * @param   pipe     目标流水线
 * @param   freq     本周期识别出的频率 (FREQ_IS_F0 / FREQ_IS_F1 / FREQ_UNKNOWN)
 * @param   now_tick 当前系统时刻（ms）
 *
 * @note    双重保底机制（解决时序对齐问题）：
 *
 *          机制 1：bit_period（200ms）时间窗口到期
 *            - 窗口内持续 ≥125ms 同一频率 → push bit
 *            - 重置窗口，继续下一个 bit
 *
 *          机制 2：频率切换检测（时序同步触发器）
 *            - 检测到频率从 f0→f1 或 f1→f0
 *            - 说明前面的窗口起点偏移了（波形早到了）
 *            - 立即：
 *              1) 如果前面频率持续 ≥125ms → push 该 bit
 *              2) 重置窗口起点为当前时刻（重新对齐）
 *              3) 开始新频率的计时
 *
 * @rationale: 为什么接收时间参数而非内部获取
 * - ISR 中禁止调用 HAL_GetTick()（与 FreeRTOS SysTick 冲突）
 * - 时间由调用者（ISR）从 xTaskGetTickCountFromISR() 获取
 */
static void _process_freq_result(demod_pipe_t *pipe, freq_id_t freq, uint32_t now_tick)
{
    if (freq == FREQ_UNKNOWN) {
        /* A-1：单个 UNKNOWN 多为连续相位切频的"混合周期"伪影（落 f0/f1 盲区），
         * 不是噪声。跳过本周期但保持窗口/在途 bit，让下一个纯新频周期经机制 2
         * 正常 push 旧 bit；避免复位摧毁合法跳变帧（整帧跳变 bit 全丢）。
         * 连续 UNKNOWN 达阈值才复位（持续噪声/错频/停发的明确出口）。 */
        pipe->unknown_streak++;
        if (pipe->unknown_streak >= DEMOD_UNKNOWN_RESET_STREAK) {
            _reset_pipe(pipe, now_tick);
        }
        return;
    }

    /* 命中已知频率（F0/F1）：清连续 UNKNOWN 计数 */
    pipe->unknown_streak = 0u;

    /* ---- 机制 2：频率切换检测（同步触发器） ---- */
    if (pipe->window_current_freq != FREQ_UNKNOWN
        && pipe->window_current_freq != freq) {
        /* 检测到频率切换！ */

        uint32_t window_elapsed = now_tick - pipe->window_start_tick;

        if (window_elapsed >= DEMOD_MIN_BIT_DURATION_MS
            && (pipe->window_bit_pushed == 0u)) {
            uint8_t bit = (pipe->window_current_freq == FREQ_IS_F0) ? 0u : 1u;
            _push_bit(pipe, bit);
            pipe->window_bit_pushed = 1u;
        }

        pipe->window_start_tick = now_tick;
        pipe->window_current_freq = freq;
        pipe->window_stable_count = 1u;
        pipe->window_bit_pushed = 0u;
        return;
    }

    /* ---- 同一频率连续出现，累积稳定性计数 ---- */
    if (pipe->window_current_freq == FREQ_UNKNOWN) {
        pipe->window_current_freq = freq;
        pipe->window_stable_count = 1;
    } else {
        ++pipe->window_stable_count;
    }

    /* ---- 机制 1：bit_period 时间窗口到期 ---- */
    uint32_t window_elapsed = now_tick - pipe->window_start_tick;

    if (window_elapsed >= s_ctx.bit_period_ms) {
        if (window_elapsed >= DEMOD_MIN_BIT_DURATION_MS
            && (pipe->window_bit_pushed == 0u)) {
            uint8_t bit = (pipe->window_current_freq == FREQ_IS_F0) ? 0u : 1u;
            _push_bit(pipe, bit);
        }

        pipe->window_start_tick = now_tick;
        pipe->window_current_freq = freq;
        pipe->window_stable_count = 1u;
        pipe->window_bit_pushed = 0u;
    }
}

/**
 * @brief   向指定流水线的 bit 缓冲区追加一个 bit
 * @param   pipe 目标流水线
 * @param   bit  0 或 1
 */
static void _push_bit(demod_pipe_t *pipe, uint8_t bit)
{
    /* M2：缓冲区满 → 仅复位本流水线并置 overflow 标志，由上层丢半帧后继续监听。
     * 不再置全局 DONE_ERR、不停 TIM1——另一通道仍可正常收帧。 */
    if (pipe->bit_count >= DEMOD_BIT_BUF_SIZE) {
        pipe->bit_count = 0;
        pipe->consumed_bits = 0;
        pipe->overflow = true;
        return;
    }

    /* 累积 bit 到缓冲区 */
    pipe->bit_buf[pipe->bit_count++] = bit ? 1u : 0u;
}

/* ========== 公共 API 实现 ========== */

bsw_bfsk_demod_ret_t bsw_bfsk_demod_init(void)
{
    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.state = BSW_BFSK_DEMOD_IDLE;
    return BSW_BFSK_DEMOD_OK;
}

/**
 * @brief   配置单条频点流水线的频对与启停态
 * @param   pipe   目标流水线
 * @param   f0_dhz 低频点（bit 0，0.1Hz 单位）
 * @param   f1_dhz 高频点（bit 1，0.1Hz 单位）
 * @return  true = 频对已锁定并写入，false = 频对未锁定（该侧禁用）
 *
 * @note    f0/f1 任一为 0（DEMOD_FREQ_NOT_LOCKED）即视为未锁定，禁用该流水线；
 *          否则强制 f0 < f1 后写入并置 enabled=true。f0 == f1 也视为无效并禁用。
 */
static bool _config_pipe(demod_pipe_t *pipe, uint16_t f0_dhz, uint16_t f1_dhz)
{
    if ((f0_dhz == DEMOD_FREQ_NOT_LOCKED) || (f1_dhz == DEMOD_FREQ_NOT_LOCKED)) {
        pipe->enabled = false;
        return false;
    }
    /* 频率下限守卫：频点必须大于容差，否则 tick 界计算中 f-tol 非正，
     * 导致除零/下溢；过低频对按无效处理，禁用该侧（两侧均无效时 start 返回 -1） */
    if ((f0_dhz <= DEMOD_FREQ_TOL_DHZ) || (f1_dhz <= DEMOD_FREQ_TOL_DHZ)) {
        pipe->enabled = false;
        return false;
    }
    if (f0_dhz == f1_dhz) {
        /* 频点不能相同，否则无法区分 bit 0/1 */
        pipe->enabled = false;
        return false;
    }
    if (f0_dhz > f1_dhz) {
        /* 强制 f0 < f1（协议约定：f0 低频 = bit 0，f1 高频 = bit 1） */
        uint16_t tmp = f0_dhz;
        f0_dhz = f1_dhz;
        f1_dhz = tmp;
    }
    pipe->f0_dhz = f0_dhz;
    pipe->f1_dhz = f1_dhz;
    pipe->enabled = true;
    return true;
}

bsw_bfsk_demod_ret_t bsw_bfsk_demod_start(uint16_t f0_a_dhz,
                                         uint16_t f1_a_dhz,
                                         uint16_t f0_b_dhz,
                                         uint16_t f1_b_dhz,
                                         uint32_t bit_period_ms,
                                         uint8_t local_addr,
                                         uint32_t now_tick)
{
    (void)local_addr;  /* 地址过滤由协议层负责，物理层不使用 */

    if (s_ctx.state != BSW_BFSK_DEMOD_IDLE) {
        return BSW_BFSK_DEMOD_ERR_STATE;
    }
    if (bit_period_ms == DEMOD_FREQ_NOT_LOCKED) {
        return BSW_BFSK_DEMOD_ERR_PARAM;
    }

    /* 两条频点流水线各自独立配置：任一侧频对未锁定则该侧禁用（enabled=false），
     * 至少一侧锁定才算有效启动，否则解调器无从调谐。
     * 注：f0/f1 最小间距由 app_scan_listen._select_freq_pair() 保证 ≥ 20Hz（2 步），
     *     解调器不再重复校验。 */
    bool a_locked = _config_pipe(&s_ctx.pipe[0], f0_a_dhz, f1_a_dhz);
    bool b_locked = _config_pipe(&s_ctx.pipe[1], f0_b_dhz, f1_b_dhz);
    if (!a_locked && !b_locked) {
        bsw_log("[DEMOD] start reject: no locked pair a=%u/%u b=%u/%u\r\n",
                (unsigned)f0_a_dhz, (unsigned)f1_a_dhz,
                (unsigned)f0_b_dhz, (unsigned)f1_b_dhz);
        return BSW_BFSK_DEMOD_ERR_PARAM;
    }

    /* 共享时间参数 */
    s_ctx.bit_period_ms = bit_period_ms;

    _launch(now_tick);
    return BSW_BFSK_DEMOD_OK;
}

/**
 * @brief   用已缓存参数真正启动硬件采样并进入 RUNNING
 * @param   now_tick 当前系统时刻（ms），来自 xTaskGetTickCount()
 *
 * @note    供 bsw_bfsk_demod_start() 调用
 */
static void _launch(uint32_t now_tick)
{
    /* 计算每条启用流水线的频点半周期 tick 上/下界（固定 ±5Hz） */
    for (uint8_t i = 0; i < DEMOD_PIPE_COUNT; ++i)
    {
        if (s_ctx.pipe[i].enabled)
        {
            _compute_pipe_bounds(&s_ctx.pipe[i]);
        }
    }

    /* 复位边沿状态 + 所有流水线 */
    _reset_all(now_tick);

    /* 启动 TIM1 IC */
    mcal_timer_ic_start(MCAL_TIMER_TIM1);

    s_ctx.state = BSW_BFSK_DEMOD_RUNNING;
}

bsw_bfsk_demod_ret_t bsw_bfsk_demod_stop(void)
{
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);

    /* 传递虚拟时间戳（stop 不需要实际时间，只用于重置） */
    _reset_all(0);
    s_ctx.state = BSW_BFSK_DEMOD_IDLE;
    return BSW_BFSK_DEMOD_OK;
}

void bsw_bfsk_demod_run(uint32_t now_tick)
{
    /* 解调器持续监听：不进行载波静默自动关闭 / 自动重开，
     * 仅在应用层离开 demod 子状态时由 app 调用 bsw_bfsk_demod_stop() 关闭。
     * 本函数仅保留 RUNNING 状态门控，无任何自动关闭路径。 */
    (void)now_tick;

    if (s_ctx.state != BSW_BFSK_DEMOD_RUNNING) {
        return;
    }
}

bsw_bfsk_demod_state_t bsw_bfsk_demod_get_state(void)
{
    return s_ctx.state;
}

bsw_bfsk_demod_ret_t bsw_bfsk_demod_drain_bits(uint8_t pipe_idx,
                                               uint8_t *bit_buf,
                                               uint16_t buf_bits,
                                               uint16_t *out_bit_count,
                                               bool *out_session_reset)
{
    if ((bit_buf == NULL) || (out_bit_count == NULL) || (out_session_reset == NULL)) {
        return BSW_BFSK_DEMOD_ERR_PARAM;
    }
    if (pipe_idx >= DEMOD_PIPE_COUNT) {
        return BSW_BFSK_DEMOD_ERR_PARAM;
    }
    *out_bit_count = 0u;
    *out_session_reset = false;

    /* 每条流水线独立 drain：上行/下行各自交付各自的 bit 流 */
    demod_pipe_t *pipe = &s_ctx.pipe[pipe_idx];

    /* 游标"读-拷-写"与 reset/overflow 检查/清零须对 ISR 原子：_reset_pipe /
     * _push_bit 溢出复位随时可能清零 bit_count/consumed_bits，落入本窗口
     * 会吞新 bit / 误喂旧 bit（帧 CRC 错）。临界区含至多 256 字节 memcpy
     * （~µs 级），有界；区内不打印（轮询 UART ms 级），WARN 移到出区后。 */
    bool overflow_seen = false;
    bool reset_seen = false;
    uint16_t new_bits = 0u;
    taskENTER_CRITICAL();
    /* 物理复位和溢出都必须在"无新增 bit"早退之前上报：
     * 复位后 bit_count 可能已归零，但对应协议半帧仍必须丢弃。 */
    if (pipe->session_reset) {
        pipe->session_reset = false;
        reset_seen = true;
    }
    if (pipe->overflow) {
        pipe->overflow = false;
        overflow_seen = true;
    }
    /* 逐 bit 交付：自上次 drain 以来新增多少 bit 就输出多少，不再按字节对齐 */
    if (pipe->bit_count > pipe->consumed_bits) {
        new_bits = (uint16_t)(pipe->bit_count - pipe->consumed_bits);
        if (new_bits > buf_bits) {
            new_bits = buf_bits;
        }
        /* bit_buf 每个元素存 0/1（占 1 字节），故 bit 数 = 元素数，直接整段拷贝 */
        memcpy(bit_buf, &pipe->bit_buf[pipe->consumed_bits], new_bits);
        pipe->consumed_bits += new_bits;
    }
    taskEXIT_CRITICAL();

    *out_session_reset = (reset_seen || overflow_seen);
    if (overflow_seen) {
        bsw_log("[DEMOD] pipe%u bit overflow\r\n", (unsigned)pipe_idx);
    }
    *out_bit_count = new_bits;
    return BSW_BFSK_DEMOD_OK;
}

/* ========== TIM1 IC 中断回调（HAL 层） ========== */

/**
 * @brief   HAL TIM1 输入捕获中断回调（重写 HAL 的 __weak 函数）
 * @param   htim  TIM 句柄
 * @note    完整周期验证：测高半周期 + 低半周期，对称性检查
 *          状态机流程：
 *            EDGE_WAIT_RISE1 → CH1上升沿 → EDGE_WAIT_FALL
 *            EDGE_WAIT_FALL  → CH2下降沿 → EDGE_WAIT_RISE2
 *            EDGE_WAIT_RISE2 → CH1上升沿 → 完整周期判定 → 回到 EDGE_WAIT_FALL
 *
 * @important FreeRTOS 兼容性：
 *            从 xTaskGetTickCountFromISR() 获取时间戳，避免调用 HAL_GetTick()
 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM1) {
        return;
    }

    if (s_ctx.state != BSW_BFSK_DEMOD_RUNNING) {
        return;
    }

    /* 获取当前时间戳（ISR 上下文） */
    uint32_t now_tick = xTaskGetTickCountFromISR();

    /* CH1: 上升沿捕获 */
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        uint32_t ccr1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);

        if (s_ctx.edge_state == EDGE_WAIT_RISE1) {
            /* 第一个上升沿：周期起点 */
            s_ctx.t_rise1 = ccr1;
            s_ctx.last_edge_tick = now_tick;
            s_ctx.edge_state = EDGE_WAIT_FALL;
        }
        else if (s_ctx.edge_state == EDGE_WAIT_RISE2) {
            /* 第二个上升沿：周期结束，开始完整周期验证 */
            s_ctx.t_rise2 = ccr1;

            /* 长间隙保护：静默 >300ms 后 16 位计数器单次回绕补偿会混叠
             * （>327.68ms 的间隙模 65536 可落合法频带 → 伪 bit）。
             * 用 ms 时间戳判间隙，超限则复位管道、以本上升沿全新起测。 */
            if ((uint32_t)(now_tick - s_ctx.last_edge_tick) > DEMOD_MAX_EDGE_GAP_MS) {
                _reset_all(now_tick);
                s_ctx.t_rise1 = ccr1;
                s_ctx.edge_state = EDGE_WAIT_FALL;
                s_ctx.last_edge_tick = now_tick;
                return;
            }

            /* 计算高半周期、低半周期、完整周期（处理溢出） */
            uint32_t t_high, t_low, t_full;

            if (s_ctx.t_fall >= s_ctx.t_rise1) {
                t_high = s_ctx.t_fall - s_ctx.t_rise1;
            } else {
                t_high = (DEMOD_ARR_OVERFLOW + s_ctx.t_fall) - s_ctx.t_rise1;
            }

            if (s_ctx.t_rise2 >= s_ctx.t_fall) {
                t_low = s_ctx.t_rise2 - s_ctx.t_fall;
            } else {
                t_low = (DEMOD_ARR_OVERFLOW + s_ctx.t_rise2) - s_ctx.t_fall;
            }

            if (s_ctx.t_rise2 >= s_ctx.t_rise1) {
                t_full = s_ctx.t_rise2 - s_ctx.t_rise1;
            } else {
                t_full = (DEMOD_ARR_OVERFLOW + s_ctx.t_rise2) - s_ctx.t_rise1;
            }

            /* 对称性检查：高半周期和低半周期必须接近 */
            int32_t asymmetry = (int32_t)t_high - (int32_t)t_low;
            if (asymmetry < 0) asymmetry = -asymmetry;

            /* 容差 = 完整周期的 25%（允许一定波形畸变） */
            uint32_t symmetry_tolerance = t_full / 4;

            if ((uint32_t)asymmetry > symmetry_tolerance) {
                /* 波形不对称，可能是噪声毛刺 → 丢弃，从下降沿重新开始 */
                s_ctx.edge_state = EDGE_WAIT_FALL;
                s_ctx.t_rise1 = s_ctx.t_rise2;  /* 当前上升沿作为新起点 */
                return;
            }

            /* 对称性检查通过，开始频率判定（用完整周期的一半） */
            uint32_t half_period = t_full / 2;

            /* 喂给所有启用流水线：各自独立分类 + 窗口化 + 攒 bit */
            for (uint8_t i = 0; i < DEMOD_PIPE_COUNT; ++i) {
                demod_pipe_t *pipe = &s_ctx.pipe[i];
                if (!pipe->enabled) {
                    continue;
                }
                freq_id_t detected_freq = _classify_freq(pipe, half_period);
                _process_freq_result(pipe, detected_freq, now_tick);
            }

            /* 继续下一周期 */
            s_ctx.edge_state = EDGE_WAIT_FALL;
            s_ctx.t_rise1 = s_ctx.t_rise2;
            s_ctx.last_edge_tick = now_tick;
        }
    }
    /* CH2: 下降沿捕获 */
    else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) {
        if (s_ctx.edge_state != EDGE_WAIT_FALL) {
            return;  /* 没有对应的上升沿，丢弃 */
        }

        if ((uint32_t)(now_tick - s_ctx.last_edge_tick) > DEMOD_MAX_EDGE_GAP_MS) {
            _reset_all(now_tick);   /* 长静默：复位，等下一个上升沿全新起测 */
            return;
        }

        uint32_t ccr2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
        s_ctx.t_fall = ccr2;
        s_ctx.last_edge_tick = now_tick;
        s_ctx.edge_state = EDGE_WAIT_RISE2;  /* 等待第二个上升沿 */
    }
}
