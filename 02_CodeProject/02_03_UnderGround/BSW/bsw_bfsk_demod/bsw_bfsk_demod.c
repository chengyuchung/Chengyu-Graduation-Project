/**
 * @file    bsw_bfsk_demod.c
 * @brief   BFSK 解调器 - BSW 层实现（半周期测频法）
 *
 * 原理：
 *   - TIM1 CH1 捕获上升沿（时刻 t_rise）
 *   - TIM1 CH2 捕获下降沿（时刻 t_fall）
 *   - 半周期 Δt = t_fall - t_rise（单位：TIM1 tick，100ns @ 10MHz）
 *   - 频率估算：f_est ≈ 10_000_000 / (2 × Δt) Hz
 *   - 频率判定（固定 ±10Hz 容差）：
 *       |f_est - f0| ≤ 10Hz → bit = 0
 *       |f_est - f1| ≤ 10Hz → bit = 1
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
#include "mcal_gpio.h"  /* 比较器电路使能控制 */

/* ========== 比较器电路控制宏 ========== */
#define COMPARATOR_OPEN()   mcal_gpio_write(GPIO_PIN_COMP_EN, GPIO_HIGH)  /* 使能比较器电路 */
#define COMPARATOR_CLOSE()  mcal_gpio_write(GPIO_PIN_COMP_EN, GPIO_LOW)   /* 关闭比较器电路（节省功耗） */

/* ========== 解调配置参数 ========== */
#define DEMOD_TIM1_CLK_HZ         10000000U   /* TIM1 时钟频率 (80MHz / 8 分频) */
#define DEMOD_HALF_PERIOD_SCALE   (DEMOD_TIM1_CLK_HZ / 2U)  /* 5000000：半周期 tick = scale / f */
#define DEMOD_ARR_OVERFLOW        65536UL     /* TIM1 计数器回绕阈值 */
#define DEMOD_FREQ_TOL_HZ         10U         /* 频率容差：固定 ±10Hz（替代旧百分比容差） */
#define DEMOD_PIPE_COUNT          2U          /* 解调流水线数量（上行/下行各一条） */
#define DEMOD_BIT_BUF_SIZE        256U        /* bit 缓冲区大小（256 bit = 32 字节）*/
#define DEMOD_MIN_BIT_DURATION_MS 25U         /* bit 最小持续时间（ms），低于此值视为噪声/偏移残留 */
#define DEMOD_FREQ_NOT_LOCKED     0U          /* 频率未锁定标志 */
/* 注：
 * - bit_period = 40ms，使用 25ms 作为门槛（62.5%）
 * - 低于 25ms → 要么是噪声，要么是启动偏移的尾部残留 → 丢弃
 * - ≥ 25ms → 足够长，说明是真实的 bit → push
 * - 不再依赖周期数判据（1025Hz 一个周期才 1ms，周期数判据不可靠）
 *
 * f0/f1 最小间距由 app_scan_listen._select_freq_pair() 保证 ≥ 150Hz。
 * 固定 ±10Hz 容差远小于 150Hz 最小间距，故两频点不会误判。
 * TX 侧为 AD9833（25MHz/28bit，分辨率 0.093Hz），晶振 MCLK 下 1025Hz 处
 * 偏差 < 0.1Hz，±10Hz 余量充足。 */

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
    uint16_t f0_hz;             /* 低频点（bit = 0） */
    uint16_t f1_hz;             /* 高频点（bit = 1） */
    uint32_t f0_lo_ticks;       /* f0 +10Hz 对应的半周期 tick（下界） */
    uint32_t f0_hi_ticks;       /* f0 -10Hz 对应的半周期 tick（上界） */
    uint32_t f1_lo_ticks;       /* f1 +10Hz 对应的半周期 tick（下界） */
    uint32_t f1_hi_ticks;       /* f1 -10Hz 对应的半周期 tick（上界） */
    bool     enabled;           /* 该流水线是否启用（建链期可能只锁定一侧频对） */

    /* 时间窗口解调（基于 bit_period_ms + 频率切换同步，每流水线独立） */
    uint32_t window_start_tick;  /* 当前窗口起点（HAL_GetTick 兼容时间戳） */
    freq_id_t window_current_freq;  /* 当前窗口主导频率（用于切换检测） */
    uint16_t window_stable_count;   /* 当前频率连续稳定的周期数 */
    uint8_t  window_bit_pushed;     /* 当前窗口是否已 push bit（防重复） */

    /* bit 流缓冲（物理层职责：只输出 bit，不解析帧，每流水线独立） */
    uint8_t  bit_buf[DEMOD_BIT_BUF_SIZE];  /* bit 流缓冲 */
    uint16_t bit_count;                     /* 当前累积的 bit 数量 */
    uint16_t consumed_bits;                 /* 已 drain 输出给上层的 bit 数（增量游标） */
} demod_pipe_t;

typedef struct {
    bsw_bfsk_demod_state_t state;

    /* 边沿捕获状态机（共享：只有一路比较器 + TIM1，周期只测一次） */
    edge_state_t edge_state;
    uint32_t t_rise1;            /* 第一个上升沿时刻 */
    uint32_t t_fall;             /* 下降沿时刻 */
    uint32_t t_rise2;            /* 第二个上升沿时刻 */

    /* 解调流水线（共享测量，各自独立分类/窗口/成帧） */
    demod_pipe_t pipe[DEMOD_PIPE_COUNT];

    /* 时间窗口解调（共享：协议层统一 bit_period） */
    uint32_t bit_period_ms;      /* 每个 bit 持续时间（协议层配置） */

    /* 超时/静默管理（共享） */
    uint32_t timeout_ms;         /* 缓存上层监听超时（ms），供冷却重开复用 */
    uint32_t timeout_tick;       /* 超时阈值（ms） */
    uint32_t last_edge_tick;     /* 最近一次 TIM1 跳变时刻（ms），供载波静默判定采集结束 */
    uint32_t off_retry_deadline; /* 静默关闭后冷却到期时刻（ms），到点自动重开 */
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
#if !DEMOD_ALWAYS_ON
static void _demod_enter_off(uint32_t now_tick);
#endif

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

    /* 清空 bit 游标（数据靠覆盖，不 memset） */
    pipe->bit_count = 0;
    pipe->consumed_bits = 0;
}

/**
 * @brief   复位共享边沿状态 + 所有流水线（启动 / 静默关闭 / stop 时调用）
 * @param   now_tick 当前系统时刻（ms）
 */
static void _reset_all(uint32_t now_tick)
{
    s_ctx.edge_state = EDGE_WAIT_RISE1;

    for (uint8_t i = 0; i < DEMOD_PIPE_COUNT; ++i)
    {
        _reset_pipe(&s_ctx.pipe[i], now_tick);
    }
}

/**
 * @brief   依据固定 ±10Hz 容差，把实测半周期分到 f0 / f1 / 未知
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
 * @brief   计算单条流水线的频点半周期 tick 上/下界（固定 ±10Hz）
 * @param   pipe 目标流水线（写入 f0/f1 的 lo/hi tick 界）
 *
 * @details half_period_tick(f) = 5_000_000 / f；
 *          频率上偏 10Hz → tick 变小（lo），下偏 10Hz → tick 变大（hi）。
 *          故窗口为 [scale/(f+10), scale/(f-10)]。
 */
static void _compute_pipe_bounds(demod_pipe_t *pipe)
{
    uint32_t f0 = (uint32_t)pipe->f0_hz;
    uint32_t f1 = (uint32_t)pipe->f1_hz;

    pipe->f0_lo_ticks = DEMOD_HALF_PERIOD_SCALE / (f0 + DEMOD_FREQ_TOL_HZ);
    pipe->f0_hi_ticks = DEMOD_HALF_PERIOD_SCALE / (f0 - DEMOD_FREQ_TOL_HZ);
    pipe->f1_lo_ticks = DEMOD_HALF_PERIOD_SCALE / (f1 + DEMOD_FREQ_TOL_HZ);
    pipe->f1_hi_ticks = DEMOD_HALF_PERIOD_SCALE / (f1 - DEMOD_FREQ_TOL_HZ);
}

/**
 * @brief   处理单个周期的频率判定结果（时间窗口累积 + 频率切换同步）
 * @param   pipe     目标流水线
 * @param   freq     本周期识别出的频率 (FREQ_IS_F0 / FREQ_IS_F1 / FREQ_UNKNOWN)
 * @param   now_tick 当前系统时刻（ms）
 *
 * @note    双重保底机制（解决时序对齐问题）：
 *
 *          机制 1：40ms 时间窗口到期
 *            - 窗口内持续 ≥25ms 同一频率 → push bit
 *            - 重置窗口，继续下一个 bit
 *
 *          机制 2：频率切换检测（时序同步触发器）
 *            - 检测到频率从 f0→f1 或 f1→f0
 *            - 说明前面的窗口起点偏移了（波形早到了）
 *            - 立即：
 *              1) 如果前面频率持续 ≥25ms → push 该 bit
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
        /* 无效周期（该频对未命中） → 复位本流水线 */
        _reset_pipe(pipe, now_tick);
        return;
    }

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

    /* ---- 机制 1：40ms 时间窗口到期 ---- */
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
    /* 检查缓冲区是否已满 */
    if (pipe->bit_count >= DEMOD_BIT_BUF_SIZE) {
        /* 缓冲区满，停止接收（标记为错误） */
        s_ctx.state = BSW_BFSK_DEMOD_DONE_ERR;
        mcal_timer_ic_stop(MCAL_TIMER_TIM1);
        COMPARATOR_CLOSE();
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
 * @param   f0_hz  低频点（bit 0）
 * @param   f1_hz  高频点（bit 1）
 * @return  true = 频对已锁定并写入，false = 频对未锁定（该侧禁用）
 *
 * @note    f0/f1 任一为 0（DEMOD_FREQ_NOT_LOCKED）即视为未锁定，禁用该流水线；
 *          否则强制 f0 < f1 后写入并置 enabled=true。f0 == f1 也视为无效并禁用。
 */
static bool _config_pipe(demod_pipe_t *pipe, uint16_t f0_hz, uint16_t f1_hz)
{
    if ((f0_hz == DEMOD_FREQ_NOT_LOCKED) || (f1_hz == DEMOD_FREQ_NOT_LOCKED)) {
        pipe->enabled = false;
        return false;
    }
    if (f0_hz == f1_hz) {
        /* 频点不能相同，否则无法区分 bit 0/1 */
        pipe->enabled = false;
        return false;
    }
    if (f0_hz > f1_hz) {
        /* 强制 f0 < f1（协议约定：f0 低频 = bit 0，f1 高频 = bit 1） */
        uint16_t tmp = f0_hz;
        f0_hz = f1_hz;
        f1_hz = tmp;
    }
    pipe->f0_hz = f0_hz;
    pipe->f1_hz = f1_hz;
    pipe->enabled = true;
    return true;
}

bsw_bfsk_demod_ret_t bsw_bfsk_demod_start(uint16_t f0_a_hz,
                                         uint16_t f1_a_hz,
                                         uint16_t f0_b_hz,
                                         uint16_t f1_b_hz,
                                         uint32_t bit_period_ms,
                                         uint32_t timeout_ms,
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
     * 注：f0/f1 最小间距由 app_scan_listen._select_freq_pair() 保证 ≥ 150Hz，
     *     解调器不再重复校验。 */
    bool a_locked = _config_pipe(&s_ctx.pipe[0], f0_a_hz, f1_a_hz);
    bool b_locked = _config_pipe(&s_ctx.pipe[1], f0_b_hz, f1_b_hz);
    if (!a_locked && !b_locked) {
        return BSW_BFSK_DEMOD_ERR_PARAM;
    }

    /* 共享时间参数 */
    s_ctx.bit_period_ms = bit_period_ms;
    s_ctx.timeout_ms = timeout_ms;

    _launch(now_tick);
    return BSW_BFSK_DEMOD_OK;
}

/**
 * @brief   用已缓存参数真正启动硬件采样并进入 RUNNING
 * @param   now_tick 当前系统时刻（ms），来自 xTaskGetTickCount()
 *
 * @note    供 bsw_bfsk_demod_start() 与静默冷却重开共用
 */
static void _launch(uint32_t now_tick)
{
    /* 计算每条启用流水线的频点半周期 tick 上/下界（固定 ±10Hz） */
    for (uint8_t i = 0; i < DEMOD_PIPE_COUNT; ++i)
    {
        if (s_ctx.pipe[i].enabled)
        {
            _compute_pipe_bounds(&s_ctx.pipe[i]);
        }
    }

    /* 复位边沿状态 + 所有流水线 */
    _reset_all(now_tick);

    /* 初始化静默判定基准：启动时尚无跳变，以当前时刻为基准 */
    s_ctx.last_edge_tick = now_tick;

    /* 设置超时（使用传入的 now_tick，不调用 HAL_GetTick()） */
    s_ctx.timeout_tick = now_tick + s_ctx.timeout_ms;

    /* 使能比较器电路（正弦波→方波转换） */
    COMPARATOR_OPEN();

    /* 启动 TIM1 IC */
    mcal_timer_ic_start(MCAL_TIMER_TIM1);

    s_ctx.state = BSW_BFSK_DEMOD_RUNNING;
}

#if !DEMOD_ALWAYS_ON
/**
 * @brief   载波静默判定后关闭解调器，进入冷却态等待自动重开
 * @param   now_tick 当前系统时刻（ms）
 */
static void _demod_enter_off(uint32_t now_tick)
{
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);
    COMPARATOR_CLOSE();

    /* 丢弃残留 bit（未凑成帧的尾部噪声），重开时从头开始 */
    _reset_all(now_tick);

    s_ctx.off_retry_deadline = now_tick + DEMOD_OFF_RETRY_MS;
    s_ctx.state = BSW_BFSK_DEMOD_OFF;
}
#endif

bsw_bfsk_demod_ret_t bsw_bfsk_demod_stop(void)
{
    mcal_timer_ic_stop(MCAL_TIMER_TIM1);

    /* 关闭比较器电路（节省功耗） */
    COMPARATOR_CLOSE();

    /* 传递虚拟时间戳（stop 不需要实际时间，只用于重置） */
    _reset_all(0);
    s_ctx.state = BSW_BFSK_DEMOD_IDLE;
    return BSW_BFSK_DEMOD_OK;
}

void bsw_bfsk_demod_run(uint32_t now_tick)
{
#if DEMOD_ALWAYS_ON
    /* 常开模式：不进行载波静默检测，也无超时兜底。
     * 解调器保持 RUNNING 持续监听，仅在应用层离开 demod 子状态时由 app 调用 stop 关闭。 */
    (void)now_tick;
    return;
#else
    /* 静默模式：静默关闭后进入冷却态，到期自动重开 */
    if (s_ctx.state == BSW_BFSK_DEMOD_OFF) {
        if ((int32_t)(now_tick - s_ctx.off_retry_deadline) >= 0) {
            _launch(now_tick);
        }
        return;
    }

    if (s_ctx.state != BSW_BFSK_DEMOD_RUNNING) {
        return;
    }

    /* 载波静默检测：连续 DEMOD_SILENCE_TIMEOUT_MS 无跳变 → 判定采集结束并关闭 */
    if ((int32_t)(now_tick - s_ctx.last_edge_tick) >= (int32_t)DEMOD_SILENCE_TIMEOUT_MS) {
        _demod_enter_off(now_tick);
        return;
    }

    /* 超时兜底：载波既未停也未收齐（是否成帧由上层据 proto 状态另行判定） */
    if ((int32_t)(now_tick - s_ctx.timeout_tick) >= 0) {
        mcal_timer_ic_stop(MCAL_TIMER_TIM1);
        COMPARATOR_CLOSE();
        s_ctx.state = BSW_BFSK_DEMOD_DONE_TIMEOUT;
    }
#endif
}

bsw_bfsk_demod_state_t bsw_bfsk_demod_get_state(void)
{
    return s_ctx.state;
}

bsw_bfsk_demod_ret_t bsw_bfsk_demod_drain_bits(uint8_t pipe_idx,
                                               uint8_t *bit_buf,
                                               uint16_t buf_bits,
                                               uint16_t *out_bit_count)
{
    if ((bit_buf == NULL) || (out_bit_count == NULL)) {
        return BSW_BFSK_DEMOD_ERR_PARAM;
    }
    if (pipe_idx >= DEMOD_PIPE_COUNT) {
        return BSW_BFSK_DEMOD_ERR_PARAM;
    }
    *out_bit_count = 0u;

    /* 每条流水线独立 drain：上行/下行各自交付各自的 bit 流 */
    demod_pipe_t *pipe = &s_ctx.pipe[pipe_idx];

    /* 逐 bit 交付：自上次 drain 以来新增多少 bit 就输出多少，不再按字节对齐 */
    if (pipe->bit_count <= pipe->consumed_bits) {
        return BSW_BFSK_DEMOD_OK;  /* 无新增 bit */
    }

    uint16_t new_bits = (uint16_t)(pipe->bit_count - pipe->consumed_bits);
    if (new_bits > buf_bits) {
        new_bits = buf_bits;
    }

    /* bit_buf 每个元素存 0/1（占 1 字节），故 bit 数 = 元素数，直接整段拷贝 */
    memcpy(bit_buf, &pipe->bit_buf[pipe->consumed_bits], new_bits);
    pipe->consumed_bits += new_bits;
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

    /* 任何 TIM1 跳变都代表载波仍在，刷新静默判定基准 */
    s_ctx.last_edge_tick = now_tick;

    /* CH1: 上升沿捕获 */
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        uint32_t ccr1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);

        if (s_ctx.edge_state == EDGE_WAIT_RISE1) {
            /* 第一个上升沿：周期起点 */
            s_ctx.t_rise1 = ccr1;
            s_ctx.edge_state = EDGE_WAIT_FALL;
        }
        else if (s_ctx.edge_state == EDGE_WAIT_RISE2) {
            /* 第二个上升沿：周期结束，开始完整周期验证 */
            s_ctx.t_rise2 = ccr1;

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
        }
    }
    /* CH2: 下降沿捕获 */
    else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) {
        if (s_ctx.edge_state != EDGE_WAIT_FALL) {
            return;  /* 没有对应的上升沿，丢弃 */
        }

        uint32_t ccr2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
        s_ctx.t_fall = ccr2;
        s_ctx.edge_state = EDGE_WAIT_RISE2;  /* 等待第二个上升沿 */
    }
}

/* ========== 兼容旧接口（占位） ========== */

void bsw_bfsk_demod_on_ic_edge(uint32_t tick_us)
{
    /* 此函数已废弃，实际解调逻辑在 HAL_TIM_IC_CaptureCallback() 中实现 */
    (void)tick_us;
}
