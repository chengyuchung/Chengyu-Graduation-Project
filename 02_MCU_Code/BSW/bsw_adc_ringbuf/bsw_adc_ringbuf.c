/**
 * @file    bsw_adc_ringbuf.c
 * @brief   ADC1 环形缓冲区 - BSW 层实现
 *
 * 模块自带的 512 点环形 buffer（POW2_CEIL(窗口)，mcal_syscfg 推导）
 * 直接作为 ADC1 DMA 的目标地址：
 *
 *   HAL_ADC_Start_DMA(s_buf, 512)
 *   ↓
 *   硬件按 TIM6 TRGO 节奏（采样率 = 最大扫频频率×10，当前 1000 Hz）持续写：
 *     s_buf[0..255]   → ConvHalfCplt 中断 → _dma_half_cb → s_write_idx = 256
 *     s_buf[256..511] → ConvCplt 中断     → _dma_cplt_cb → s_write_idx = 0 (wrap)
 *   ↓
 *   上层 snapshot()/read() 关中断读 s_buf 拷贝到 out。
 *
 * 关键设计：
 *   - s_buf 必须 32 位对齐（STM32L4 DMA source/dest 硬要求），用 aligned(4)。
 *   - s_write_idx 是 volatile，但不互斥：写者唯一（DMA 中断），
 *     读者关中断独享拷贝临界区。
 *   - s_data_ready 在首次 cplt_cb 时置 1，表示完整 CAPACITY 点均已覆盖真实数据；
 *     首轮未满时 snapshot_n() 结合 DMA CNDTR 判断当前真实采样数是否覆盖请求窗口。
 *
 * @dependency   mcal_adc, bsw_log
 */

#include "bsw_adc_ringbuf.h"
#include "mcal_adc.h"
#include "mcal_timer.h"
#include "mcal_dma.h"   /* H2：实时读 DMA 剩余计数推算写位置 */
#include "bsw_log.h"

#include <string.h>

/* ========== 编译期断言（用 #if/#error 实现，兼容 ARMCC 5.06 的 C90） ========== */

#if (((BSW_ADC_RINGBUF_CAPACITY) & ((BSW_ADC_RINGBUF_CAPACITY) - 1u)) != 0u)
#error "BSW_ADC_RINGBUF_CAPACITY must be a power of 2"
#endif

#if ((BSW_ADC_RINGBUF_WINDOW_LEN) > (BSW_ADC_RINGBUF_CAPACITY))
#error "BSW_ADC_RINGBUF_WINDOW_LEN must not exceed BSW_ADC_RINGBUF_CAPACITY"
#endif

#if ((BSW_ADC_RINGBUF_CAPACITY) > (2u * (BSW_ADC_RINGBUF_WINDOW_LEN)))
#error "default WINDOW_LEN should be >= CAPACITY/2 (POW2_CEIL guarantees this; design sanity)"
#endif

/* ========== 私有状态 ========== */

/**
 * DMA 直接写入的目标 buffer。
 * C99 静态数组已天然 ≥ 4 字节对齐（uint16_t 数组 ≥ uint16_t 对齐，
 * 通常为 2 字节），但 DMA 要求 4 字节对齐，显式声明。
 */
static uint16_t s_buf[BSW_ADC_RINGBUF_CAPACITY] __attribute__((aligned(4)));

/**
 * 停止采样时的写位置回退值（指向"待写入"格）。
 * 由 DMA 半传输/全传输回调更新；运行中读者改用 _write_pos() 实时推算，
 * 仅在 !s_running 时回退到本值。
 */
static volatile uint16_t s_write_idx = 0;

/** 首次全传输完成标志：整圈后所有位置均已覆盖真实采样，可读任意历史窗口。 */
static volatile uint8_t  s_data_ready = 0;

/** 模块初始化标志。 */
static volatile uint8_t  s_inited = 0;

/** 采样运行标志（enable/disable 幂等控制）。 */
static volatile uint8_t  s_running = 0;

/* ========== DMA 回调（中断上下文） ========== */

static void _dma_half_cb(uint16_t *buf, uint32_t len)
{
    (void)buf;
    (void)len;
    /* DMA 已写到半容量处，下一个待写位置就是 CAPACITY/2。 */
    s_write_idx = (uint16_t)(BSW_ADC_RINGBUF_CAPACITY >> 1);   /* = 256（当前配置） */
}

static void _dma_cplt_cb(uint16_t *buf, uint32_t len)
{
    (void)buf;
    (void)len;
    /* DMA 已写完 s_buf[CAPACITY-1] 并回环到 s_buf[0]，下一个待写位置 0。 */
    s_write_idx = 0;
    s_data_ready = 1;
}

/**
 * @brief  实时推算 DMA 当前写位置（H2 修复）
 * @retval 下一个待写格索引 [0, CAPACITY)
 * @details 运行中由 DMA 剩余计数 CNDTR 实时推算：已写点数 = CAPACITY - CNDTR，
 *          即下一个待写位置。粒度为单采样点（1ms），而非半缓冲回调的 256ms。
 *          这样 100ms 能量窗在采满 100ms 后即为真实采样，calc_rms_sq 不再恒读
 *          memset 零 → LBT/噪声监测能量检测恢复有效。
 *          停止时 DMA 不再推进，回退到回调维护的 s_write_idx。
 * @note   须在读者关中断临界区内调用，与随后的 memcpy 保持一致快照。
 */
static uint16_t _write_pos(void)
{
    if (s_running) {
        uint32_t remaining = __HAL_DMA_GET_COUNTER(mcal_dma_get_handle_adc1());
        return (uint16_t)(((uint32_t)BSW_ADC_RINGBUF_CAPACITY - remaining)
                          & BSW_ADC_RINGBUF_CAPACITY_MASK);
    }
    return s_write_idx;
}

/* ================================================================ */
/*                           公共接口实现                            */
/* ================================================================ */

bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_init(void)
{
    if (s_inited) {
        return BSW_ADC_RINGBUF_OK;
    }

    /* 先注册回调（DMA 启动由 enable() 统一控制，实现状态机按需启停） */
    if (mcal_adc_register_dma_half(MCAL_ADC_DEV1, _dma_half_cb) != MCAL_ADC_OK) {
        return BSW_ADC_RINGBUF_ERR_STATE;
    }
    if (mcal_adc_register_dma_cplt(MCAL_ADC_DEV1, _dma_cplt_cb) != MCAL_ADC_OK) {
        return BSW_ADC_RINGBUF_ERR_STATE;
    }

    s_write_idx  = 0;
    s_data_ready = 0;
    s_running    = 0;
    s_inited     = 1;

    bsw_log("[ADC_RINGBUF] init OK (hw not started, use enable() to start sampling)\r\n");

    return BSW_ADC_RINGBUF_OK;
}

bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_deinit(void)
{
    if (!s_inited) {
        return BSW_ADC_RINGBUF_OK;
    }

    /* 先停硬件（disable），再注销回调 */
    (void)mcal_timer_base_stop(MCAL_TIMER_TIM6);
    (void)mcal_adc_stop_dma(MCAL_ADC_DEV1);
    (void)mcal_adc_register_dma_half(MCAL_ADC_DEV1, (mcal_adc_dma_half_cb_t)NULL);
    (void)mcal_adc_register_dma_cplt(MCAL_ADC_DEV1, (mcal_adc_dma_cplt_cb_t)NULL);

    s_write_idx  = 0;
    s_data_ready = 0;
    s_running    = 0;
    s_inited     = 0;

    bsw_log("[ADC_RINGBUF] deinit OK\r\n");
    return BSW_ADC_RINGBUF_OK;
}

/* 静默原语：成功/失败均不打印（调用点可能处于关中断临界区，
 * 轮询 UART 打印会屏蔽采样/解调中断），失败可观测性由调用方承担。 */
bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_enable(void)
{
    if (!s_inited) {
        return BSW_ADC_RINGBUF_ERR_STATE;
    }
    if (s_running) {
        return BSW_ADC_RINGBUF_OK;   /* 幂等 */
    }

    /* 清空 buffer，避免上电尖峰残留值污染首窗口（协议 §一） */
    memset(s_buf, 0, sizeof(s_buf));
    s_write_idx  = 0;
    s_data_ready = 0;

    /* 重启 DMA（复位 DMA 内部状态，确保从头写入 s_buf） */
    if (mcal_adc_start_dma(MCAL_ADC_DEV1, s_buf, BSW_ADC_RINGBUF_CAPACITY)
        != MCAL_ADC_OK) {
        return BSW_ADC_RINGBUF_ERR_STATE;
    }

    /* 启动 TIM6 触发源（TRGO → ADC1，采样率随扫频推导，当前 1000 Hz） */
    mcal_timer_base_start(MCAL_TIMER_TIM6);

    s_running = 1;
    return BSW_ADC_RINGBUF_OK;
}

/* 静默原语：同 enable()，内部不打印，临界区内调用安全。 */
bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_disable(void)
{
    if (!s_inited) {
        return BSW_ADC_RINGBUF_OK;
    }
    if (!s_running) {
        return BSW_ADC_RINGBUF_OK;   /* 幂等 */
    }

    /* 顺序：先停触发源（TIM6），再停搬运（DMA） */
    mcal_timer_base_stop(MCAL_TIMER_TIM6);
    (void)mcal_adc_stop_dma(MCAL_ADC_DEV1);

    s_running = 0;
    return BSW_ADC_RINGBUF_OK;
}

bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_snapshot_n(uint16_t *out, uint16_t len)
{
    if (!s_inited) {
        return BSW_ADC_RINGBUF_ERR_STATE;
    }
    if (out == NULL) {
        return BSW_ADC_RINGBUF_ERR_PARAM;
    }
    if (len == 0u || len > (uint16_t)BSW_ADC_RINGBUF_CAPACITY) {
        return BSW_ADC_RINGBUF_ERR_PARAM;
    }

    /* 关中断拷贝临界区。
     * 拷贝量：最多 800 字节（400 点 × uint16，单段或双段合计）。
     * STM32L4 @ 80 MHz memcpy 实测 < 5 μs，对采样节奏（当前 1000 Hz）无感。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    /* 运行状态与首轮采满判定必须和写位置读取处于同一临界区。
     * 首次整圈前用 DMA CNDTR 得到本轮真实已写点数；不足 len 时拒绝返回，
     * 防止 enable() 清零区与真实 DC 偏置拼接成阶跃，产生伪 Goertzel 频点。 */
    if (!s_running) {
        __set_PRIMASK(primask);
        return BSW_ADC_RINGBUF_ERR_STATE;
    }
    if (!s_data_ready) {
        const uint32_t remaining = __HAL_DMA_GET_COUNTER(mcal_dma_get_handle_adc1());
        const uint32_t written = (uint32_t)BSW_ADC_RINGBUF_CAPACITY - remaining;
        if (written < (uint32_t)len) {
            __set_PRIMASK(primask);
            return BSW_ADC_RINGBUF_ERR_NOT_READY;
        }
    }

    /* write_idx 指向"下一个待写"位置 → 最新一点是 write_idx - 1
     * 起点（最旧一点）= write_idx - len */
    const uint16_t write_idx = _write_pos();
    const uint16_t start     = (uint16_t)((write_idx
                                          + (uint16_t)BSW_ADC_RINGBUF_CAPACITY
                                          - len)
                                         & BSW_ADC_RINGBUF_CAPACITY_MASK);

    /* 拷贝 [start, start+len) 区间，按时间正序 → out[0..len)
     * len ≤ CAPACITY：窗口至多跨一次回绕边界，用最多两段 memcpy 即可
     * （对任意 len 成立，不限于默认窗口）。 */
    const uint32_t dist_to_end = (uint32_t)BSW_ADC_RINGBUF_CAPACITY - (uint32_t)start;
    const uint16_t first_chunk = (dist_to_end < (uint32_t)len)
                                 ? (uint16_t)dist_to_end
                                 : len;

    memcpy(out,
           &s_buf[start],
           (size_t)first_chunk * sizeof(uint16_t));

    if (first_chunk < len) {
        const uint16_t second_chunk = (uint16_t)(len - first_chunk);
        memcpy(out + first_chunk,
               &s_buf[0],
               (size_t)second_chunk * sizeof(uint16_t));
    }

    __set_PRIMASK(primask);

    return BSW_ADC_RINGBUF_OK;
}

bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_snapshot(uint16_t *out)
{
    return bsw_adc_ringbuf_snapshot_n(out, (uint16_t)BSW_ADC_RINGBUF_WINDOW_LEN);
}

bsw_adc_ringbuf_ret_t bsw_adc_ringbuf_read(uint32_t index_back, uint16_t *out)
{
    if (!s_inited) {
        return BSW_ADC_RINGBUF_ERR_STATE;
    }
    if (out == NULL) {
        return BSW_ADC_RINGBUF_ERR_PARAM;
    }
    if (index_back >= BSW_ADC_RINGBUF_CAPACITY) {
        return BSW_ADC_RINGBUF_ERR_PARAM;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint16_t write_idx = _write_pos();
    /* 最新一点在 write_idx - 1，往回数 index_back 个点 = write_idx - 1 - index_back */
    const uint16_t src = (uint16_t)((write_idx
                                    + (uint16_t)BSW_ADC_RINGBUF_CAPACITY
                                    - 1u
                                    - (uint16_t)index_back)
                                   & BSW_ADC_RINGBUF_CAPACITY_MASK);

    *out = s_buf[src];

    __set_PRIMASK(primask);

    return BSW_ADC_RINGBUF_OK;
}

uint32_t bsw_adc_ringbuf_calc_rms_sq(void)
{
    if (!s_inited) {
        return 0;
    }

    /* 能量/LBT 判据用能量窗（100 点 = 100ms），与比特周期、扫频频率分析窗（400 点）均解耦：
     * 总线检查间隔 = 能量窗长，恰好覆盖一个完整窗口；发前监听填充等待 LISTEN_FILL_MS 亦按此窗。
     * 100ms 对 20~100Hz 所有频点恰为整数周期，去 DC 精确、相位无关。
     * 栈上 200 字节（100 点 × uint16）：FSM run() 上下文，安全。 */
    const uint16_t len = (uint16_t)MCAL_SYS_CFG_ADC_ENERGY_WINDOW_LEN;
    uint16_t snapshot[MCAL_SYS_CFG_ADC_ENERGY_WINDOW_LEN];
    if (bsw_adc_ringbuf_snapshot_n(snapshot, len) != BSW_ADC_RINGBUF_OK) {
        return 0;
    }

    /* 1) 估 DC（窗口均值） */
    uint64_t sum = 0;
    for (uint32_t i = 0; i < len; ++i) {
        sum += snapshot[i];
    }
    uint32_t mean = (uint32_t)(sum / len);

    /* 2) 去 DC 后均方值（不开方） */
    uint64_t sum_sq = 0;
    for (uint32_t i = 0; i < len; ++i) {
        int32_t dev = (int32_t)snapshot[i] - (int32_t)mean;
        sum_sq += (uint64_t)((int64_t)dev * dev);
    }
    return (uint32_t)(sum_sq / len);
}
