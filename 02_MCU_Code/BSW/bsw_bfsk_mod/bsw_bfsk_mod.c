/**
 * @file    bsw_bfsk_mod.c
 * @brief   BFSK 调制器 - BSW 层实现（纯波形引擎）
 *
 * 调制链路：
 *   1. 字节流 → bit 流（MSB first）
 *   2. bit 流 → 频率序列（bit=0 → f0，bit=1 → f1）
 *   3. 每个 bit 持续 bit_period_ms，由 run() 逐 bit 顺序推进
 *   4. 调用 bsw_dac_wave_select() 切换频率
 *
 * 功放时序管理：
 *   ┌─────────────────────────────────────────────────────────────────┐
 *   │ PA_OFF  │ [60ms预热] │ SENDING (N*比特周期) │ [冷却载波] │ PA_OFF  │
 *   │         │  PA_ON     │ (逐bit切频率)    │ PA_OFF     │         │
 *   └─────────────────────────────────────────────────────────────────┘
 *        ↑                                          ↑
 *   bsw_bfsk_mod_send()                     完全关闭
 *   状态转 WARMUP                           状态转 IDLE
 *
 * 状态机（4 态）：
 *   IDLE → 调用 send() → WARMUP（开启功放，等待预热）
 *   WARMUP → 预热完成 → SENDING（逐 bit 发送）
 *   SENDING → 所有 bit 完成 → COOLDOWN（等待冷却）
 *   COOLDOWN → 冷却完成 → IDLE（关闭功放、休眠 DAC）
 *   任何状态 → 调用 stop() → IDLE（立即停止，关闭功放、休眠 DAC）
 *
 * 半双工：本模块不触碰 ADC、不做发前监听。LBT 与"先停解调再发送"的互锁
 *         由应用层（app_msg_send / app_link）编排。
 *
 * @dependency  bsw_dac_wave   (频率切换)
 *              bsw_power_ctrl (功放控制)
 */

#include "bsw_bfsk_mod.h"
#include "bsw_dac_wave.h"
#include "bsw_power_ctrl.h"
#include "bsw_log.h"

#include <string.h>

/* ========== 硬件时序配置 ========== */

/**
 * @brief 功放预热时间（ms）
 * @details 从功放使能到可以开始发送的等待时间，由系统单一真相 mcal_syscfg 配置。
 *          TPA3116D2 手册标称启动时间 15ms，取 4 倍裕量 60ms，
 *          确保功放输出充分稳定后再开始发送 bit 流。
 */
#define BSW_BFSK_MOD_PA_WARMUP_MS    (MCAL_SYS_CFG_PA_WARMUP_MS)

/**
 * @brief 功放冷却时间（ms）
 * @details 最后一个 bit 发送完后，到关闭功放的等待时间。
 *          由系统单一真相 mcal_syscfg 推导（最大载波周期 + run 节拍裕量，当前 60ms）：
 *          冷却期 DAC 保持末位频率，保证接收端解调凑出整帧末 bit 所需的完整周期，
 *          避免低频段尾帧滞留；同时覆盖功放软启动残留。改扫频范围自动传播。
 */
#define BSW_BFSK_MOD_PA_COOLDOWN_MS  (MCAL_SYS_CFG_PA_COOLDOWN_MS)

/* ========== 内部状态 ========== */

/**
 * @brief BFSK 调制器上下文结构体
 * @details 存储调制状态和缓冲区
 *
 * 生命周期：
 * - 初始化：bsw_bfsk_mod_init() 清零所有字段
 * - 使用：state 字段在状态间流转
 * - 清理：bsw_bfsk_mod_stop() 重置为 IDLE
 */
typedef struct
{
    uint16_t f0_dhz;                        /* 低频点（bit=0），0.1Hz 单位 */
    uint16_t f1_dhz;                        /* 高频点（bit=1），0.1Hz 单位 */
    uint32_t bit_period_ms;                 /* 每 bit 持续时间 */

    uint8_t  tx_buf[BSW_BFSK_MOD_MAX_BYTES]; /* 待发送字节缓冲 */
    uint16_t tx_len;                        /* 字节数 */
    uint16_t tx_bit_count;                  /* 当前帧的总 bit 数 */

    uint16_t current_bit_idx;               /* 当前正在发送的 bit 索引 */
    uint32_t bit_start_ms;                  /* 当前 bit 开始时刻 */

    uint32_t phase_start_ms;                /* 阶段开始时刻（用于预热/冷却计时） */

    bsw_bfsk_mod_state_t state;             /* 状态机 */
} bsw_bfsk_mod_ctx_t;

/**
 * @brief 调制器全局上下文
 * @thread-safe: 应用层在发送前检查状态为 IDLE；bsw_bfsk_mod_run() 由 Fsm 任务单线程调用
 */
static bsw_bfsk_mod_ctx_t s_ctx = {0};

/* ========== 内部函数 ========== */

static bsw_bfsk_mod_ret_t _enter_warmup(void);

/**
 * @brief   从字节缓冲中提取第 bit_idx 个 bit（MSB first）
 * @param   byte_buf   字节缓冲
 * @param   bit_idx    第几个 bit（从 0 开始，全局计数）
 * @retval  0 或 1
 */
static uint8_t _get_bit(const uint8_t *byte_buf, uint16_t bit_idx)
{
    uint16_t byte_idx = bit_idx / 8u;
    uint8_t bit_pos = 7u - (bit_idx % 8u);  /* MSB first */
    return (byte_buf[byte_idx] >> bit_pos) & 1u;
}

/**
 * @brief   发送当前 bit（切换 DAC 频率）
 * @note    根据当前 bit 值切换到 f0 或 f1
 */
static void _send_current_bit(void)
{
    if (s_ctx.current_bit_idx >= s_ctx.tx_bit_count) {
        return;  /* 已发送完所有 bit */
    }

    uint8_t bit_val = _get_bit(s_ctx.tx_buf, s_ctx.current_bit_idx);
    bsw_dac_wave_reg_t reg = (bit_val == 0) ? BSW_DAC_WAVE_REG_0 : BSW_DAC_WAVE_REG_1;

    bsw_dac_wave_select(reg);  /* 切换频率 */
}

/* ========== 公共 API 实现 ========== */

bsw_bfsk_mod_ret_t bsw_bfsk_mod_init(void)
{
    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.state = BSW_BFSK_MOD_IDLE;
    return BSW_BFSK_MOD_OK;
}

bsw_bfsk_mod_ret_t bsw_bfsk_mod_set_freq(uint16_t f0_dhz,
                                         uint16_t f1_dhz,
                                         uint32_t bit_period_ms)
{
    if (f0_dhz == 0 || f1_dhz == 0 || bit_period_ms == 0) {
        return BSW_BFSK_MOD_ERR_PARAM;
    }

    s_ctx.f0_dhz = f0_dhz;
    s_ctx.f1_dhz = f1_dhz;
    s_ctx.bit_period_ms = bit_period_ms;

    /* 装载频率到 DAC（0.1Hz 单位） */
    if (bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_0, f0_dhz) != BSW_DAC_WAVE_OK) {
        bsw_log("[MOD] DAC f0=%u load fail\r\n", (unsigned)f0_dhz);
        return BSW_BFSK_MOD_ERR_HW;
    }
    if (bsw_dac_wave_set_freq(BSW_DAC_WAVE_REG_1, f1_dhz) != BSW_DAC_WAVE_OK) {
        bsw_log("[MOD] DAC f1=%u load fail\r\n", (unsigned)f1_dhz);
        return BSW_BFSK_MOD_ERR_HW;
    }

    return BSW_BFSK_MOD_OK;
}

bsw_bfsk_mod_ret_t bsw_bfsk_mod_send(const uint8_t *data, uint16_t len)
{
    /* 参数有效性检查 */
    if (data == NULL || len == 0 || len > BSW_BFSK_MOD_MAX_BYTES)
    {
        return BSW_BFSK_MOD_ERR_PARAM;
    }

    /* 为什么必须检查状态：
     * 防止重复发送导致：
     * 1. 功放状态错乱（已开启功放再次开启）
     * 2. 正在发送的数据被覆盖
     * 3. 冷却阶段被打断，功放提前关闭
     */
    if (s_ctx.state != BSW_BFSK_MOD_IDLE)
    {
        return BSW_BFSK_MOD_ERR_STATE;  /* 正在发送中 */
    }

    /* 拷贝数据到内部缓冲 */
    memcpy(s_ctx.tx_buf, data, len);
    s_ctx.tx_len = len;
    s_ctx.tx_bit_count = len * 8u;

    /* 初始化发送状态 */
    s_ctx.current_bit_idx = 0u;
    s_ctx.bit_start_ms = 0u;
    s_ctx.phase_start_ms = 0u;  /* 等 run() 更新为当前时刻 */

    /* 为什么先唤醒 DAC：收发链路在用完后会把 DAC 休眠（bsw_dac_wave_sleep(true)），
     * 此处不唤醒则功放虽开但无载波输出，整帧静默丢失（与 1010 路径的 sleep(false) 同理）。
     * 唤醒失败必须 abort：功放开但无载波是"假发送"，比 PA 失败更隐蔽，
     * 清状态回 IDLE 并返回 ERR_HW，由上层保留帧重试，绝不进入 WARMUP。 */
    if (bsw_dac_wave_sleep(false) != BSW_DAC_WAVE_OK)
    {
        bsw_log("[MOD] DAC wake fail, tx abort\r\n");
        s_ctx.tx_len = 0u;
        s_ctx.tx_bit_count = 0u;
        s_ctx.current_bit_idx = 0u;
        return BSW_BFSK_MOD_ERR_HW;
    }

    /* 开功放进入预热。发前监听（LBT）与停解调互锁已由应用层在调用 send()
     * 之前完成，本模块只负责波形输出。如实传播启动结果：OK 仅当真正进入
     * WARMUP；PA 开启失败返回 ERR_HW（_enter_warmup 内部已清状态回 IDLE）。 */
    return _enter_warmup();
}

/**
 * @brief 进入预热：开功放
 * @retval BSW_BFSK_MOD_OK     功放开启成功，状态进入 WARMUP
 * @retval BSW_BFSK_MOD_ERR_HW 功放开启失败，已清状态回 IDLE（调用方应保留帧重试）
 */
static bsw_bfsk_mod_ret_t _enter_warmup(void)
{
    if (bsw_power_ctrl_on(POWER_CH_PA) != POWER_CTRL_OK)
    {
        /* 功放控制失败：放弃本次发送，清状态回 IDLE 并如实上报 ERR_HW。
         * A-4：撤销 send() 已做的 DAC 唤醒，避免硬件失败重试期 DAC 空转；
         * 重试再经 send() 重新唤醒，功能无损。 */
        bsw_log("[MOD] PA on fail, tx abort\r\n");
        (void)bsw_dac_wave_sleep(true);
        s_ctx.state = BSW_BFSK_MOD_IDLE;
        s_ctx.tx_len = 0u;
        s_ctx.tx_bit_count = 0u;
        s_ctx.current_bit_idx = 0u;
        return BSW_BFSK_MOD_ERR_HW;
    }

    s_ctx.state = BSW_BFSK_MOD_WARMUP;
    s_ctx.phase_start_ms = 0;   /* 由 run() 首次进入时锚定 */
    return BSW_BFSK_MOD_OK;
}

void bsw_bfsk_mod_run(uint32_t now_tick)
{
    switch (s_ctx.state)
    {
        case BSW_BFSK_MOD_WARMUP:
        {
            /* 为什么分两步检查：
             * 1. 第一次进入 WARMUP 时 phase_start_ms == 0
             * 2. 需要记录本阶段的起点时刻
             * 3. 后续周期通过与此时刻比对判断预热是否完成
             */
            if (s_ctx.phase_start_ms == 0)
            {
                s_ctx.phase_start_ms = now_tick;
                return;
            }

            /* 检查预热是否完成 */
            uint32_t warmup_elapsed = now_tick - s_ctx.phase_start_ms;
            if (warmup_elapsed < BSW_BFSK_MOD_PA_WARMUP_MS)
            {
                return;  /* 预热未完成，继续等待 */
            }

            /* 为什么立即发送第 0 个 bit：
             * 预热完成后，功放已稳定，可以立即开始发送
             * 第一个 bit 的频率决定了通信信号，不能延迟
             */
            s_ctx.state = BSW_BFSK_MOD_SENDING;
            s_ctx.bit_start_ms = now_tick;  /* 初始化 bit 发送起点 */
            s_ctx.current_bit_idx = 0;
            _send_current_bit();  /* 立即发送第 0 个 bit 对应的频率 */
            break;
        }

        case BSW_BFSK_MOD_SENDING:
        {
            /* M1：逐 bit 顺序推进，每个 bit 必须发满 bit_period_ms 才切换下一个。
             * 不再用 target = elapsed/period 直接赋值跳 bit——任务调度延迟时
             * 那样会跳过若干 bit、缩短帧空中时长导致对端解调错位。
             * 改为推进时起点重锚为实际发送时刻、索引递增 1：任何调度延迟都拉长帧
             * 而非丢 bit（不跳 bit、也不压缩下一 bit 空中时长）。 */

            /* 极端延迟（≥2 比特周期）重锚并暂缓推进：让当前 bit 再延续一个完整
             * 周期，严重饥饿下进一步拉长帧。注：下方推进起点已重锚为实际发送
             * 时刻 now，任何延迟都不会压缩下一 bit 空中时长（原防连发追平压缩
             * 由 =now 推进根本保证）。 */
            if ((now_tick - s_ctx.bit_start_ms) >= (2U * s_ctx.bit_period_ms))
            {
                s_ctx.bit_start_ms = now_tick;
            }

            if ((now_tick - s_ctx.bit_start_ms) < s_ctx.bit_period_ms)
            {
                return;  /* 当前 bit 未发满，继续等待 */
            }

            /* 当前 bit 已发满：推进到下一个 bit。起点重锚为本次实际发送时刻 now，
             * 保证下一 bit 从实际发送起发满整个周期（空中时长恒 ≥period）：
             * 调度延迟晚点推进时只拉长帧，绝不压缩下一 bit 致接收端 (<125ms) 丢 bit。
             * 正常节拍下 10ms tick 整除 200ms，推进恰在 elapsed=period 发生，
             * now == 旧起点+period，与累加等价 → 正常零行为变化。 */
            s_ctx.bit_start_ms = now_tick;
            s_ctx.current_bit_idx++;

            /* 为什么完成后进入 COOLDOWN 而非直接 IDLE：
             * 1. 硬件要求：频率切换后需稳定 60ms（随扫频推导）才能关闭功放
             * 2. 防止残留：防止频率叠加、功放不稳定
             * 3. 硬件保护：功放平稳关闭，延长寿命
             */
            if (s_ctx.current_bit_idx >= s_ctx.tx_bit_count)
            {
                s_ctx.state = BSW_BFSK_MOD_COOLDOWN;
                s_ctx.phase_start_ms = now_tick;  /* 记录冷却开始时刻 */
                return;
            }

            /* 发送下一个 bit */
            _send_current_bit();
            break;
        }

        case BSW_BFSK_MOD_COOLDOWN:
        {
            /* 为什么需要冷却阶段：
             * 最后一个 bit 停止发送后，功放还在振荡
             * 立即关闭可能导致：
             * - 频率尖峰
             * - 接收端解调失败
             * 等待 60ms（随扫频推导）确保功放输出稳定后再关
             */
            uint32_t cooldown_elapsed = now_tick - s_ctx.phase_start_ms;
            if (cooldown_elapsed < BSW_BFSK_MOD_PA_COOLDOWN_MS)
            {
                return;  /* 冷却未完成，继续等待 */
            }

            /* 冷却完成，关闭功放，回到空闲状态 */
            bsw_power_ctrl_off(POWER_CH_PA);
            /* A-4：发完即归还 DAC（与 send() 的唤醒配对）。冷却期内 DAC 保持末位
             * 频率供接收端凑满末 bit 完整周期，冷却结束方可休眠；否则握手成功
             * 出口（不经 app_link 业务收尾）会让 DAC/TIM4/DMA 长期空转耗电。 */
            (void)bsw_dac_wave_sleep(true);
            s_ctx.state = BSW_BFSK_MOD_IDLE;
            s_ctx.current_bit_idx = 0;
            s_ctx.tx_len = 0;
            break;
        }

        case BSW_BFSK_MOD_IDLE:
        default:
            /* 空闲，无需处理 */
            break;
    }
}

bsw_bfsk_mod_state_t bsw_bfsk_mod_get_state(void)
{
    return s_ctx.state;
}

bsw_bfsk_mod_ret_t bsw_bfsk_mod_stop(void)
{
    /* 为什么立即关闭功放而非等待冷却：
     * 应用层调用 stop() 表示：
     * 1. 需要立即中断发送（异常恢复）
     * 2. FSM 状态切换，不能继续占用硬件
     * 3. 安全起见立即断电，不需要正常关闭时序
     */
    bsw_power_ctrl_off(POWER_CH_PA);
    /* A-4：立即停止同样归还 DAC（send() 唤醒的载波不再需要）。幂等：
     * 已休眠/未运行时 sine_stop 直接返回 OK。调用方后续如需直接 DAC 输出
     * （扫频 _start_sweep_session）会自行 sleep(false) 唤醒，顺序安全。 */
    (void)bsw_dac_wave_sleep(true);

    /* 清空所有状态 */
    s_ctx.state = BSW_BFSK_MOD_IDLE;
    s_ctx.current_bit_idx = 0u;
    s_ctx.tx_len = 0u;
    s_ctx.phase_start_ms = 0u;
    s_ctx.bit_start_ms = 0u;

    return BSW_BFSK_MOD_OK;
}
