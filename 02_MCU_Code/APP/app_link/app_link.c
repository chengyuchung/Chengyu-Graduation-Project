/**
 * @file    app_link.c
 * @brief   应用层链路管理模块实现（LINKED 状态）
 *
 * @details
 * 负责 LINKED 状态的生命周期管理，并把一帧数据的完整处理拆成三阶段子状态机：
 * - LINK_PHASE_DEMOD   ：解调，接收 BFSK 帧并还原成协议帧
 * - LINK_PHASE_PROCESS ：处理，识别帧类型、业务逻辑处理（含转发/回复）
 * - LINK_PHASE_MOD     ：调制，等发射机发完回复/转发帧后，重启解调
 *
 * 子阶段推进全部在本模块内部完成，对外只上报 LinkEvent_t（主状态转移）。
 */

#include "app_link.h"
#include <stdbool.h>
#include <string.h>
#include "app_node_fsm.h"       /* 节点上下文、hard_id、APP_BFSK_BIT_PERIOD_MS */
#include "bsw_node_id.h"        /* 本机地址：故障缓存与告警上报寻址 */
#include "app_msg_freq.h"       /* 频点唯一权威源 */
#include "app_frame_handler.h"  /* 帧业务处理（LINKED 接收流水线） */
#include "app_msg_send.h"       /* 发送缓冲 pending 判定与 flush */
#include "bsw_adc_ringbuf.h"
#include "mcal_timer.h"
#include "bsw_proto.h"
#include "bsw_log.h"
#include "app_msg_receive.h"
#include "bsw_bfsk_mod.h"
#include "bsw_dac_wave.h"       /* bsw_dac_wave_sleep：LINKED 发完帧休眠 DAC，仅发射时唤醒 */
#include "bsw_freq_analyzer.h"  /* Goertzel 频率分析：LINKED 偷看快照分析 */
#include "app_sweep_ident.h"    /* 扫频识别共享算法：幅度表 max-hold + 频对决选（与监听方共用门限） */
#include "app_scan.h"           /* SWEEP_SESSION_TIMEOUT_MS：偷看会话清陈旧周期 */
#include "bsw_led.h"
#include "FreeRTOS.h"
#include "task.h"          /* taskENTER_CRITICAL：request_tx 跨任务单槽投递 */

/* ============================================================================ */
/* 宏定义                                                                        */
/* ============================================================================ */

/**
 * @brief LINKED 态 ADC 扫频偷看窗口长度（点）= 单比特窗（当前 200 点）
 * @details 窗 W < 扫频驻留 D(400ms)，保证偷看窗可干净落入单个驻留；N=200 时各频点
 *          Goertzel k=N·f/fs 为整数，纯音零泄漏。enable() 先 memset，
 *          须等 ≥ APP_LINK_PEEK_WAIT_MS 再快照。
 */
#define APP_LINK_PEEK_WINDOW_LEN   (MCAL_SYS_CFG_ADC_WINDOW_1BIT_LEN)

/**
 * @brief 偷看窗填满等待阈值（ms）= 窗口点数 × 1000 / 采样率（显式推导，当前 200ms）
 * @details enable() 先 memset，须等满 W 个真实采样点再快照；等待时长由 fs 推导，
 *          改扫频 END 频率（fs 随之变化）后自动跟随，消除"点数当 ms"的隐含 1kHz 假设。
 */
#define APP_LINK_PEEK_WAIT_MS      (APP_LINK_PEEK_WINDOW_LEN * 1000U / MCAL_SYS_CFG_ADC_FS_HZ)

/**
 * @brief LINKED 态 ADC 扫频偷看周期（ms）
 * @details 与扫频驻留 D=400ms 错拍（P=420，盲区间 220ms<D），相位遍历避免整轮漏检；
 *          占空比≈48%。勿取 400/800 等 D 整数倍（相位锁定会整轮漏检）。
 */
#define APP_LINK_PEEK_PERIOD_MS    (420U)

/**
 * @brief 调制阶段"发射机发完回复/转发帧"的最大等待（ms）= 650×BIT（当前 130000ms）
 * @details 最坏一帧 80 字节 × 8 bit × 200ms = 128000ms，再加预热 60ms、冷却 60ms
 *          （冷却随扫频推导，当前 60ms），合计 128120ms，取整 650bit（130000ms）仍覆盖。
 *          为什么需要兜底：调制器状态机靠 bsw_bfsk_mod_run() 推进，若周期任务
 *          尚未接线，get_state() 永远不会回到 IDLE，没兜底就会把 LINKED 卡死。
 */
#define LINK_MOD_TX_DONE_MAX_MS    (650U * APP_BFSK_BIT_PERIOD_MS)

/**
 * @brief LBT 发前监听能量窗满等待（ms）= 能量窗 + 10ms 余量（当前 110ms）
 * @details 临时开 ADC 采样，等待超过一个完整能量窗（100 点 × 1ms = 100ms）
 *          后测量，确保窗口内全是真实采样（enable() 会先 memset 缓冲，
 *          窗口不足会混入残留 0 拉低能量，误判为静默）。
 *          与比特周期解耦（与 calc_rms_sq 能量窗一致）。
 */
#define APP_LINK_LBT_WINDOW_MS  (MCAL_SYS_CFG_ENERGY_WINDOW_MS + 10U)

/**
 * @brief 发前监听（LBT）上限（ms）= 13×BIT（当前 2600ms）
 * @details MOD 相位 LBT 步：总线持续忙时等待退让，超过本上限强制发送。
 *          数值沿用原调制器 LISTEN 上限（策略迁移到应用层）。
 */
#define APP_LINK_LBT_MAX_MS          (13U * APP_BFSK_BIT_PERIOD_MS)

/* ========================================================================== */
/* 心跳逐跳 alive 确认：帧时预算与超时                                            */
/* ========================================================================== */

/**
 * 单个短帧最坏空中时长（ms）：
 * 心跳 / alive / 告警 / 命令帧载荷 <= 2 字节，最坏转义后线上字节
 * = HEAD(1)+DST(1)+SRC(1)+TYPE(1)+载荷(4)+CRC(4) = 12 字节（最坏为 ALARM 2 字节载荷），
 * 12 x 8 bit x 200 ms/bit = 19200 ms（BIT 随扫频范围推导；无 LEN/TAIL）。
 */
#define APP_LINK_SHORT_FRAME_AIR_MS   (12U * 8U * APP_BFSK_BIT_PERIOD_MS)

/**
 * 单个数据帧最坏空中时长（ms）：
 * 最大的回复帧 RESPOND_FREQ 载荷 9 字节，最坏转义后线上字节 = 26 字节，
 * 26 x 8 bit x 200 ms/bit = 41600 ms（温压/电池/频点查询的上行回复路径估算用；无 LEN/TAIL）。
 */
#define APP_LINK_DATA_FRAME_AIR_MS    (26U * 8U * APP_BFSK_BIT_PERIOD_MS)

/** 短帧单帧发送预算（ms）= 发前监听上限 + 空中时长 */
#define APP_LINK_SHORT_FRAME_TX_MS    (APP_LINK_LBT_MAX_MS + APP_LINK_SHORT_FRAME_AIR_MS)

/** 数据帧单帧发送预算（ms）= 发前监听上限 + 空中时长 */
#define APP_LINK_DATA_FRAME_TX_MS     (APP_LINK_LBT_MAX_MS + APP_LINK_DATA_FRAME_AIR_MS)

/** 固定基础余量（ms）= 75×BIT（当前 15000ms）：覆盖两端处理延迟与解调同步误差 */
#define APP_LINK_BASE_MARGIN_MS       (75U * APP_BFSK_BIT_PERIOD_MS)

/** 逐跳安全余量（ms）= 40×BIT（当前 8000ms）：覆盖下游接收处理与发前监听抖动 */
#define APP_LINK_HOP_SAFETY_MARGIN_MS (40U * APP_BFSK_BIT_PERIOD_MS)

/**
 * 逐跳存活超时（ms）：中继把心跳下转帧暂存发出后，等待下游 ALIVE
 * 回复（或任一上行帧）的时限。
 * = 本帧发前监听 + 空中 + 下游发前监听 + ALIVE 空中 + 安全余量。
 * 固定值，不随深度增长：每个节点只验证自己到直接下级的一跳，
 * 更深处断裂由更深节点先行判死，其 ALARM 上穿本机时取消本定时器。
 */
#define APP_LINK_HOP_ALIVE_TIMEOUT_MS (2U * APP_LINK_SHORT_FRAME_TX_MS + APP_LINK_HOP_SAFETY_MARGIN_MS)

/**
 * @brief 转发扫频命令期间的偷看抑制上限（ms）= 30 分钟
 * @details 中继向下转发 PROTO_CONTROL_SCAN 成功后抑制本机 ADC 偷看，防把下级
 *          受命扫频误判为上级扫频而抢先回落（ABCD 链型误触发）。正常由下行
 *          建联结果帧（ALARM_LINK_FAIL/RESTORE）上行经过本机时调
 *          app_link_peek_resume() 恢复；本超时是结果帧丢失/目标节点死亡的兜底，
 *          防永久抑制。单帧空中时长可达数十秒且逐跳累积，兜底取宽裕的 30min，
 *          确保最坏多跳路径下也不会在流程中途到期重开偷看。
 */
#define APP_LINK_PEEK_SUPPRESS_TIMEOUT_MS (30U * 60U * 1000U)

/**
 * @brief 井上下行频对失效周期告警间隔（ms）
 * @details 井上无上行，_detect_link_failure 恒 NONE；下行频对作废后滞留 LINKED
 *          且解调未启动，周期串口告警提示上位机重发 SCAN 重建（节点不自发 SCAN）。
 */
#define APP_LINK_SURFACE_WARN_INTERVAL_MS (30000U)

/* ============================================================================ */
/* 模块内部状态                                                                   */
/* ============================================================================ */

/** LINKED 子状态机上下文 */
typedef struct {
    link_phase_t phase;              /* 当前子阶段（解调/处理/调制） */
    uint32_t     phase_enter_tick;   /* 进入当前子阶段的时刻（ms） */

    uint8_t      hard_id;            /* 本机地址缓存 */

    proto_frame_t pending_frame;        /* 解调还原出的待处理帧 */
    bool          pending_frame_valid;  /* 待处理帧是否有效 */

    uint32_t     mod_wait_deadline;  /* 调制阶段等待发射机回 IDLE 的兜底 deadline */

    bool         mod_tx_started;     /* MOD 子步：false=LBT 步（发前监听），true=TX 步（等发完） */
    bool         mod_lbt_adc_on;     /* LBT 步已开 ADC 采样 */
    uint32_t     mod_lbt_check_tick; /* LBT 上次能量测量时刻（每 100ms 测一次） */

    bool          ax_query_wait;      /* 井上主动查询后置位：命令已发、数据回复未回，禁再发 */
    uint32_t      ax_answer_deadline; /* 等待数据回复的兜底 deadline */

    proto_frame_t  followup_frame;      /* 跟随帧：当前暂存帧发完后接着发送（心跳：先 ALIVE，后转发/告警） */
    bool           followup_valid;      /* 跟随帧是否有效（等待 MOD 阶段派发） */
    app_freq_dir_t followup_tx_dir;     /* 跟随帧发送时应使用的发送方向 */
    bool           followup_arm_alive;  /* 跟随帧暂存后武装逐跳存活定时器（仅心跳下转置位） */

    bool          downstream_alive_armed;    /* 逐跳存活定时器已武装：等待下游 ALIVE */
    uint32_t      downstream_alive_deadline; /* 逐跳存活定时器 deadline（ms） */
    bool          downstream_relinked;       /* SCAN 刚重建下行链路，作为链路恢复上报的触发源 */
    bool          scan_gave_up;              /* SCAN 小循环用尽放弃，作为链路失败上报的触发源 */
} link_ctx_t;

static link_ctx_t s_ctx;

/* ============================================================================ */
/* LINKED 态 ADC 扫频偷看子状态（仅 DEMOD 相位、仅有上级节点运行）                  */
/* ============================================================================ */

/**
 * @brief 扫频偷看上下文
 * @details 周期性短暂开 ADC 快照 + Goertzel，复用监听方幅度表 + 决选识别上级扫频；
 *          命中即置 sweep_confirmed，由 _detect_link_failure 消费回落 SCAN_LISTEN。
 *          幅度表/会话计时独立于 app_scan_listen（后者只在 SCAN_LISTEN 态运行）。
 */
typedef struct {
    bool     adc_on;          /* 偷看已开 ADC（等待采满） */
    uint32_t enable_tick;     /* 本次开窗时刻（ms），等 ≥W ms 后快照 */
    uint32_t last_cycle_tick; /* 上一轮开窗时刻（ms），周期 P 门控 */
    bool     sweep_confirmed; /* 决选命中"在扫频"，待 _detect_link_failure 消费 */
    bool     suppressed;      /* 转发扫频命令期间抑制偷看（防下级受命扫频误触发） */
    uint32_t suppress_tick;   /* 抑制起始时刻（ms），到期自动恢复防永久抑制 */

    uint16_t amp_table[APP_MSG_FREQ_COUNT]; /* 偷看幅度表（max-hold，复用共享决选） */
    uint32_t start_tick;      /* 会话首次命中时刻（0=未启动），到期清陈旧累积 */

    uint16_t snapshot[APP_LINK_PEEK_WINDOW_LEN]; /* ADC 快照缓冲（静态，避免占 Fsm 栈） */
} link_peek_ctx_t;

static link_peek_ctx_t s_peek;

/* 井上下行失效上次告警时刻（ms）。静态：跨 app_link_run 调用持久化以门控告警周期 */
static uint32_t s_surface_dn_warn_tick = 0;

/* ============================================================================ */
/* 子阶段推进辅助                                                                 */
/* ============================================================================ */

/**
 * @brief 切换子阶段并记录进入时刻
 * @param phase 目标子阶段
 * @param now_tick 当前时刻（ms）
 *
 * @details 进入 LINK_PHASE_MOD 时设置调制等待 deadline：
 *          LINKED 解调会立即操作 DAC，若功放还在发帧，两边抢同一颗 DDS，
 *          下一帧必然损坏，故必须等发射机发完回到 IDLE。
 */
static void _set_phase(link_phase_t phase, uint32_t now_tick)
{
    s_ctx.phase            = phase;
    s_ctx.phase_enter_tick = now_tick;

    /* 离开 DEMOD：若偷看正开着 ADC，先关掉，避免与 LBT 自行开 ADC 冲突。
     * last_cycle_tick 不清，回到 DEMOD 续跑偷看周期。 */
    if (phase != LINK_PHASE_DEMOD && s_peek.adc_on)
    {
        bsw_adc_ringbuf_disable();
        s_peek.adc_on = false;
    }

    if (phase == LINK_PHASE_MOD)
    {
        s_ctx.mod_wait_deadline  = now_tick + LINK_MOD_TX_DONE_MAX_MS;
        /* 进入 MOD 一律从 LBT 步开始（发前监听 → try_start → TX 步等发完） */
        s_ctx.mod_tx_started     = false;
        s_ctx.mod_lbt_adc_on     = false;
        s_ctx.mod_lbt_check_tick = now_tick;
    }
}

/**
 * @brief 用上/下行两套频对与本机地址重启一次解调监听
 * @param now_tick 当前时刻（ms）
 *
 * @note 频对实时从 app_msg_freq_uplink() / downlink() 取，两侧并行解调，
 *       不再依赖收方向切换选择监听侧（步骤 3 双通道化）。
 * @note 同时复位协议层（丢弃残留半帧）与解调器（stop 无条件回 IDLE，
 *       兼容 DONE/RUNNING 各态），保证从任意状态都能安全重启。
 */
static void _restart_demod(uint32_t now_tick)
{
    /* LINKED 阶段同时解调上/下行两套频对：任一频对未锁定则该侧解调被禁用，
     * 无需再靠 rx_dir 切向选择监听方向（步骤 3 双通道化）。 */
    const app_freq_pair_t *p_up = app_msg_freq_uplink();
    const app_freq_pair_t *p_dn = app_msg_freq_downlink();
    app_msg_receive_start(p_up->f0_dhz,
                          p_up->f1_dhz,
                          p_dn->f0_dhz,
                          p_dn->f1_dhz,
                          APP_BFSK_BIT_PERIOD_MS,
                          s_ctx.hard_id,
                          now_tick);
}

/**
 * @brief 设定工作态发送方向
 * @param dir 目标方向
 * @details 接收侧已双通道化（并行监听上/下行），跨侧透传完成后无需再切接收方向；
 *          这里只设定后续发送（转发/回复）应使用的方向。
 */
static void _set_link_dir(app_freq_dir_t dir)
{
    app_msg_freq_set_tx_dir(dir);
}

/* ============================================================================ */
/* 子阶段运行逻辑                                                                 */
/* ============================================================================ */

/**
 * @brief 判断频率是否属于本机已锁定的上行/下行频对（偷看喂表前屏蔽自流量）
 * @param f_dhz 待判频率（0.1Hz 单位）
 * @return true = 本机锁定频对成员（DEMOD 态总线承载的本机 BFSK），应跳过喂表
 */
static bool _is_own_locked_freq(uint16_t f_dhz)
{
    const app_freq_pair_t *p_up = app_msg_freq_uplink();
    if (app_msg_freq_is_locked(p_up)
        && (f_dhz == p_up->f0_dhz || f_dhz == p_up->f1_dhz))
    {
        return true;
    }

    const app_freq_pair_t *p_dn = app_msg_freq_downlink();
    if (app_msg_freq_is_locked(p_dn)
        && (f_dhz == p_dn->f0_dhz || f_dhz == p_dn->f1_dhz))
    {
        return true;
    }

    return false;
}

/**
 * @brief LINKED 态 ADC 扫频偷看：周期性短暂开 ADC，复用监听方识别逻辑判断上级是否在扫频
 * @param now_tick 当前时刻（ms）
 *
 * @details 仅 DEMOD 相位调用（_run_demod 内）。每 P=420ms 开 ADC 采 W=200ms：
 *          快照 + Goertzel 得带内主导频率/幅度 → 喂幅度表（屏蔽本机锁定频对防自流量）
 *          → 每窗调共享决选，命中（≥4 强频点 + 合法间距对）即置 sweep_confirmed。
 *          会话 SWEEP_SESSION_TIMEOUT_MS 到期未命中则清表清计时，防噪声长期累积误判。
 *          井上节点（无上级）不偷看。ADC 与 TIM1 解调独立外设，偷看期间解调照常。
 */
static void _run_sweep_peek(uint32_t now_tick)
{
    /* 井上无上级，不偷看（其 ADC 仅用于噪声监测/LBT） */
    if (!app_node_fsm_has_uplink())
    {
        return;
    }

    /* 转发扫频命令期间抑制偷看：防把下级受命扫频误判为上级扫频而抢先回落。
     * 结果帧上行经过本机时由 app_frame_handler 调 app_link_peek_resume() 恢复；
     * 结果帧丢失/目标节点死亡时超时自动恢复，防永久抑制。 */
    if (s_peek.suppressed)
    {
        if ((uint32_t)(now_tick - s_peek.suppress_tick) < APP_LINK_PEEK_SUPPRESS_TIMEOUT_MS)
        {
            if (s_peek.adc_on)
            {
                bsw_adc_ringbuf_disable();
                s_peek.adc_on = false;
            }
            return;
        }
        app_link_peek_resume();
    }

    if (!s_peek.adc_on)
    {
        /* 周期门控：距上轮开窗 ≥P 才开新一轮 */
        if ((uint32_t)(now_tick - s_peek.last_cycle_tick) < APP_LINK_PEEK_PERIOD_MS)
        {
            return;
        }
        if (bsw_adc_ringbuf_enable() != BSW_ADC_RINGBUF_OK)
        {
            return;  /* ADC 不可用：本轮放弃，下 tick 重试 */
        }
        s_peek.adc_on      = true;
        s_peek.enable_tick = now_tick;
        return;
    }

    /* 已开窗：等真实采样填满 W（enable 先 memset，不足会混入残留 0） */
    if ((uint32_t)(now_tick - s_peek.enable_tick) < APP_LINK_PEEK_WAIT_MS)
    {
        return;
    }

    /* 采满：先快照（缓冲数据完整），再关 ADC；周期从开窗起算，稳定 P */
    uint16_t len = (uint16_t)APP_LINK_PEEK_WINDOW_LEN;
    bool snap_ok = (bsw_adc_ringbuf_snapshot_n(s_peek.snapshot, len) == BSW_ADC_RINGBUF_OK);
    bsw_adc_ringbuf_disable();
    s_peek.adc_on          = false;
    s_peek.last_cycle_tick = s_peek.enable_tick;

    /* 分析本窗快照（快照失败则跳过分析，但仍执行下方清陈旧） */
    bsw_freq_analyzer_result_t result = {0};
    if (snap_ok
        && bsw_freq_analyzer_analyze_n(s_peek.snapshot, len, &result) == BSW_FREQ_ANALYZER_OK)
    {
        /* 喂幅度表：屏蔽本机锁定频对（防自流量 2 频 + 噪声 2 频凑满 4 强误触发）。
         * 真扫频用全 9 频，屏蔽本机 ≤4 频后仍剩 ≥5 频，≥4 强判决照常成立。 */
        uint8_t idx = app_msg_freq_to_index(result.freq_dhz);
        if (idx != APP_MSG_FREQ_INVALID_INDEX && !_is_own_locked_freq(result.freq_dhz))
        {
            app_sweep_ident_update(s_peek.amp_table, idx, result.amplitude);
            if (s_peek.start_tick == 0U)
            {
                s_peek.start_tick = now_tick;  /* 首次命中启动会话 */
            }
        }

        /* 每窗决选（复用监听方算法）：命中即"在扫频"，早触发回落，无需等会话凑齐最佳对 */
        uint16_t f0_dhz = 0, f1_dhz = 0;
        if (app_sweep_ident_select(s_peek.amp_table, &f0_dhz, &f1_dhz) == 0)
        {
            s_peek.sweep_confirmed = true;
            return;
        }
    }

    /* 会话到期未命中：清陈旧累积（时间驱动，本窗无信号也清，防总线静默后陈旧频点
     * 长期残留与后续噪声凑强误判）；下一轮首次命中重新计时 */
    if (s_peek.start_tick != 0U
        && (uint32_t)(now_tick - s_peek.start_tick) >= SWEEP_SESSION_TIMEOUT_MS)
    {
        memset(s_peek.amp_table, 0, sizeof(s_peek.amp_table));
        s_peek.start_tick = 0U;
    }
}

/**
 * @brief DEMOD 子阶段：流式取 bit 喂协议层 → 协议层判帧收齐 → 转 PROCESS
 * @param now_tick 当前时刻（ms）
 */
static void _run_demod(uint32_t now_tick)
{
    msg_receive_event_t ev = app_msg_receive_run(now_tick);

    /* 整帧收齐 → 取帧、停解调、转 PROCESS（对齐"先取帧"，取后再停） */
    if (ev == MSG_RECEIVE_EVENT_FRAME)
    {
        proto_frame_t frame;
        const proto_err_t take_err = app_msg_receive_take_frame(&frame);

        /* 离开接收：进入 PROCESS 可能触发调制发射，半双工共享线必须先停收 */
        app_msg_receive_stop();

        if (take_err == PROTO_ERR_OK)
        {
            s_ctx.pending_frame       = frame;
            s_ctx.pending_frame_valid = true;
            _set_phase(LINK_PHASE_PROCESS, now_tick);
        }
        else
        {
            /* 理论不可达（proto 已 DONE）；兜底重启继续监听 */
            _restart_demod(now_tick);
        }
        return;
    }

    /* 协议层解析出错（CRC/转义/长度等）：fire-and-forget 链路层不回 NACK，
     * 一律按噪声帧处理，静默重启解调等下一帧 */
    if (ev == MSG_RECEIVE_EVENT_ERROR)
    {
        (void)app_msg_receive_last_error();
        _restart_demod(now_tick);
        return;
    }

    /* 持久化重试只在双协议通道均无半帧时执行；10 秒仍无安全窗口则锁存错误。
     * 每次至多擦写一次，不在 Fsm 周期路径循环重试或阻塞等待。 */
    if (app_msg_freq_persist_retry_due(now_tick))
    {
        if (app_msg_freq_persist_retry_expired(now_tick))
        {
            app_msg_freq_persist_service(now_tick);
        }
        else if ((proto_rx_get_state(0U) == PROTO_RX_IDLE)
                 && (proto_rx_get_state(1U) == PROTO_RX_IDLE))
        {
            app_msg_receive_stop();
            app_msg_freq_persist_service(now_tick);
            _restart_demod(now_tick);
            return;
        }
    }

    /* 仍处 DEMOD（无整帧/无错误）：周期性 ADC 偷看上级扫频 */
    _run_sweep_peek(now_tick);
}

/**
 * @brief PROCESS 子阶段：帧业务处理 → 转 MOD
 * @param now_tick 当前时刻（ms）
 *
 * @details 双通道解调后不再用事务标志推导收发频点（路由由帧地址决定）。
 */
static void _run_process(uint32_t now_tick)
{
    if (!s_ctx.pending_frame_valid)
    {
        /* 异常路径：无待处理帧，直接回到解调 */
        _set_phase(LINK_PHASE_DEMOD, now_tick);
        return;
    }

    uint8_t type = s_ctx.pending_frame.type_info.type;

    /* 帧业务处理：中继业务帧在此跨侧透传（fire-and-forget，无 ACK）；
     * 同时上报路由信息（from_uplink / to_uplink / forwarded / link_fail_down） */
    frame_handler_route_t route = { 0U, 0U, 0U, 0U };
    frame_handler_ret_t ret = app_frame_handler_dispatch(&s_ctx.pending_frame, now_tick, &route);

    if (ret != FRAME_HANDLER_OK)
    {
        /* 分发失败（地址不匹配/未知类型/角色不匹配/发送失败）：帧未被受理，
         * route 保持清零，不得据此取消下游存活定时器或清故障缓存（防误判下级活着）；
         * fire-and-forget 链路不回 NACK，记录告警后重启解调继续监听 */
        bsw_log("[LINK] WARN: dispatch failed ret=%d type=%u src=%u\r\n",
                (int)ret,
                (unsigned)s_ctx.pending_frame.type_info.type,
                (unsigned)s_ctx.pending_frame.addr.src);
        s_ctx.pending_frame_valid = false;
        _restart_demod(now_tick);
        _set_phase(LINK_PHASE_DEMOD, now_tick);
        return;
    }

    /* 来自下级方向的任何有效帧都证明下级活着：取消心跳存活定时器；
     * 若帧直接来自曾缓存报死的下游邻居，顺带清除该故障缓存 */
    if ((!route.from_uplink) && (s_ctx.pending_frame.addr.src > s_ctx.hard_id))
    {
        s_ctx.downstream_alive_armed = false;
        app_link_fault_cache_clear_match(bsw_node_id_get(),
                                         s_ctx.pending_frame.addr.src);
    }

    /* 下行断链拦截：命令需向下转发但下行不可用（route.link_fail_down）。
     * fire-and-forget：立即向上报 ALARM_LINK_FAIL（下级地址已知时）并缓存故障 */
    if (route.link_fail_down)
    {
        s_ctx.pending_frame_valid = false;

        if (bsw_node_id_has_downstream())
        {
            uint8_t dn = bsw_node_id_get_downstream();
            app_link_fault_cache_set(bsw_node_id_get(), dn);
            if (app_msg_send_report_downlink_fail(dn) == MSG_SEND_OK)
            {
                _set_phase(LINK_PHASE_MOD, now_tick);   /* 等告警发出后重启解调 */
                return;
            }
        }

        /* 下级地址未知或发送缓冲忙：放弃上报，重启解调继续监听 */
        _restart_demod(now_tick);
        _set_phase(LINK_PHASE_DEMOD, now_tick);
        return;
    }

    /* 井上端点消费到业务回复（RESPOND / ALARM）：解除"命令在途"，允许再次发起。
     * 例外：HEARTBEAT_ALIVE 只是首跳中继的逐跳存活确认，端到端结果
     * （RESPOND_HEARTBEAT / ALARM_LINK_FAIL）尚未到达，不得解锁 */
    bool is_hop_alive = (type == PROTO_TYPE_RESPOND)
                     && (s_ctx.pending_frame.type_info.msg_num == PROTO_RESPOND_HEARTBEAT_ALIVE);

    if ((app_node_fsm_get_role() == NODE_ROLE_SURFACE)
        && !is_hop_alive
        && ((type == PROTO_TYPE_RESPOND) || (type == PROTO_TYPE_ALARM)))
    {
        s_ctx.ax_query_wait = false;
    }

    s_ctx.pending_frame_valid = false;
    _set_phase(LINK_PHASE_MOD, now_tick);
}

/**
 * @brief MOD 子阶段 LBT 步：发前监听总线能量，安静（或达上限强制）后 try_start 发送
 * @param now_tick 当前时刻（ms）
 *
 * @details 进入 MOD 先停解调 + 开 ADC，等能量窗采满（110ms）后每 100ms 测一次
 *          rms_sq；安静 → 关 ADC + try_start 进 TX 步；持续忙 → 至 LBT 上限强制发。
 *          try_start 内含中央互锁（先停解调再 mod_send），半双工由构造保证。
 */
static void _run_mod_lbt(uint32_t now_tick)
{
    uint32_t elapsed = now_tick - s_ctx.phase_enter_tick;
    bool force = (elapsed >= APP_LINK_LBT_MAX_MS);

    /* 首次进入 LBT：停解调 + 开 ADC 采样 */
    if (!s_ctx.mod_lbt_adc_on)
    {
        app_msg_receive_stop();
        if (bsw_adc_ringbuf_enable() != BSW_ADC_RINGBUF_OK)
        {
            /* ADC 不可用（异常）：跳过监听直接尝试发送（兜底 deadline 仍生效） */
            if (app_msg_send_try_start())
            {
                s_ctx.mod_tx_started    = true;
                s_ctx.mod_wait_deadline = now_tick + LINK_MOD_TX_DONE_MAX_MS;
            }
            return;
        }
        s_ctx.mod_lbt_adc_on     = true;
        s_ctx.mod_lbt_check_tick = now_tick;
    }

    if (!force)
    {
        /* 能量窗未采满：等待真实采样填满（避免残留 0 拉低能量误判静默） */
        if (elapsed < APP_LINK_LBT_WINDOW_MS)
        {
            return;
        }

        /* 每 100ms 测一次总线能量 */
        if ((uint32_t)(now_tick - s_ctx.mod_lbt_check_tick) < 100U)
        {
            return;
        }
        s_ctx.mod_lbt_check_tick = now_tick;

        if (bsw_adc_ringbuf_calc_rms_sq() > BSW_ADC_RINGBUF_SIGNAL_THRESHOLD)
        {
            return;   /* 总线忙：继续监听退让，至上限强制发 */
        }
    }

    /* 安静或达强制上限：关 ADC，启动物理发送 */
    bsw_adc_ringbuf_disable();
    s_ctx.mod_lbt_adc_on = false;

    if (app_msg_send_try_start())
    {
        s_ctx.mod_tx_started    = true;
        /* 从发送启动时刻起算兜底 deadline（覆盖整帧空中时长） */
        s_ctx.mod_wait_deadline = now_tick + LINK_MOD_TX_DONE_MAX_MS;
    }
    /* try_start 失败（频点未锁定 / 调制器忙）：停留 LBT 下 tick 重试，
     * 由 _run_mod 的兜底 deadline 统一收尾 */
}

/**
 * @brief MOD 子阶段：LBT 步（发前监听）→ TX 步（等发完）→ 跟随帧派发 → 重启解调
 * @param now_tick 当前时刻（ms）
 *
 * @details 各发送路径可预设业务方向；app_msg_send 最终按待发帧头 DST 解析并
 *          随 pending 保存，MOD 收尾不再切方向。
 */
static void _run_mod(uint32_t now_tick)
{
    bool expired = ((int32_t)(now_tick - s_ctx.mod_wait_deadline) >= 0);

    if (!s_ctx.mod_tx_started)
    {
        /* 无暂存帧且无跟随帧：本帧被本地消费且无回复（如中继逐跳消费 ALIVE、
         * 井上消费 RESPOND/ALARM、dispatch 错误路径），MOD 无发送任务。
         * 直接重启解调回 DEMOD，避免 LBT 对无帧可发空重试到 130s 兜底，
         * 造成长时间接收耳聋（期间丢帧且拒收井上新命令）。 */
        if (!app_msg_send_has_pending() && !s_ctx.followup_valid)
        {
            _restart_demod(now_tick);
            _set_phase(LINK_PHASE_DEMOD, now_tick);
            return;
        }

        /* LBT 步 */
        if (!expired)
        {
            _run_mod_lbt(now_tick);
            return;
        }
        /* LBT 兜底到期（频点长期未锁定等）：关 ADC、丢弃暂存帧，进入收尾 */
        bsw_adc_ringbuf_disable();
        s_ctx.mod_lbt_adc_on = false;
        app_msg_send_flush();
        bsw_log("[LINK] LBT timeout, pending frame dropped\r\n");
        /* 帧被放弃：解除为其武装的逐跳存活定时器，防"从未发出却判下级死" */
        s_ctx.downstream_alive_armed = false;
    }
    else
    {
        /* TX 步：等调制器回 IDLE 且无暂存帧 */
        bool mod_idle = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE);
        bool tx_done  = mod_idle && !app_msg_send_has_pending();

        if (!tx_done && !expired)
        {
            return;
        }

        /* 兜底到期而发射机未回 IDLE：立即关功放 + 清缓冲 + 强制回 IDLE */
        if (!mod_idle)
        {
            (void)bsw_bfsk_mod_stop();
            bsw_log("[LINK] TX done timeout, mod forced stop\r\n");
        }
        /* 兜底到期仍有暂存帧未发出：丢弃残留，避免重启解调后误发 */
        if (app_msg_send_has_pending())
        {
            app_msg_send_flush();
        }
    }

    /* 当前帧已发完（或兜底强制收尾）后派发跟随帧：
     * 心跳逐跳 alive 时序 = 先向上级发 ALIVE，再发下转心跳 / 故障告警。
     * 单帧暂存缓冲一次只容一帧，第二帧在此处接力暂存，重新走 LBT + try_start。 */
    if (s_ctx.followup_valid)
    {
        proto_frame_t followup = s_ctx.followup_frame;
        app_freq_dir_t dir     = s_ctx.followup_tx_dir;
        bool arm_alive         = s_ctx.followup_arm_alive;

        s_ctx.followup_valid     = false;
        s_ctx.followup_arm_alive = false;

        _set_link_dir(dir);
        if (app_msg_send_frame(&followup) == MSG_SEND_OK)
        {
            if (arm_alive)
            {
                /* 从下转帧暂存时刻起算：时限内未收到下游任何上行帧则判下级死 */
                s_ctx.downstream_alive_armed    = true;
                s_ctx.downstream_alive_deadline = now_tick + APP_LINK_HOP_ALIVE_TIMEOUT_MS;
            }

            /* 跟随帧重新进入 LBT 步：复位窗口计时与兜底 deadline */
            s_ctx.mod_tx_started     = false;
            s_ctx.mod_lbt_adc_on     = false;
            s_ctx.mod_lbt_check_tick = now_tick;
            s_ctx.phase_enter_tick   = now_tick;
            s_ctx.mod_wait_deadline  = now_tick + LINK_MOD_TX_DONE_MAX_MS;
            return;
        }
        /* 跟随帧暂存失败（异常）：放弃跟随帧，继续重启解调 */
    }

    /* 收尾休眠 DAC：本帧已发完（mod 回 IDLE、PA 已关）或兜底强制停发，且无跟随帧
     * 接力发射。DAC 仅调制发射时唤醒、发完即休眠，避免 LINKED 空闲监听期
     * DAC/TIM4/DMA 空转耗电（与握手路径 app_scan_stop 对齐）。强制 stop 分支
     * fall-through 到此，故一处即覆盖正常收尾与强制停发两条路径。 */
    (void)bsw_dac_wave_sleep(true);
    _restart_demod(now_tick);
    _set_phase(LINK_PHASE_DEMOD, now_tick);
}

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

link_phase_t app_link_get_phase(void)
{
    return s_ctx.phase;
}

/* ============================================================================ */
/* 井上主动发送：跨任务单槽投递（Cmd 任务写）+ Fsm 消费                            */
/* ============================================================================ */

/** 井上命令请求单槽：Cmd 任务临界区拷贝帧 + 置标志，Fsm 在 DEMOD 相位消费 */
static proto_frame_t s_tx_req_frame;
static bool          s_tx_req_pending = false;

/** 真实链深（井上→底节跳数）：上位机 depth 命令告知；未配置保持地址上界 */
static uint8_t s_chain_depth = BSW_NODE_ADDR_UNDERGROUND;

bool app_link_request_tx(const proto_frame_t *frame, uint32_t now_tick)
{
    (void)now_tick;

    if (frame == NULL)
    {
        return false;
    }

    /* 仅井上节点主动发起下行查询/控制（无上级、有上位机串口命令源） */
    if (app_node_fsm_get_role() != NODE_ROLE_SURFACE)
    {
        return false;
    }

    if (app_node_fsm_get_state() != NODE_LINKED)
    {
        return false;
    }

    /* 只在解调空闲子阶段接纳新下行帧；解调中/发帧中拒收（单帧串行） */
    if (s_ctx.phase != LINK_PHASE_DEMOD)
    {
        return false;
    }

    /* 上一命令的数据回复尚未回到井上：不碰总线（半双工，避免干扰中继正在
     * 转发的上行回复） */
    if (s_ctx.ax_query_wait)
    {
        return false;
    }

    /* 上一请求尚未被 Fsm 消费：拒收（单槽串行） */
    if (s_tx_req_pending)
    {
        return false;
    }

    /* 跨任务投递：Cmd 任务只拷贝帧 + 置标志（临界区保护），
     * 所有 s_ctx 写入与武装 ax/进 MOD 收敛到 Fsm 消费侧 */
    taskENTER_CRITICAL();
    s_tx_req_frame   = *frame;
    s_tx_req_pending = true;
    taskEXIT_CRITICAL();
    return true;
}

void app_link_set_chain_depth(uint8_t hops)
{
    if ((hops >= 1U) && (hops <= BSW_NODE_ADDR_UNDERGROUND))
    {
        s_chain_depth = hops;
    }
}

/**
 * @brief Fsm 侧消费井上发送请求：暂存 → 武装 ax/alive → 进 MOD（LBT + try_start）
 * @param frame    请求帧（已从单槽取走）
 * @param now_tick 当前时刻（ms）
 * @details 原 request_tx 的发送准备 body 移入此处，全部 s_ctx 写入由 Fsm 任务执行。
 */
static void _start_surface_tx(const proto_frame_t *frame, uint32_t now_tick)
{
    /* 先暂存（仅打包，不触碰解调/调制器）：失败（busy/参数错）直接放弃，保持监听 */
    if (app_msg_send_frame(frame) != MSG_SEND_OK)
    {
        return;
    }

    /* 井上固定下行发送方向；停解调/开 ADC 由 MOD-LBT 首入统一处理，
     * 与中继转发/井下回复路径一致（总线忙时 LBT 等待退让，不丢帧） */
    app_msg_freq_set_tx_dir(APP_FREQ_DIR_DOWNLINK);

    /* 记录命令在途：数据回复回到井上前禁止再发起新发送。
     * 应答时限按目标深度缩放（井上地址=0，目标地址换算真实链深）：
     * - 心跳巡检：总预算 = (3D-1) x 短帧预算 + 固定余量；
     * - 数据查询：总预算 = D x (短帧 + 数据帧) 预算 + 固定余量；
     * - 控制帧（如 SCAN）：无端到端回复，只覆盖下行逐跳传播 */
    uint32_t depth = BSW_NODE_ADDR_UNDERGROUND;   /* 缺省按最深底节估算 */
    if (frame->payload_len >= PROTO_CMD_PAYLOAD_SIZE)
    {
        depth = frame->payload[0];
    }
    /* 地址上界 → 真实链深：底节 49 取配置链深，中继取 min(地址, 链深)；
     * 未配置时 s_chain_depth=49，与原地址上界等价 */
    if (depth > s_chain_depth)
    {
        depth = s_chain_depth;
    }
    if (depth == 0U)
    {
        depth = 1U;   /* 防御：深度至少一跳，避免公式下溢 */
    }

    bool is_heartbeat = (frame->type_info.type == PROTO_TYPE_QUERY)
                     && (frame->type_info.msg_num == PROTO_QUERY_HEARTBEAT);

    uint32_t answer_timeout_ms;
    if (is_heartbeat)
    {
        answer_timeout_ms = (3U * depth - 1U) * APP_LINK_SHORT_FRAME_TX_MS
                          + APP_LINK_BASE_MARGIN_MS;

        /* 井上是首跳中继的直接上级：同步武装逐跳存活定时器，
         * 时限内收不到首跳中继的 ALIVE 即判首跳链路断裂 */
        s_ctx.downstream_alive_armed    = true;
        s_ctx.downstream_alive_deadline = now_tick + APP_LINK_HOP_ALIVE_TIMEOUT_MS;
    }
    else if (frame->type_info.type == PROTO_TYPE_CONTROL)
    {
        answer_timeout_ms = depth * APP_LINK_SHORT_FRAME_TX_MS
                          + APP_LINK_BASE_MARGIN_MS;
    }
    else
    {
        answer_timeout_ms = depth * (APP_LINK_SHORT_FRAME_TX_MS + APP_LINK_DATA_FRAME_TX_MS)
                          + APP_LINK_BASE_MARGIN_MS;
    }

    s_ctx.ax_query_wait      = true;
    s_ctx.ax_answer_deadline = now_tick + answer_timeout_ms;

    /* 直接进 MOD：LBT 发前监听（等总线安静，上限强制发）→ try_start → 等发完 */
    _set_phase(LINK_PHASE_MOD, now_tick);
}

void app_link_enter(uint32_t now_tick)
{
    const app_node_ctx_t *p_ctx = app_node_fsm_get_ctx();

    /* 复位子状态机上下文：待处理帧、本机地址 */
    s_ctx.pending_frame_valid = false;
    s_ctx.hard_id             = p_ctx->hard_id;
    s_ctx.ax_query_wait             = false;
    s_ctx.ax_answer_deadline        = 0U;
    s_ctx.followup_valid            = false;
    s_ctx.followup_arm_alive        = false;
    s_ctx.downstream_alive_armed    = false;
    s_ctx.downstream_alive_deadline = 0U;

    /* 复位扫频偷看子状态：清幅度表/会话计时/触发标志，周期从此刻起算。
     * ADC 由下方 bsw_adc_ringbuf_disable() 统一关闭。 */
    memset(&s_peek, 0, sizeof(s_peek));
    s_peek.last_cycle_tick = now_tick;

    _set_phase(LINK_PHASE_DEMOD, now_tick);

    /* 清除可能残留的井上发送请求（上一 LINKED 会话遗留） */
    taskENTER_CRITICAL();
    s_tx_req_pending = false;
    taskEXIT_CRITICAL();

    bsw_adc_ringbuf_disable();
    mcal_timer_ic_start(MCAL_TIMER_TIM1);

    /* 按角色固化初始收/发方向：端点恒单侧，中继从上行开始听 */
    switch (app_node_fsm_get_role())
    {
    case NODE_ROLE_UNDERGROUND:
        _set_link_dir(APP_FREQ_DIR_UPLINK);
        break;
    case NODE_ROLE_SURFACE:
        _set_link_dir(APP_FREQ_DIR_DOWNLINK);
        break;
    case NODE_ROLE_RELAY:
    default:
        _set_link_dir(APP_FREQ_DIR_UPLINK);
        break;
    }

    /* SCAN 刚建链成功：每次扫频成功都向上报 ALARM_LINK_RESTORE[本机][下级]
     * （上游中继转发时同步清除各自故障缓存）；若该下游曾被本机报死，顺带清缓存 */
    if (s_ctx.downstream_relinked)
    {
        s_ctx.downstream_relinked = false;

        if (app_node_fsm_is_relay() && bsw_node_id_has_downstream())
        {
            uint8_t dn = bsw_node_id_get_downstream();
            uint8_t fn = 0U;
            uint8_t fd = 0U;

            if (app_link_fault_cache_get(&fn, &fd)
                && (fn == bsw_node_id_get()) && (fd == dn))
            {
                app_link_fault_cache_clear_match(fn, fd);
            }
            (void)app_msg_send_report_downlink_restore(dn);
        }
    }

    /* SCAN 小循环用尽放弃：向上报 ALARM_LINK_FAIL[本机][下级]。
     * 新下级从未学习成功时允许 downstream=UNKNOWN(0xFF)，否则结果会必然被门禁吞掉。 */
    if (s_ctx.scan_gave_up)
    {
        s_ctx.scan_gave_up = false;

        if (app_node_fsm_is_relay())
        {
            uint8_t dn = bsw_node_id_get_downstream();
            if (app_msg_send_report_downlink_fail(dn) != MSG_SEND_OK)
            {
                bsw_log("[LINK] scan fail report staging failed\r\n");
            }
        }
    }

    /* 频点有效性校验：上/下行两侧频点都无效时不启动解调器，交由 app_link_run()
     * 上报 LINK_EVENT_NEED_LISTEN，清频点与转 SCAN_LISTEN 由状态机统一执行 */
    if (!app_msg_freq_is_locked(app_msg_freq_uplink())
        && !app_msg_freq_is_locked(app_msg_freq_downlink()))
    {
        /* 双侧无效不启解调：井上（无上级）_detect_link_failure 恒 NONE 会静默滞留
         * LINKED 耳聋，此处告警供现场诊断；中继/井下由状态机回落 SCAN_LISTEN */
        bsw_log("[LINK] WARN: both up/down freq pairs invalid, demod not started (node=%u)\r\n",
                (unsigned)bsw_node_id_get());
        /* LED 只指示主状态：频点无效不改变主状态 LINKED 的指示 */
        bsw_led_set_state(LED_STATE_LINKED);
        return;
    }

    /* M4：有暂存告警/残留帧 → 直接进 MOD（TX 相位）发出，不先启解调
     * （半双工：先发后收，发完由 _run_mod 重启解调）；无 pending 才启解调进 DEMOD */
    if (app_msg_send_has_pending())
    {
        _set_phase(LINK_PHASE_MOD, now_tick);
    }
    else
    {
        _restart_demod(now_tick);
        _set_phase(LINK_PHASE_DEMOD, now_tick);
    }

    bsw_led_set_state(LED_STATE_LINKED);
}

void app_link_init(void)
{
    /* 预留：后续可添加链路初始化逻辑 */
}

/* ============================================================================ */
/* LINKED 态 ADC 扫频偷看抑制（转发扫频命令期间防误触发）                          */
/* ============================================================================ */

void app_link_peek_suppress(uint32_t now_tick)
{
    s_peek.suppressed    = true;
    s_peek.suppress_tick = now_tick;

    /* 清掉已累积的扫频证据，防恢复瞬间陈旧命中触发回落 */
    memset(s_peek.amp_table, 0, sizeof(s_peek.amp_table));
    s_peek.start_tick      = 0U;
    s_peek.sweep_confirmed = false;

    if (s_peek.adc_on)
    {
        bsw_adc_ringbuf_disable();
        s_peek.adc_on = false;
    }
}

void app_link_peek_resume(void)
{
    s_peek.suppressed = false;

    /* 从全新会话恢复：清累积证据，防抑制前/抑制期间残留频点误判 */
    memset(s_peek.amp_table, 0, sizeof(s_peek.amp_table));
    s_peek.start_tick      = 0U;
    s_peek.sweep_confirmed = false;
}

/* ============================================================================ */
/* 下游故障缓存与心跳存活定时器                                                    */
/* ============================================================================ */

/**
 * 下游故障缓存：记录最近一次已知的断链故障对 (node, downstream)。
 * 来源：
 *  - 自检出：本机存活定时器到期 / 下行断链拦截 → (本机, 下级)
 *  - 转发学习：向上透传 ALARM_LINK_FAIL 时从载荷提取故障对
 * 用途：
 *  - QUERY_HEARTBEAT 需向下穿过断链时，直接向上重报故障，不再向下转发
 * 清除：
 *  - 与曾报死的下游重新建链（SCAN 建链成功）并上报 RESTORE 后
 *  - 向上透传 ALARM_LINK_RESTORE 时
 *  - 直接收到来自缓存死亡下游的有效帧（容错）
 */
static bool    s_fault_cache_valid = false;
static uint8_t s_fault_cache_node  = 0U;
static uint8_t s_fault_cache_down  = 0U;

void app_link_fault_cache_set(uint8_t node_addr, uint8_t down_addr)
{
    s_fault_cache_valid = true;
    s_fault_cache_node  = node_addr;
    s_fault_cache_down  = down_addr;
}

bool app_link_fault_cache_get(uint8_t *p_node_addr, uint8_t *p_down_addr)
{
    if (!s_fault_cache_valid)
    {
        return false;
    }

    if (p_node_addr != NULL)
    {
        *p_node_addr = s_fault_cache_node;
    }
    if (p_down_addr != NULL)
    {
        *p_down_addr = s_fault_cache_down;
    }
    return true;
}

bool app_link_fault_cache_blocks(uint8_t target_addr)
{
    /* 断链 (node, down) 位于本机下方：地址 >= down 的目标都不可达 */
    return s_fault_cache_valid
        && (target_addr >= s_fault_cache_down);
}

void app_link_fault_cache_clear_match(uint8_t node_addr, uint8_t down_addr)
{
    if (s_fault_cache_valid
        && (s_fault_cache_node == node_addr)
        && (s_fault_cache_down == down_addr))
    {
        s_fault_cache_valid = false;
    }
}

void app_link_queue_followup(const proto_frame_t *frame,
                             app_freq_dir_t tx_dir,
                             bool arm_alive_after)
{
    if (frame == NULL)
    {
        return;
    }

    /* 单帧处理周期内至多产生一个跟随帧：直接覆盖即可 */
    s_ctx.followup_frame     = *frame;
    s_ctx.followup_tx_dir    = tx_dir;
    s_ctx.followup_arm_alive = arm_alive_after;
    s_ctx.followup_valid     = true;
}

void app_link_notify_downstream_relinked(void)
{
    /* SCAN 状态机握手成功时调用；由 app_link_enter() 消费并触发恢复上报 */
    s_ctx.downstream_relinked = true;
}

void app_link_notify_scan_gave_up(void)
{
    /* SCAN 小循环用尽放弃时调用；由 app_link_enter() 消费并触发失败上报 */
    s_ctx.scan_gave_up = true;
}

/* ============================================================================ */
/* LINKED 状态运行逻辑                                                            */
/* ============================================================================ */

/**
 * @brief LINKED 状态下的上行断链检测
 * @return 链路事件（LINK_EVENT_NEED_LISTEN = 需转 SCAN_LISTEN）
 *
 * @details
 *  【中心化扫频控制】节点不主动进入 SCAN（扫频），但可主动进入 SCAN_LISTEN：
 *  - 扫频偷看：LINKED 态周期性 ADC 偷看，复用监听方决选识别上级正在扫频
 *             → 转 SCAN_LISTEN 重新监听握手（事件驱动，无静默超时盲等）
 *  - 场景 C：上行频点无效（进场未锁定 / 运行中被作废），且有上级
 *             → 与上级断链，转 SCAN_LISTEN
 *  仅对有上级的节点生效；井上节点（无上级）保持 LINKED 等上位机命令。
 */
static LinkEvent_t _detect_link_failure(void)
{
    /* 井上节点无上级，不做上行断链检测（保持 LINKED 等上位机命令） */
    if (!app_node_fsm_has_uplink())
    {
        return LINK_EVENT_NONE;
    }

    /* 场景 C：上行链路不完整（进场未锁定 / 运行中被作废）→ 与上级断链，回 SCAN_LISTEN。
     * 「不完整」= 上行频点失效 或 上级地址未知，二者缺一即无法与上级通信。
     * 注：接收侧双通道化后已无「接收方向」，直接判上行频点是否仍锁定即可。 */
    if (!app_msg_freq_is_locked(app_msg_freq_uplink())
        || !bsw_node_id_has_upstream())
    {
        bsw_log("[LINK] uplink lost: locked=%d upstream=%d, need listen\r\n",
                (int)app_msg_freq_is_locked(app_msg_freq_uplink()),
                (int)bsw_node_id_has_upstream());
        return LINK_EVENT_NEED_LISTEN;
    }

    /* 扫频偷看命中：ADC 偷看复用监听方决选判定上级正在扫频 → 回落 SCAN_LISTEN
     * 重新监听握手（事件驱动，替代原静默超时盲等）。 */
    if (s_peek.sweep_confirmed)
    {
        s_peek.sweep_confirmed = false;
        bsw_log("[LINK] upstream sweep detected, fall back to listen\r\n");
        return LINK_EVENT_NEED_LISTEN;
    }

    return LINK_EVENT_NONE;
}

LinkEvent_t app_link_run(uint32_t now_tick)
{
    /* 井上命令在途超时兜底：数据回复迟迟未回则解锁，允许再次发起 */
    if (s_ctx.ax_query_wait
        && ((int32_t)(now_tick - s_ctx.ax_answer_deadline) >= 0))
    {
        s_ctx.ax_query_wait = false;
        bsw_log("[LINK] surface query answer timeout, command unlocked\r\n");
    }

    /* 井上下行频对失效：无上行可检测，滞留 LINKED 且解调未启动（聋）。
     * 周期串口告警提示上位机重发 SCAN 重建；恢复由 SCAN order 驱动，不自发 SCAN。 */
    if (!app_node_fsm_has_uplink()
        && !app_msg_freq_is_locked(app_msg_freq_downlink())
        && ((now_tick - s_surface_dn_warn_tick) >= APP_LINK_SURFACE_WARN_INTERVAL_MS))
    {
        s_surface_dn_warn_tick = now_tick;
        bsw_log("[LINK] WARN: surface downlink freq pair invalid, send SCAN to rebuild (node=%u)\r\n",
                (unsigned)bsw_node_id_get());
    }

    /* 逐跳存活定时器到期：判直接下级死。
     * - 中继：缓存故障并向上报 ALARM_LINK_FAIL；
     * - 井上：首跳中继未回 ALIVE，缓存故障 + 串口提示 + 解锁在途命令。
     * 仅在 DEMOD 子阶段结算（收发路径空闲），避免与在途收发冲突。 */
    if ((s_ctx.phase == LINK_PHASE_DEMOD)
        && s_ctx.downstream_alive_armed
        && ((int32_t)(now_tick - s_ctx.downstream_alive_deadline) >= 0))
    {
        s_ctx.downstream_alive_armed = false;

        if (app_node_fsm_is_relay() && bsw_node_id_has_downstream())
        {
            uint8_t dn = bsw_node_id_get_downstream();
            app_link_fault_cache_set(bsw_node_id_get(), dn);
            app_msg_receive_stop();

            if (app_msg_send_report_downlink_fail(dn) == MSG_SEND_OK)
            {
                bsw_log("[LINK] hop alive timeout: dn=%u dead, alarm staged\r\n",
                        (unsigned)dn);
                _set_phase(LINK_PHASE_MOD, now_tick);   /* 等告警发出后重启解调 */
                return LINK_EVENT_NONE;
            }
            bsw_log("[LINK] hop alive timeout: dn=%u dead, alarm stage FAILED\r\n",
                    (unsigned)dn);
            _restart_demod(now_tick);
        }
        else if (app_node_fsm_get_role() == NODE_ROLE_SURFACE)
        {
            app_link_fault_cache_set(bsw_node_id_get(), BSW_NODE_ADDR_RELAY_1);
            s_ctx.ax_query_wait = false;   /* 首跳已断，继续等待端到端结果无意义 */
            bsw_log("[LINK] heartbeat: first-hop alive timeout, surface->relay1 link suspected broken\r\n");
        }
    }

    /* 按子阶段分派（解调 → 处理 → 调制 流水线） */
    switch (s_ctx.phase)
    {
    case LINK_PHASE_DEMOD:
        /* 优先消费井上跨任务发送请求（单槽），否则推进解调流水线。
         * 复查 ax：Cmd 侧门禁在临界区外读取可能过期，消费侧权威复查，
         * 防上一命令回复仍在途时发出新命令（半双工冲突 + ax 记账覆盖） */
        if (s_tx_req_pending && !s_ctx.ax_query_wait)
        {
            proto_frame_t req;
            taskENTER_CRITICAL();
            req              = s_tx_req_frame;
            s_tx_req_pending = false;
            taskEXIT_CRITICAL();
            _start_surface_tx(&req, now_tick);
        }
        else
        {
            _run_demod(now_tick);
        }
        break;

    case LINK_PHASE_PROCESS:
        _run_process(now_tick);
        break;

    case LINK_PHASE_MOD:
        _run_mod(now_tick);
        break;

    default:
        break;
    }

    /* 跨子阶段执行上行断链检测（可能触发转 SCAN_LISTEN） */
    return _detect_link_failure();
}
