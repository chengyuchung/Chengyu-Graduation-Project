# 应答时隙提速改造方案（方案 A）

> 能量窗 100ms + 2 次确认 + STEP≈300ms
> 状态：**待审批**。批准前不改任何代码。
> 适用工程：`02_MCU_Code`（STM32L476 / Keil）。

---

## 0. 背景与目标

### 0.1 现状（改造前）

| 量 | 现值 | 推导来源 |
|---|---|---|
| 码元周期 `BIT_PERIOD_MS` | 200ms | 4×最小频率(20Hz)周期(50ms) |
| 能量 RMS 窗 | 200ms / 200 点 | `ADC_WINDOW_1BIT_LEN`（=1×BIT） |
| 总线检查间隔 `LISTEN_BUS_CHECK_INTERVAL_MS` | 200ms | =1×BIT |
| 强能量确认 `LISTEN_REPLY_CONFIRM_MS` | 400ms | =2×BIT |
| 应答槽间距 `BSW_NODE_REPLY_STEP_MS` | 1000ms | =5×BIT |
| 底节(id=49)槽等待 | 49×1000 = **49s** | `get_reply_delay_ms()` |

问题：能量检测、总线检查、确认、时隙这一族时序**全部由 BIT 推导**，而 BIT 又被调制/解调锁死，导致时隙无法独立压缩。

### 0.2 目标

- 把应答槽间距 STEP 从 1000ms 压到 **≈300ms**，底节槽等待 49×300 = **14.7s**（约 3.3× 提速）。
- 能量窗、检查间隔、确认时长与 BIT **解耦**，成为独立常量。

### 0.3 不可动摇的约束

- **`BIT_PERIOD_MS = 200ms` 绝不能改。** 它是 BFSK 调制码元周期，直接连载波频率（20Hz=4 周期/bit）与解调 bit 时序。改它等于改整个物理层。
- **`ADC_WINDOW_1BIT_LEN = 200 点` 不能改。** SCAN 侧用它做 1010 交替检测（Goertzel 选频），窗口必须 ≤1 比特，否则一个窗同时含 f0+f1 会抹平交替、无法计数切换（见 [app_freq_detector.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_freq_detector/app_freq_detector.c#L150-L155)）。
- **`ADC_WINDOW_LEN = 400 点` 不能改。** 扫频 Goertzel 分析窗，分辨率 2.5Hz<10Hz 步进，用于分辨相邻频点决选频对。

> 结论：本次只动"能量/LBT/仲裁/时隙"这一族，**频率检测路径（Goertzel）与调制解调完全不碰**。

---

## 1. 关键设计决策

### 1.1 能量窗为什么取 100ms

- 100ms 对 20~100Hz 的**所有**扫频频点恰好是整数个周期：周期数 = f/10（20Hz→2、30Hz→3、…、100Hz→10）。
- 整周期 ⇒ 去 DC 精确（窗均值=真实 DC）、相位无关、RMS² 测得稳，不随信号初相抖动。
- 100ms = 1/(10Hz) = 1/扫频步进，是整个频点表的公共周期（表频点 GCD=10Hz）。因此可由 `SWEEP_STEP` 推导，随扫频范围自动保持整周期性质。
- RMS² 是**归一化均方值（除以 N）**，门槛与窗长无关 ⇒ 两档门槛 50000 / 200000 原则上**不需要随窗长改动**（现场噪声标定另议，见 §3.3）。

### 1.2 检查间隔 = 100ms、确认 = 2×100 = 200ms

- 检查间隔取 = 能量窗长，每次检测恰好覆盖一个完整新鲜窗口，无重叠冗余、无空洞。
- **2 次确认（强能量持续 200ms）** 用来区分"持续的 1010 应答"与"瞬时噪声"，避免噪声抖动造成误退让。
- 单次检测方案已被否：瞬时噪声即可触发退让，鲁棒性不足。

### 1.3 STEP 为什么取 300ms（= 3×能量窗）

STEP 必须覆盖"他节点开始发射 → 本节点确认退让"的完整检测延迟：

```
STEP ≥ DAC建立 + 能量窗填充 + 2次确认 + 检查栅格对齐
分解：STEP = 填窗(1×100ms) + 确认(2×100ms) = 300ms
```

- 100ms 时隙被否的原因：填窗延迟≈窗长 100ms + DAC 建立，零裕量会撞车。
- 300ms 的裕量分析见 §3.2：对"明显高于强门槛"的 1010 信号有 ~100ms 裕量；即便信号贴门槛的零裕量边界，代码"先总线检查退让、后查槽发射"的顺序仍保证确定性退让。

---

## 2. 改动清单

### 2.1 新增宏（[mcal_syscfg.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_syscfg/mcal_syscfg.h)）

在"ADC 单比特窗"之后新增能量窗常量（与 BIT 解耦，由扫频步进推导）：

```c
/* ========== 能量/LBT/仲裁窗（与比特周期解耦） ==========
 * 窗长 = 1/扫频步进频率 = 整个频点表的公共周期（当前 1/10Hz = 100ms）。
 * 对 20~100Hz 所有频点恰为整数周期（周期数=f/10），去DC精确、相位无关。
 * 前提：START 为 STEP 整数倍（下方编译期守卫保证）。 */
#define MCAL_SYS_CFG_ENERGY_WINDOW_MS \
    (1000U * MCAL_DAC_FREQ_DECI_PER_HZ / MCAL_SYS_CFG_SWEEP_STEP_DHZ)   /* 当前 100ms */

#define MCAL_SYS_CFG_ADC_ENERGY_WINDOW_LEN \
    (MCAL_SYS_CFG_ADC_FS_HZ * MCAL_SYS_CFG_ENERGY_WINDOW_MS / 1000U)    /* 当前 100 点 */
```

新增编译期守卫：

```c
#if ((MCAL_SYS_CFG_SWEEP_START_DHZ % MCAL_SYS_CFG_SWEEP_STEP_DHZ) != 0U)
#error "MCAL_SYSCFG: START must be a multiple of STEP for integer-cycle energy window"
#endif

#if (MCAL_SYS_CFG_ADC_ENERGY_WINDOW_LEN == 0U)
#error "MCAL_SYSCFG: ENERGY_WINDOW_LEN derived to 0"
#endif

#if (MCAL_SYS_CFG_ADC_ENERGY_WINDOW_LEN > MCAL_SYS_CFG_ADC_WINDOW_LEN)
#error "MCAL_SYSCFG: ENERGY_WINDOW_LEN must not exceed ADC_WINDOW_LEN"
#endif
```

> 说明：`ADC_WINDOW_1BIT_LEN`（200 点）**保留不动**，继续供 SCAN 侧 1010 交替检测；新增的 `ADC_ENERGY_WINDOW_LEN`（100 点）专供能量/LBT/仲裁。两者从此分道。

### 2.2 修改的宏 / 代码

| # | 文件 | 对象 | 现值 | 新值 |
|---|---|---|---|---|
| 1 | [bsw_adc_ringbuf.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.c#L271-L300) | `calc_rms_sq()` 的 `len` 与 `snapshot[]` | `ADC_WINDOW_1BIT_LEN`(200) | `ADC_ENERGY_WINDOW_LEN`(100) |
| 2 | [bsw_adc_ringbuf.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.h#L144-L160) | `calc_rms_sq` 注释 | "单比特窗 200 点" | "能量窗 100 点" |
| 3 | [app_scan_listen.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L86) | `LISTEN_BUS_CHECK_INTERVAL_MS` | `APP_MSG_FREQ_BIT_PERIOD_MS`(200) | `MCAL_SYS_CFG_ENERGY_WINDOW_MS`(100) |
| 4 | [app_scan_listen.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L91) | `LISTEN_REPLY_CONFIRM_MS` | `2×BIT`(400) | `2×MCAL_SYS_CFG_ENERGY_WINDOW_MS`(200) |
| 5 | [bsw_node_id.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_node_id/bsw_node_id.h#L54-L55) | `BSW_NODE_REPLY_STEP_MS` | `5×BIT`(1000) | `3×MCAL_SYS_CFG_ENERGY_WINDOW_MS`(300) |
| 6 | [bsw_bfsk_mod.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L57-L61) | `BSW_BFSK_MOD_LISTEN_FILL_MS` | `BIT`(200) | `MCAL_SYS_CFG_ENERGY_WINDOW_MS`(100) |
| 7 | [app_link.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L55) | `APP_LINK_TX_GUARD_WINDOW_MS` | `BIT+10`(210) | `MCAL_SYS_CFG_ENERGY_WINDOW_MS+10`(110) |
| 8 | [app_remote_cmd.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L43) | `NOISE_MON_SAMPLE_MS` | `BIT+10`(210) | `MCAL_SYS_CFG_ENERGY_WINDOW_MS+10`(110) |
| 9 | [app_task.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.h#L59-L102) | 栈注释（CMD/TX 任务） | "800B(400点)"（已陈旧） | "200B(100点)" |

要点：
- **#1** `calc_rms_sq` 栈快照从 200 点(400B) 降到 100 点(200B)，算法（去 DC 均方、除 N 归一化）不变。
- **#3/#4** 检查间隔与确认改由能量窗推导，不再依赖 BIT；`_run_quiet_observe` 的 `streak×interval≥confirm` 逻辑不变（2×100≥200）。
- **#5** STEP=3×能量窗=300ms，注释写明"填窗 1× + 确认 2×"分解。`bsw_node_id.h` 已 include `mcal_syscfg.h`，可直接引用。
- **#6/#7/#8** 三处"等能量窗填满"的等待都随 100ms 窗缩短（+10ms 裕量保留）。它们只影响 LBT/TX-guard/噪声监测的启动等待，不影响帧空中时长。

### 2.3 明确不改（BIT 推导的握手 / 帧空中时长族）

以下全部仍由 `BIT_PERIOD_MS=200ms` 推导，**数值不变**，保证握手帧空中时长与收发对称：

- `LISTEN_REPLY_1010_MS = 25×BIT = 5000ms`（1010 回发时长）
- `LISTEN_HANDSHAKE_TOTAL_TIMEOUT_MS = 350×BIT = 70000ms`
- `LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS = 150×BIT = 30000ms`
- `SCAN_1010_TAIL_MS = 25×BIT`、`SCAN_TX_ASK_FREQ_PAIR_DONE_MAX_MS = 150×BIT`、`SCAN_WAITE_ASK_FREQ_PAIR_TIMEOUT_MS = 175×BIT`
- `BSW_BFSK_MOD_LISTEN_MAX_MS = 13×BIT`（LBT 强制发送上限，与帧时长相关，非能量窗）
- `app_link.c` 各帧空中时长 / 余量（`SHORT_FRAME_AIR_MS`、`DATA_FRAME_AIR_MS`、`BASE_MARGIN_MS`、`HOP_SAFETY_MARGIN_MS` 等）
- 两档门槛 `SIGNAL_THRESHOLD=50000`、`STRONG_SIGNAL_THRESHOLD=200000`（RMS² 归一化，窗长无关）
- `app_freq_detector.c` / `bsw_freq_analyzer.c`（Goertzel 频率检测，独立路径）

### 2.4 自动随动（公式推导，无需手改）

| 文件 | 量 | 新数值 |
|---|---|---|
| [bsw_node_id.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_node_id/bsw_node_id.c#L31-L37) | `get_reply_delay_ms() = id×STEP` | id=49 → 14700ms |
| [app_scan_listen.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.h#L53) | `LISTEN_QUIET_OBSERVE_MAX_MS = 49×STEP + 10×BIT` | 14700+2000 = **16700ms** |
| [app_scan.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.h#L59-L62) | `SCAN_WAIT_1010_TIMEOUT_MS = 会话 + 49×STEP + 1010尾 + 握手预算` | 3800+14700+5000+70000 = **93500ms** |

> 这些宏本就写成 STEP 的公式，改 STEP 后自动收缩，收发两侧同源、无需手工对齐。

---

## 3. 时序自洽推导

### 3.1 避让检测延迟模型

- 环形缓冲**恒满**（循环 DMA），不存在"从空填满"的启动延迟；他节点信号是**滑入**已有窗口。
- 设接收 1010 满窗 RMS² = S，强门槛 T = 200000，所需信号占比 ρ = T/S。
- 检查栅格在 m×I（I=100ms），窗覆盖 [(m-1)I, mI]。窗内信号占比 > ρ 判"强"。
- 首个强检查 ≈ 信号进入后 ρ×I 向上取整到栅格；**确认 = 首个强检查 + I**（streak=2，2×100≥200）。

### 3.2 相邻节点碰撞避免（k 发射，k+1 必须在自己槽前退让）

取 k=1、STEP=300、I=100，两节点近似同时进入 QUIET_OBSERVE：

```
node1 槽 = 300ms 到点 → 唤醒 DAC 发 1010（D_dac 很小），信号 on ≈ 300ms
node2 检查栅格 = 100,200,300,400,500,600,...   node2 槽 = 600ms
  check@300  窗[200,300]  信号未进入        → 不强, streak=0
  check@400  窗[300,400]  占比≈(100-D_dac)/100，ρ<0.95 即强 → streak=1
  check@500  窗[400,500]  满窗强            → streak=2 → 确认退让 @500ms
  500ms < node2 槽 600ms  ⇒ 裕量 100ms，node2 在发射前已退让
```

**结论：**
- 只要接收 1010 高于强门槛约 5% 以上（ρ<0.95），STEP=300 就有 ~100ms 裕量。强门槛本就取安静门槛 4 倍、专抓强信号，正常 1010 远高于它 ⇒ 裕量充足。
- **零裕量边界**（ρ≥0.95 且 D_dac>0）：确认恰在槽时刻完成。[_run_quiet_observe](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L655-L711) 步骤 1"总线检查→退让 return"**先于**步骤 3"查槽→发射"，同一次 `run()` 内退让优先 ⇒ 仍确定性退让，不撞车。

### 3.3 前提与风险（需硬件实测确认）

| 前提 | 要求 | 现状判断 |
|---|---|---|
| DAC 建立延迟 D_dac | < ~100ms（越小裕量越大） | [bsw_dac_wave_sleep(false)](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_dac_wave/bsw_dac_wave.c#L98-L114)→`_apply` 立即启动，无软件延时；模拟建立需实测，预期 ≪100ms |
| 入口抖动 J（各节点 QUIET_OBSERVE 入口时刻差） | J + D_dac < ~100ms | 所有节点听同一扫频、首命中≈同时、会话 3800ms 后≈同时入口，J 预期 ≪100ms |
| 接收 1010 强度 | RMS² 明显 > 200000 | 现场标定；若实测贴门槛，把 STEP 提到 4×100=400ms（一行宏） |

> 噪声门槛复核：窗长 200→100ms 后，白噪声 RMS² 期望不变（归一化），但方差略增（样本数减半）。2 次确认（持续 200ms）已提供噪声免疫；若现场误退让率上升，优先上调 `STRONG_SIGNAL_THRESHOLD`，而非回退窗长。

### 3.4 收发两侧超时核对

- 底节等待 49×300 = **14700ms**；`LISTEN_QUIET_OBSERVE_MAX_MS=16700` 覆盖（含 10×BIT 余量）。
- `SCAN_WAIT_1010_TIMEOUT_MS=93500` 覆盖 会话 3800 + 槽 14700 + 1010 尾 5000 + 握手 70000。
- 握手各段仍 BIT 推导不变（1010 发 5000ms、ASK/FREQ_PAIR 空中时长不变）⇒ 收发对称自洽。
- **1010 发 5000ms ≫ STEP 300ms**：node k+1 槽到时 node k 仍在发 ⇒ node k+1 必须退让。这正是仲裁意图——最低 ID 节点胜出，其余听到强应答后退让回 SWEEP。语义与现状一致，只是更快。

---

## 4. 验证计划

1. **静态一致性**：grep 确认能量/检查/确认/STEP 不再残留 BIT 推导；`ADC_WINDOW_1BIT_LEN` 仍仅供 `app_freq_detector` 使用；新增编译期守卫通过。
2. **Keil 编译**：0 Error 0 Warning。
3. **逻辑核对**：`calc_rms_sq` 栈 200B；`LISTEN_QUIET_OBSERVE_MAX_MS=16700`、`SCAN_WAIT_1010_TIMEOUT_MS=93500` 数值；`get_reply_delay_ms(49)=14700`。
4. **硬件（后续上板）**：
   - 实测接收 1010 满窗 RMS²（确认 ≫200000）、DAC 建立延迟、入口抖动。
   - 多节点同总线仲裁：最低 ID 胜出、其余退让，无碰撞。
   - 底节建链时延 ≈ 14.7s + 握手段，对比改造前 49s。

---

## 5. 回退策略

- 所有改动集中在宏，无状态机结构改动。
- 若现场不稳：**STEP → 4×能量窗 = 400ms** 一行回退（增大裕量）；或单独上调强门槛 / 确认次数。
- 能量窗、检查间隔、确认、STEP 已各自独立，可分别微调而不牵动 BIT 与频率检测路径。

---

## 6. 改动文件汇总

| 文件 | 动作 |
|---|---|
| `MCAL/mcal_syscfg/mcal_syscfg.h` | 新增能量窗宏 + 3 条守卫 |
| `BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.c` | `calc_rms_sq` 换 100 点窗 |
| `BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.h` | 注释更新 |
| `BSW/bsw_node_id/bsw_node_id.h` | STEP=3×能量窗=300ms |
| `BSW/bsw_bfsk_mod/bsw_bfsk_mod.c` | LBT 填充等待=100ms |
| `APP/app_scan_listen/app_scan_listen.c` | 检查间隔=100ms、确认=200ms |
| `APP/app_link/app_link.c` | TX-guard 窗=110ms |
| `APP/app_remote_cmd/app_remote_cmd.c` | 噪声监测等待=110ms |
| `APP/app_task/app_task.h` | 栈注释更新 |

> 不碰：`app_freq_detector.c`、`bsw_freq_analyzer.c`、`bsw_bfsk_mod.h`（LISTEN_MAX）、`app_scan.h`/`app_scan_listen.h` 的 BIT 族宏（自动随动除外）、调制/解调/协议层。