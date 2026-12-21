# A-1 修复：解调 UNKNOWN 复位摧毁合法跳变帧

## Summary（做什么 / 为什么）

**问题**：连续相位 DAC 在 bit 边界切频时产生一个"混合周期"（跨边界周期一部分按旧采样率、
一部分按新采样率输出），其等效频率落入 f0/f1 之间的盲区 → 解调器判为 `FREQ_UNKNOWN`。
当前 [bsw_bfsk_demod.c#L240-L244](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L240-L244)
对**任何** UNKNOWN 周期立即 `_reset_pipe`，清空 `bit_count/consumed_bits` 与窗口。该复位发生在
机制 2（切换检测 push，L246）**之前**，把正在累积、尚未 push 的"在途旧 bit"摧毁。

**放大效应**：bit 周期 200ms 恰为所有网格频点（20–100Hz，步进 10Hz）的整数倍周期
（每 bit 采样数 = 20f ≡ 0 mod 100），故同一帧内每个 bit 边界的切频都落在正弦表**同一相位 k**。
若 k 落入脆弱带，则**整帧所有跳变 bit 全部丢失** → CRC 必败 → 整帧丢弃。这不是偶发噪声，
而是由发射波形物理决定的系统性缺陷。

**修复策略（接收侧、最小改动、不动发射波形）**：把"单个 UNKNOWN 即复位"改为
"**单个 UNKNOWN 跳过并保持窗口**（让下一个纯新频周期触发机制 2 正常 push 旧 bit）；
**连续 UNKNOWN 达阈值才复位**（持续噪声/错频/停发的明确出口）"。
发射侧连续相位切频（无毛刺、DMA 不重启）是有意设计，保持不变。

**本轮不动**：发射侧 DAC/TIM4 切频时序；机制 1/机制 2 的 push 判据与 125ms 门槛；
对称性容差 t_full/4；双流水线仲裁；协议层。仅改 UNKNOWN 分支的处理语义。

## Current State Analysis（现状，本轮已重新读码确认）

### 解调信号链（bsw_bfsk_demod.c，全 610 行已读）
- ISR [HAL_TIM_IC_CaptureCallback#L521-L610](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L521-L610)：
  TIM1 CH1/CH2 捕获上升/下降沿，算 t_high/t_low/t_full（L548-L566）。
- 对称性检查 [L568-L580](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L568-L580)：
  容差 `symmetry_tolerance = t_full / 4`（L573，25%，很松）；不对称 → 丢弃回 EDGE_WAIT_FALL。
- 分类 + 喂流水线 [L582-L593](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L582-L593)：
  `half_period = t_full/2` → 每条启用 pipe 调 `_classify_freq` → `_process_freq_result`。
- [_classify_freq#L179-L190](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L179-L190)：
  half_period 落 f0 tick 窗 → F0；落 f1 tick 窗 → F1；否则 **UNKNOWN**。
  tick 窗由 [_compute_pipe_bounds#L200-L212](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L200-L212)
  按 ±5Hz（`DEMOD_FREQ_TOL_DHZ = 步进/2`，L50）算出。
- [_process_freq_result#L238-L290](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L238-L290)：
  - **L240-L244：UNKNOWN → `_reset_pipe` → return（A-1 缺陷点）**。
  - L246-L265 机制 2：`window_current_freq != UNKNOWN && != freq` → 若 elapsed≥125ms 且未 push → push 旧 bit → 重锚窗口。
  - L267-L273 同频累积 stable_count（该字段仅累加，不参与任何判据，vestigial）。
  - L275-L289 机制 1：`window_elapsed ≥ bit_period(200ms)` 且 ≥125ms 且未 push → push → 重锚。
- [_reset_pipe#L147-L157](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L147-L157)：
  清 window_start/current_freq/stable_count/bit_pushed + **bit_count=0 / consumed_bits=0**（不清 overflow）。
- 门槛宏 [L53](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L53)：
  `DEMOD_MIN_BIT_DURATION_MS = BIT_PERIOD×5/8 = 125ms`。
- pipe 结构 [L87-L108](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L87-L108)：
  无 unknown_streak 字段（本轮新增）。
- 初始化：静态零初始化（L126）+ init memset（L316）；_reset_all（L163）launch/stop 时复位两 pipe。

### 发射侧连续相位切频（mcal_dac.c，已读确认）
- [mcal_dac_sine_set_freq#L126-L165](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_dac/mcal_dac.c#L126-L165)：
  运行态仅写 PSC/ARR 预装载（L151-L152，AutoReloadPreload=ENABLE L111），
  **不产生更新事件、不重启 DMA**（L162 注释"运行态…下一个更新事件自然生效，输出无毛刺"）。
  仅停止态才写 EGR.UG 载入影子（L154-L161）。
- DMA 循环搬运 100 点正弦表（[sine_start#L167-L189](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_dac/mcal_dac.c#L167-L189) 只启动一次）。
- 结论：运行中切频，新采样率在**下一个 TIM4 更新事件**生效，该事件不与正弦表周期边界对齐 →
  跨边界的那一个周期是"混合周期"。**A-1 发射侧机理成立。**

## Root Cause（机理 + 算例 + 整帧放大，已复核）

### 混合周期为何落盲区
设 f0=20Hz（周期 50ms）、f1=40Hz（周期 25ms），正弦表 100 点。
旧采样周期 0.5ms/点，新 0.25ms/点。切频落在表相位 k（0..99）：
混合周期时长 = k×0.5 + (100−k)×0.25 ms。
- k=25：t_full=31.25ms。高半周（前 50 点）=25×0.5+25×0.25=18.75ms，低半周（后 50 点）=50×0.25=12.5ms。
  asym=6.25ms < 容差 31.25/4=7.8125 → **对称检查通过**。
  half=15.625ms → 等效频率 1000/31.25=**32Hz**。
- 分类窗：f0=20±5→[15,25]Hz；f1=40±5→[35,45]Hz。32Hz 落 **(25,35) 盲区** → UNKNOWN。
- 脆弱带推导：等效频率 f_eq=1000/(25+0.25k)。落盲区需 25<f_eq<35 → 14.3<k<60；
  再叠加对称检查（k 越大 asym 越大），上界约 k=33（k=34 时 asym=8.5>tol=8.375 被丢弃）。
  故 **k∈[15,33]** 时混合周期通过对称检查且判 UNKNOWN。（反向 f1→f0 有对应脆弱带。）

### 为何摧毁在途 bit
bit 边界（200ms）处：旧频最后一个纯周期约在 150ms（20Hz 第 3 周期末），
机制 1 需 elapsed≥200ms 才 push（L278），此时尚未 push。
混合周期在 ~200ms 到达 → UNKNOWN → **L242 _reset_pipe 先于机制 2 执行** →
bit_count/consumed_bits 清零、window_current_freq 归 UNKNOWN。
随后纯新频周期到达时，机制 2 的 `window_current_freq != UNKNOWN` 条件已不成立（被复位清成 UNKNOWN）
→ 走 L268 当作"新窗口起点"，**旧 bit 永久丢失**。

### 整帧放大
每 bit 采样数 = 更新率×0.2s = (100f)×0.2 = 20f。网格 f=10k Hz → 20f=200k ≡ 0 (mod 100)。
故 DMA 表指针在每个 bit 边界回到**同一相位** → 同帧所有跳变边界共享同一 k。
k 落脆弱带 → **整帧每个跳变 bit 都被复位摧毁** → 帧内跳变 bit 全丢 → CRC 败 → 整帧丢弃。
（连续同频 bit 由机制 1 每 200ms push，不受影响；受害的是跳变 bit。）

### 对照：非脆弱相位为何正常
k=14 时 f_eq≈35.09Hz 落 f1 窗 → 混合周期直接判 F1 → 机制 2 检测 F0→F1 切换 →
elapsed≈200ms≥125 → 正常 push 旧 bit。**缺陷仅发生在混合周期落盲区判 UNKNOWN 时。**
修复目标：让 UNKNOWN 路径的行为与"判为新频"路径一致（保住旧 bit）。

## Proposed Changes（逐文件 what/why/how）

### 1. bsw_bfsk_demod.c — 新增阈值宏（配置参数区，L53 附近）
新增：
```c
/* A-1：连续 UNKNOWN 复位阈值。连续相位 DAC 切频在 bit 边界产生单个"混合周期"
 * （等效频率落 f0/f1 盲区）→ 单周期 UNKNOWN，是合法跳变的物理伪影而非噪声：
 * 跳过并保持窗口，让下一个纯新频周期经机制 2 正常 push 旧 bit。
 * 仅当连续 UNKNOWN 达本阈值（持续噪声/错频/停发）才复位流水线，提供明确出口。
 * 阈值=2：合法跳变最多 1 个混合周期，绝不会误复位；≥2 连续 UNKNOWN 必为异常。 */
#define DEMOD_UNKNOWN_RESET_STREAK  2U
```

### 2. bsw_bfsk_demod.c — pipe 结构新增计数字段（L87-L108）
在 `window_bit_pushed`（L101）后新增：
```c
    uint8_t  unknown_streak;        /* A-1：连续 UNKNOWN 周期计数（命中已知频率或复位时清零） */
```
（静态零初始化 + init memset + _reset_pipe 清零，无需额外初始化。）

### 3. bsw_bfsk_demod.c — _reset_pipe 清零计数（L147-L157）
在 `pipe->window_bit_pushed = 0;`（L152）后新增：
```c
    pipe->unknown_streak = 0u;
```

### 4. bsw_bfsk_demod.c — _process_freq_result UNKNOWN 分支改"保持+阈值复位"（L240-L244）
将：
```c
    if (freq == FREQ_UNKNOWN) {
        /* 无效周期（该频对未命中） → 复位本流水线 */
        _reset_pipe(pipe, now_tick);
        return;
    }
```
改为：
```c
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
```
（机制 2/机制 1 及其余逻辑完全不变。streak 在阈值 2 处即被 _reset_pipe 清零，
取值恒为 {0,1,2}，uint8_t 无溢出风险。）

## Assumptions & Decisions（假设与已定决策）

1. **接收侧修复，不动发射波形**：连续相位切频（无毛刺、DMA 不重启）是有意设计；
   改发射侧相位对齐会引入相位跳变/每 bit 最多一周期切换延迟，破坏 200ms 网格，风险更大。
   接收侧"跳过单个 UNKNOWN"即可让脆弱相位路径与非脆弱路径行为一致，最小且充分。
2. **阈值=2 的物理依据**：合法跳变恰好产生 1 个混合周期（速率在单个更新事件生效，
   下一周期即纯新频，网格频点 DAC 误差<1Hz 必落窗）。故 1 个 UNKNOWN 必须保留；
   ≥2 连续 UNKNOWN 只能是持续噪声/错频/停发 → 复位。阈值 2 是保住合法帧的最小值。
3. **保持窗口而非复位**：跳过 UNKNOWN 时不动 window_start/current_freq/bit_pushed，
   下一个纯新频周期触发机制 2：elapsed≈200ms+新频周期≥125ms → push 旧 bit（正确），
   再重锚窗口。push 时刻较理想边界滞后≤1 个新频周期（10–50ms），协议层按流式+CRC 收帧、
   非严格时钟采样，该抖动不影响 bit 序列正确性，无累积漂移（机制 2 每次重锚）。
4. **已 push 的旧 bit 不会重复 push**：若旧 bit 已经机制 1 push（window_bit_pushed=1），
   跳变时机制 2 因 bit_pushed==1 不再 push，仅重锚 → 无重复。
5. **持续 UNKNOWN 的出口**：达阈值复位 → 停止 push → 协议层收不到完整帧 → 上层超时/ERROR
   重启解调（与原复位语义一致），满足"失败分支有明确标志与出口"。
6. **不动 vestigial 的 window_stable_count**：该字段不参与判据，跳过 UNKNOWN 时不累加即可，
   不顺手清理（避免范围蔓延）。
7. **不新增日志/ISR 打印**：UNKNOWN 分支在 ISR 上下文，保持无打印（与原一致）。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，必须 Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`（重点：新增字段/宏无重定义、无 unused 告警）。
2. **静态自检（grep）**：
   - `bsw_bfsk_demod.c` 含 `DEMOD_UNKNOWN_RESET_STREAK`（1 定义 + 1 引用）、
     `unknown_streak`（结构 1 + _reset_pipe 1 + UNKNOWN 分支递增/判阈 2 + 已知频率清零 1）。
   - UNKNOWN 分支不再无条件 `_reset_pipe`；`_reset_pipe` 仅在 streak≥阈值时调用。
   - 机制 1/机制 2 判据（125ms、200ms、bit_pushed）未被改动。
3. **逻辑复核（逐路径）**：
   - 脆弱跳变（混合→UNKNOWN×1→纯新频）：旧 bit 经机制 2 push，新 bit 随后 → 帧保住。
   - 非脆弱跳变（混合→新频）：行为不变（机制 2 push）。
   - 长同频 run + 单个噪声 UNKNOWN：跳过保持，机制 1 仍 200ms push → 不受影响。
   - 持续噪声/错频（UNKNOWN×≥2）：复位 → 停 push → 上层重启（明确出口）。
   - 已 push 旧 bit 遇跳变：机制 2 不重复 push。
   - 首 bit（window_current_freq=UNKNOWN）：已知频率清零 streak，机制 1 正常 → 不变。
4. 本轮不做硬件在环；发射侧及其余模块不动。

## 复确认结论（本轮重新读码）

A-1 **真实存在**，证据链完整：
- 发射侧连续相位切频（mcal_dac.c L151-L162 运行态不重启 DMA/不对齐表边界）→ 混合周期物理必然。
- 接收侧对称容差 t_full/4 过松（L573）→ 混合周期可通过；±5Hz 容差 vs ≥20Hz 频对间距 → ≥10Hz 盲区必然存在。
- UNKNOWN 无条件复位（L240-L244）先于机制 2（L246）→ 在途 bit 被摧毁。
- 200ms 为所有网格频点整数倍周期 → 同帧跳变相位一致 → 整帧放大。
算例 f0=20/f1=40、k=25 → 32Hz 落盲区，已数值验证。修复方案针对该机理，最小且充分。

## 实施与验证结果（已闭环）

4 处编辑均已落地（bsw_bfsk_demod.c，发射侧及其余模块未动）：
- 阈值宏 `DEMOD_UNKNOWN_RESET_STREAK 2U`（L59）。
- pipe 结构新增 `uint8_t unknown_streak`（L108）。
- `_reset_pipe` 清零 `unknown_streak`（L160）。
- `_process_freq_result` UNKNOWN 分支改"递增计数→达阈值才复位→return"，
  已知频率入口清零计数（L248-L261）；机制 2（L263-L282）/机制 1（L292-L306）判据未改。

验证：
1. **Keil 编译 ExitCode=0，`0 Error(s), 0 Warning(s)`**（仅 bsw_bfsk_demod 增量重编+链接+hex，
   Code=61796 RO=2368 RW=348 ZI=23124）。
2. grep 核对：`DEMOD_UNKNOWN_RESET_STREAK` 1 定义+1 引用；`unknown_streak` 结构/复位清零/
   递增/判阈/已知清零共 6 处，与计划一致；UNKNOWN 分支不再无条件复位。
3. 逐路径逻辑复核通过（脆弱跳变保帧、非脆弱不变、单噪声保持、持续噪声复位出口、
   已 push 不重复、首 bit 不变），见 Verification §3。

A-1 已修复闭环。本轮仅处理 A-1；A-2/A-3/A-4/A-5 及 B 类项未动，留待后续。