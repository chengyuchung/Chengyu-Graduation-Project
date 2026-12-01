# LINKED 态 ADC 扫频偷看 → 复用监听方扫频识别 → 事件驱动回落 SCAN_LISTEN

## Context（为什么做 / 本次修订）

硬件上接收信号同时进 ADC 与 TIM1（半周期解调），但现有代码 LINKED 态只开 TIM1 解调、关 ADC，
靠"150s 静默超时"盲等回落 SCAN_LISTEN。用户提出：ADC 与 TIM1 解调可共存，不如在 LINKED 态
**周期性短暂开 ADC 偷看总线是否出现上级扫频**，看到扫频再回落——把"盲等超时"换成"事件驱动"。

用户已拍板：
- 架构 = **粗触发 + 完整监听**：LINKED 偷看命中即回落 SCAN_LISTEN，由现有完整监听 + 三次握手精确裁定。
- **完全移除 150s 静默超时**（纯事件驱动）。

**本次修订（上一版被否）**：上一版新造"集中度 second<energy/2 + 跨窗 distinct≥3"判据，用户指出
应**直接复用扫频建联时监听方"找频点、识别是否在扫频"的现有逻辑**（幅度表 max-hold + `_select_freq_pair`
决选：≥4 强频点 / ≥70%max / 间隔≥20Hz）。本版据此重写：**不再新造判据、不改 analyzer**，把监听方的
识别算法抽成共享纯函数，偷看与监听共用同一套门限。

## 关键事实（已核实）

- **ADC 本就在算频率、判带内**：`bsw_freq_analyzer_analyze_n(snapshot, n, &result)` 对 init 注入的
  9 个频点（20~100Hz，0.1Hz 单位 200~1000）逐一 Goertzel，**只返回带内最强频点**
  `{freq_dhz, energy, amplitude}`，且 `energy < ENERGY_THRESHOLD(5000)` 时返 `ERR_NO_SIGNAL`。
  → 偷看直接消费它的输出即满足"算频率 + 判是否属于扫频频点范围"，**无需给 analyzer 加任何字段**。
- 监听方识别逻辑（`app_scan_listen.c`）：
  - `_update_amp_table(idx, amp)`（L177）：幅度表 max-hold。
  - `_select_freq_pair(&f0,&f1)`（L218）：max_amp → 门限=max_amp×70% → 强频点数≥COUNT/2(=4)
    → 强频点中找幅值最接近且间隔≥2×STEP(=20Hz) 的对；返回 0/-1(不足)/-2(无间距对)。
    **仅相对 70% 门限 + max_amp>0，无绝对幅度下限**（绝对下限由 analyzer 的 5000 能量门限兜底）。
  - 会话：首次命中起算 `SWEEP_SESSION_TIMEOUT_MS`(=3800ms，`app_scan.h` L145)，到期决选。
- ADC（ADC1+DMA+TIM6）与 TIM1 IC 解调独立外设，**可共存**；`app_msg_receive` 不触碰 ADC。
  `app_link` 已有 ADC 短暂开关先例（MOD 的 LBT、TX_GUARD），偷看沿用同一模式。
- `enable()` 先 memset；`snapshot_n(out,len)` 不校验采满 → enable 后须等 ≥len ms。fs=1000Hz，200 点=200ms。
- 回落链路复用：`_detect_link_failure` 返 `LINK_EVENT_NEED_LISTEN` → `app_link_run` 返回 →
  `app_node_fsm.c` `_state_run_linked`（L252）收 NEED_LISTEN → `clear_uplink()` + 转 SCAN_LISTEN。**FSM 不改**。
- ADC 按角色天然互斥：噪声监测 `'n'` 仅井上；偷看仅 `has_uplink()` 节点（中继+井下）。**无需跨任务仲裁**。

## 复用架构（核心）

把监听方"幅度表更新 + 频对决选"两段**纯算法**抽到新的小模块 `app_sweep_ident`（无状态、无硬件依赖），
监听方与偷看共用同一份门限，单一事实源：

```
APP/app_sweep_ident/app_sweep_ident.h/.c
  void    app_sweep_ident_update(uint16_t amp_table[], uint8_t idx, uint16_t amplitude);  // max-hold
  int32_t app_sweep_ident_select(const uint16_t amp_table[], uint16_t *f0, uint16_t *f1); // 0/-1/-2
```

- 三个策略宏随之迁入 `app_sweep_ident.c`：`SWEEP_AMP_STRENGTH_THRESHOLD_PERCENT(70)`、
  `SWEEP_MIN_VALID_FREQ_CNT(COUNT/2)`、`SWEEP_MIN_FREQ_GAP_DHZ(STEP*2)`。
- `app_scan_listen.c` 改为委托：`_update_amp_table`→`app_sweep_ident_update(s_ctx.amp_table,...)`；
  `_select_freq_pair`→`app_sweep_ident_select(s_ctx.amp_table,...)`。**行为完全不变**（门限/算法原样搬移）。
- 偷看（app_link）维护**自己的一份** `amp_table[COUNT]` + `start_tick`，调用同一组函数。
  会话计时语义与监听方一致（首次命中起算、3800ms），但**每窗都调 select 早触发**（见下）。

### 偷看判决 = 复用 select，仅调用时机不同

监听方等会话结束才决选（要凑齐 9 频选"最佳对"）；偷看只需回答"是否在扫频"，不需要最佳对，
故**每次偷看喂表后立即调 `app_sweep_ident_select`**，一旦返回 0（≥4 强频点 + 合法间距对）即触发回落。
会话超时（3800ms）在偷看里仅用于**清除陈旧累积**（到期未触发 → 清表 + 清 start_tick，防噪声长期累积误判）。
→ 判据与监听方逐字一致，只是更早调用；触发时刻约首个命中后 1700~2100ms（4~5 个干净窗）。

### 自流量屏蔽（喂表前过滤，非新判据）

DEMOD 态总线承载本机上行频对 BFSK（及中继的下级回复=下行频对）。喂表前跳过等于本机
`uplink()/downlink()` 锁定频对 f0/f1 的命中（`app_msg_freq_is_locked` 判锁定）。
- 防"自流量 2 频 + 噪声 2 频凑满 4 强"误触发。
- 真扫频用全 9 频，屏蔽本机 ≤4 频后仍剩 ≥5 频，≥4 强判决照常成立。

## 占空比（避免相位锁定漏检，沿用上一版已验证结论）

- **窗 W=200ms（N=200），周期 P=420ms**（200 开 / 220 关）。
- 不用 W=400/P=800：W=驻留 D=400 且 P 为 D 整数倍 → 相位恒定，约 41.5% 相位整轮漏检。
- W=200<D 且 P=420 与 D=400 错拍 → 相位遍历；盲区间 220ms<驻留 400ms → 每个驻留必被某窗覆盖，
  约半数窗干净落单驻留（满幅），max-hold 跨窗累积，一轮扫频（≈9 窗）稳拿 ≥4 强频。
- N=200 时各频点 Goertzel k=N·f/fs 为整数 → 纯音零泄漏，干净窗报本频满幅。
- 占空比≈48%。省电可增 P（勿取 400/800 整数倍）。

## 改动清单（按文件）

### 1. 新增 `APP/app_sweep_ident/app_sweep_ident.h/.c`（共享识别算法）
- `.h`：上述两个函数声明 + 简要 doc（门限来源、返回码语义）。include `app_msg_freq.h`（COUNT/STEP/START）。
- `.c`：从 `app_scan_listen.c` **原样搬移** `_update_amp_table` 函数体（改名为 `app_sweep_ident_update`，
  表由参数传入）与 `_select_freq_pair` 函数体（改名为 `app_sweep_ident_select`，读参数表）；
  迁入三个策略宏。f0/f1 按频率高低命名的约定原样保留。
- **Keil 工程**：`BFSK.uvprojx` APP 组（L1466 附近）插入
  `<File><FileName>app_sweep_ident.c</FileName><FileType>1</FileType><FilePath>..\..\APP\app_sweep_ident\app_sweep_ident.c</FilePath></File>`。

### 2. `APP/app_scan_listen/app_scan_listen.c` — 委托共享模块（行为不变）
- include 增 `app_sweep_ident.h`。
- 删 static `_update_amp_table`（L177）、`_select_freq_pair`（L218）及其前向声明、三个策略宏。
- L378 改 `app_sweep_ident_update(s_ctx.amp_table, idx, amplitude);`
- L440 改 `if (app_sweep_ident_select(s_ctx.amp_table, &f0_dhz, &f1_dhz) != 0)`。
- `s_ctx.amp_table` / `start_tick` / 会话计时 / `SWEEP_NOT_STARTED` 全部保留不动。

### 3. `APP/app_link/app_link.c` — 偷看主战场
- **include** 增 `bsw_freq_analyzer.h`、`app_sweep_ident.h`、`app_scan.h`（SWEEP_SESSION_TIMEOUT_MS）。
- **删 150s 超时**：宏 `APP_LINK_UPLINK_LOST_TIMEOUT_MS`（L35-40）；字段 `last_activity_tick`（L123）；
  `_run_process` 刷新块（L334-340）；`_detect_link_failure` 场景 A（L898-907）。**保留场景 C**（L889-896）。
  同步清理 L259/L334 等处提及"活动时间戳/静默超时"的注释。
- **新增宏**：`APP_LINK_PEEK_WINDOW_LEN (MCAL_SYS_CFG_ADC_WINDOW_1BIT_LEN)`(=200)、
  `APP_LINK_PEEK_PERIOD_MS (420U)`。能量门限复用 `BSW_FREQ_ANALYZER_ENERGY_THRESHOLD`（analyzer 内部已判）。
- **新增静态子状态** `s_peek`：
  `bool adc_on; uint32_t enable_tick; uint32_t last_cycle_tick; bool sweep_confirmed;`
  `uint16_t amp_table[APP_MSG_FREQ_COUNT]; uint32_t start_tick;`
  `uint16_t snapshot[APP_LINK_PEEK_WINDOW_LEN];`（200×2=400B 静态，避免占 Fsm 栈）。
- **新增 `_run_sweep_peek(uint32_t now_tick)`**：
  - 门禁 `app_node_fsm_has_uplink()`，否则 return（井上不碰 ADC）。仅在 DEMOD 相位被调用。
  - `!adc_on && (now-last_cycle_tick)>=P` → `bsw_adc_ringbuf_enable()`、`adc_on=true`、`enable_tick=now`。
  - `adc_on && (now-enable_tick)>=W` → `snapshot_n(snapshot,W)` + `analyze_n(snapshot,W,&r)` +
    `bsw_adc_ringbuf_disable()`、`adc_on=false`、`last_cycle_tick=enable_tick`（周期从开窗起算，稳定 P）。
  - 若 `r==OK`：`idx=app_msg_freq_to_index(r.freq_dhz)`；有效且**非本机锁定频对** →
    `app_sweep_ident_update(s_peek.amp_table, idx, r.amplitude)`；`start_tick==0` 则 `=now`。
  - **每窗判决**：`app_sweep_ident_select(s_peek.amp_table,&f0,&f1)==0` → `sweep_confirmed=true`；
    否则若 `start_tick!=0 && (now-start_tick)>=SWEEP_SESSION_TIMEOUT_MS` → 清表 + `start_tick=0`（清陈旧）。
- **`_run_demod`**（L217，已带 now_tick）：`app_msg_receive_run` 之后、仍处 DEMOD 时调 `_run_sweep_peek(now_tick)`。
- **`_set_phase`**（L159）：离开 DEMOD（新相位!=DEMOD）时若 `s_peek.adc_on` → `bsw_adc_ringbuf_disable()` +
  `adc_on=false`。保证 LBT/TX_GUARD 自行 enable 不冲突；`last_cycle_tick` 不清（回 DEMOD 续跑）。
- **`app_link_enter`**（L673）：复位 s_peek 全部字段（adc_on=false、last_cycle_tick=now、清表、start_tick=0、
  sweep_confirmed=false）。
- **`_detect_link_failure`**（L881）：井上门禁保留 → 场景 C 保留 →
  `if (s_peek.sweep_confirmed){ s_peek.sweep_confirmed=false; return LINK_EVENT_NEED_LISTEN; }` → NONE。
  （sweep_confirmed 由 DEMOD 偷看置位，本函数每 tick 末尾消费，触发即走现有回落链路。）

### 4. 不改的文件
`bsw_freq_analyzer.h/.c`（**不加 second_energy**）、`app_link.h`、`app_node_fsm.c/.h`、
`app_freq_detector.c`（LINKED 门禁不变，偷看自行快照+分析，不经过它）、`app_remote_cmd.c`、`mcal_syscfg.h`。

## 参数初值

| 参数 | 初值 | 说明 |
|---|---|---|
| 窗 W (N) | 200 | 5Hz 分辨率够分 10Hz 栅格；W<D 保证可干净落驻留 |
| 周期 P | 420ms | 与 D=400 错拍→漏检≈0；占空比≈48%；勿取 400/800 整数倍 |
| 强频点数 | ≥4（COUNT/2，复用） | 与监听方同源 |
| 强度门限 | ≥70%max（复用） | 与监听方同源 |
| 频对间隔 | ≥20Hz（复用） | 与监听方同源 |
| 会话清陈旧 | 3800ms（SWEEP_SESSION_TIMEOUT_MS，复用） | 到期未触发清表 |
| 能量门限 | 5000（analyzer 内部，复用） | 不改 |

## 风险与降级

- **噪声误判**：复用判据仅相对 70% 门限，平坦强噪声理论上可凑 ≥4 强。但：
  (a) analyzer 绝对能量门限 5000 兜底；(b) 偷看 N=200 窗的噪声 Goertzel 功率∝N，比监听方 N=400 窗
  更难过门限（噪声鲁棒性不劣于现有监听）；(c) 自流量屏蔽去掉 2~4 个本机 bin；
  (d) 3800ms 清陈旧限制累积时长；(e) 粗触发后 SCAN_LISTEN 完整会话 + 三次握手再裁定，
  无真扫频则握手失败回 SWEEP（与现有建联期噪声行为一致）。**本期不新增绝对幅度下限/新判据**。
- **晚触发 / 错过本轮**：触发约首个命中后 1700~2100ms，通常剩 ≥4 驻留供 SCAN_LISTEN 判决；
  若错过本轮握手，上级心跳/查询会再发 CONTROL_SCAN，下一轮恢复。接受此降级。
- **上级彻底死亡不再扫频**：偷看不到扫频 → 留在 LINKED（用户已接受移除超时的语义）。
- **功耗**：≈48% ADC 占空比；可选增强（本期不做）常态低占空比、捕获 1 个非本机纯音即切高占空比。

## 验证

1. **编译**（Keil ARMCC 5.06）：
   `Start-Process D:\Keil5\UV4\UV4.exe -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru`，
   要求 ExitCode=0 且 0 Error 0 Warning。重点：新模块入工程、scan_listen 委托后无残留旧函数、app_link 无 include 环。
2. **静态核对**（grep）：
   - `last_activity_tick / APP_LINK_UPLINK_LOST_TIMEOUT_MS` 在 APP 零残留；
   - `_update_amp_table / _select_freq_pair / SWEEP_AMP_STRENGTH_THRESHOLD_PERCENT` 等仅存于 app_sweep_ident（scan_listen 已委托）；
   - `second_energy` 全仓零出现（确认未改 analyzer）；
   - app_link 内 `bsw_adc_ringbuf_enable` 调用点均配对 disable。
3. **硬件串口场景**（偷看加调试打印：命中频点/幅度表强频点数/触发时刻，调试宏门控）：
   - 正常 LINKED 长跑（无扫频）：强频点数恒 <4，无误回落（验噪声/邻链/自流量屏蔽）。
   - 上级下发 CONTROL_SCAN：偷看累积 ≥4 强→回落 SCAN_LISTEN→判决→1010→重 LINKED。
   - 邻链异频对 BFSK / 单频干扰：强频点 ≤2 / =1，不触发。
   - 井上节点：偷看禁用（has_uplink=false），噪声监测 `'n'` 正常。
   - 上行静默死亡：无回落（场景 A 已删），保持 LINKED 直到下一轮扫频。
   - 场景 C（频对未锁定/无上级地址）：仍立即回落。
   - 监听方回归：SCAN_LISTEN 建联全流程与改动前一致（委托不改行为）。

## 实施顺序

1. 新建 app_sweep_ident（搬移算法+宏）+ 入 Keil 工程 →
2. app_scan_listen 委托共享模块 →
3. app_link 删 150s 超时/last_activity →
4. app_link 加 s_peek + _run_sweep_peek + _set_phase 清理 + enter 复位 + _detect_link_failure 接 sweep_confirmed →
5. Keil 编译 0/0 + grep 核对 + 硬件场景验证。