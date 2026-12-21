# A-2 修复：调制器 SENDING 追平缺口压缩下一 bit 致丢 bit

## Summary（做什么 / 为什么）

**问题**：[bsw_bfsk_mod.c#L288-L289](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L288-L289)
推进下一 bit 时用 `bit_start_ms += bit_period_ms`（起点累加一个周期保持节拍）。
当本次推进因任务调度延迟而晚点（`now - bit_start ∈ [period, 2×period)`）时，
下一 bit 的**实际发送时刻是 now**，但其切换时刻仍按旧网格 `bit_start+2×period`，
故下一 bit 空中时长 = `2×period − d`（d 为延迟）。当 d∈(275,400)ms 时空中时长 <125ms，
低于接收端 push 门槛 `DEMOD_MIN_BIT_DURATION_MS=125ms` → 该 bit 不被 push → 丢 bit、帧错位、CRC 败。
这违背代码自述不变量"延迟时拉长帧而非丢 bit"（L272）。

**修复（一行核心改动 + 注释更正）**：推进时把起点**重锚为本次实际发送时刻 now**
（`bit_start_ms = now_tick`）而非累加旧网格。这样下一 bit 从实际发送起发满整个周期，
空中时长恒 ≥period，任何调度延迟都只拉长帧、绝不压缩下一 bit。
**正常节拍下行为完全不变**：Fsm tick=10ms 整除 period=200ms，正常推进恰在 elapsed=200 发生，
此时 `now == 旧起点+period`，`=now` 与 `+=period` 等价。差异仅在晚点推进时显现（即缺陷区间）。

**本轮不动**：2×period 重锚块（保留为极端延迟下的额外拉长策略）；WARMUP/COOLDOWN/stop；
接收端 125ms 门槛与机制 1/2；应用层 tx_done 预算。

## Current State Analysis（现状，本轮已重新读码确认）

### 调制器推进逻辑（bsw_bfsk_mod.c）
- [SENDING 分支#L267-L307](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L267-L307)：
  - L278-L281：`if (now-bit_start >= 2×period) bit_start = now;`（极端延迟重锚）。
  - L283-L286：`if (now-bit_start < period) return;`（当前 bit 未发满）。
  - **L288-L289：`bit_start += period; idx++;`（A-2 缺陷点：晚点推进时压缩下一 bit）**。
  - L297-L302：idx≥bit_count → COOLDOWN。
  - L305：`_send_current_bit()` 立即写下一 bit 频率（空中时长从本次 run 的 now 起算）。
- WARMUP→SENDING [L260-L263](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L260-L263)：
  首 bit `bit_start=now` 并立即发送（首 bit 起点本就是 now，无缺口）。
- `bit_period_ms` 由 init 注入（L146），= `MCAL_SYS_CFG_BIT_PERIOD_MS` = 200ms。
- PA_WARMUP_MS=10（L48）。

### 调用节拍（确认 d 的来源）
- [app_task.c#L95](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.c#L95)：Fsm 任务循环每 tick
  无条件调 `app_msg_send_run(now)` → [app_msg_send.c#L219](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.c#L219)
  → `bsw_bfsk_mod_run(now)`。tick = [APP_TASK_FSM_TICK_MS=10ms](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.h#L93)。
- `configUSE_TIME_SLICING` 默认 1（FreeRTOS.h L794，config 未覆盖）→ 同优先级三任务时间片轮转。
- 故 d（now−bit_start）反映 Fsm 任务调度抖动；正常按 10ms 步进。

### 接收端门槛（确认丢 bit 后果，A-1 修复后仍成立）
- [bsw_bfsk_demod.c#L53](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L53)
  `DEMOD_MIN_BIT_DURATION_MS=125ms`；机制 2（L270）/机制 1（L296）push 均需 elapsed≥125ms。
- 被压缩 bit（空中 <125ms）：接收端检测到切入该频 → 机制 2 push 前一 bit 并重锚窗口；
  该频仅持续 <125ms 即切走 → 机制 2 elapsed<125 **不 push**；机制 1 需 200ms 窗口亦不达 → 该 bit 永久丢失。
- A-1 修复只改 UNKNOWN 处理，未动 125ms 门槛，故 A-2 后果不变。

## Root Cause（机理 + 算例，已复核）

设 period=200ms，当前 bit 起点 T0，实际发送在 T0。Fsm 饥饿致下次 run 在 now=T0+d。
- d∈[200,400)：重锚不触发（d<400）；d≥200 → 推进。旧代码 `bit_start=T0+200`，idx++，
  下一 bit 在 now=T0+d 实际发送，切换时刻 = bit_start+200 = T0+400。
  **下一 bit 空中 = (T0+400)−(T0+d) = 400−d**。
  - d∈[200,275]：空中∈[125,200] → ≥125 → 接收端 push，正常。
  - **d∈(275,400)：空中∈(0,125) → <125 → 接收端不 push → 丢 bit（缺陷区间）**。
- d≥400：重锚触发 bit_start=now，return（当前 bit 拉长），无压缩。
- 末 bit 同理：若最后一次推进晚点，末 bit 空中也被压缩 → 末 bit 丢失。

**触发条件评估（诚实结论）**：需 Fsm 任务 275–400ms 饥饿（约 28–40 个 tick 延迟）。
健壮性收尾后（DS18B20 非阻塞、I2C 100ms 超时）+ 时间片轮转，主要阻塞源已消除；
Flash 擦写 ~22–44ms CPU  stall、轮询串口日志 ~11ms/行，单 tick 通常 <100ms。
故正常运作下落入缺陷区间**概率很低**，但**代码缺口可由上述推导严格证明**，
且违背自述不变量，属真实潜在缺陷（非误报）。修复廉价、安全、正常零行为变化，值得收口。

## Proposed Changes（逐文件 what/why/how）

### bsw_bfsk_mod.c — SENDING 推进起点重锚为 now（L288-L289）+ 注释更正
将：
```c
            /* 当前 bit 已发满：推进到下一个 bit，起点累加一个周期保持节拍 */
            s_ctx.bit_start_ms += s_ctx.bit_period_ms;
```
改为：
```c
            /* 当前 bit 已发满：推进到下一个 bit。起点重锚为本次实际发送时刻 now，
             * 保证下一 bit 从实际发送起发满整个周期（空中时长恒 ≥period）：
             * 调度延迟晚点推进时只拉长帧，绝不压缩下一 bit 致接收端 (<125ms) 丢 bit。
             * 正常节拍下 10ms tick 整除 200ms，推进恰在 elapsed=period 发生，
             * now == 旧起点+period，与累加等价 → 正常零行为变化。 */
            s_ctx.bit_start_ms = now_tick;
```
更正 M1 注释（L269-L272）末句"改为起点累加一个周期…"为"改为推进时起点重锚为实际发送时刻、
索引递增 1：任何调度延迟都拉长帧而非丢 bit（不跳 bit、不压缩下一 bit）"。
更正重锚注释（L274-L277）：说明 2×period 重锚是极端延迟下"当前 bit 再延续一周期"的额外拉长策略；
并注记推进起点已重锚为 now，任何延迟均不压缩下一 bit（原"防连发追平压缩"由 =now 推进根本保证）。

## Assumptions & Decisions（假设与已定决策）

1. **=now 推进是满足不变量的充要做法**：下一 bit 实际发送在 now，要其空中 ≥period，
   其切换锚点必须 ≥now+period；令锚点=now 即切换于 now+period，空中恰 ≥period。
   `+=period` 在晚点时锚点 <now → 空中 <period，无法保证。故必须重锚为 now。
2. **正常零行为变化**：period=200ms 是 tick=10ms 整数倍，正常推进 elapsed 恰=200，
   now=旧起点+200，`=now`≡`+=period`。仅晚点（elapsed>200）时二者不同，而那正是缺陷区间。
3. **保留 2×period 重锚块**：=now 推进已根本消除压缩；重锚块在 d≥400 时让当前 bit 再延续一周期，
   是极端延迟下的额外拉长策略，无害且保持既有极端延迟行为，最小化改动故保留。
4. **不跳 bit**：idx 每次仅 +1（沿用 M1），任何延迟都不跳过 bit，只拉长帧。
5. **接收端无需改**：空中恒 ≥200ms≥125ms，机制 2 在每次切换必 push；机制 1 兜底长同频 run。
   帧时预算（LINK_MOD_TX_DONE_MAX_MS 等）含余量，拉长在预算内。
6. **末 bit 同样受保护**：末 bit 起点=now，COOLDOWN 在 ≥period 后进入，末 bit 空中 ≥period。

## Verification（验证）

1. **Keil 编译**（Start-Process -Wait 取 ExitCode）：期望 0 Error / 0 Warning。
2. **静态自检（grep）**：SENDING 推进为 `bit_start_ms = now_tick`，无 `+= s_ctx.bit_period_ms` 残留；
   2×period 重锚块、idx++、COOLDOWN 判据未改。
3. **逐路径逻辑复核**：
   - 正常（elapsed=200）：=now ≡ +=period，空中=200，接收端 push。行为不变。
   - 晚点 d∈(275,400)：下一 bit 起点=now，空中=200（而非 400−d<125）→ 接收端 push，**丢 bit 消除**。
   - 极端 d≥400：重锚+return 拉长当前 bit，随后推进空中 ≥200。
   - 末 bit：空中 ≥200 → 机制 1 push。
   - 不跳 bit：idx 每次 +1。
4. 本轮不做硬件在环；接收端及其余模块不动。

## 复确认结论（本轮重新读码）

A-2 **真实存在**（代码缺口可严格证明）：晚点推进 d∈(275,400)ms 时下一 bit 空中=400−d<125ms，
低于接收端 push 门槛 → 丢 bit，违背"拉长帧而非丢 bit"不变量。
触发需 275–400ms Fsm 饥饿，健壮性收尾+时间片轮转后概率很低，但属真实潜在缺陷。
修复（推进起点重锚为 now）正常零行为变化、任何延迟保证空中 ≥period，廉价且充分。

## 实施与验证结果（已闭环）

编辑均落地（bsw_bfsk_mod.c，接收端及其余模块未动）：
- SENDING 推进起点 `bit_start_ms += bit_period_ms` → `bit_start_ms = now_tick`（L294）。
- M1 注释（L269-L273）、2×period 重锚注释（L275-L278）更正为新语义。
- 2×period 重锚块（L279-L282）、<period 等待（L284-L286）、idx++/COOLDOWN 判据未改。

验证：
1. **Keil 编译 ExitCode=0，`0 Error(s), 0 Warning(s)`**（仅 bsw_bfsk_mod 增量重编+链接+hex，
   Code=61792 RO=2368 RW=348 ZI=23124）。
2. grep 核对：`bit_start_ms` 推进处为 `= now_tick`（L294），全文件无 `+= s_ctx.bit_period_ms` 残留；
   首 bit（L261）/重锚（L281）/等待判据（L284）保持不变。
3. 逐路径复核通过：正常 elapsed=200 时 =now≡+=period（零行为变化）；晚点 d∈(275,400) 下一 bit
   空中=200（而非 400−d<125）→ 丢 bit 消除；极端 d≥400 重锚拉长；末 bit 空中 ≥200；idx 每次 +1 不跳 bit。

A-2 已修复闭环。本轮仅处理 A-2；A-3/A-4/A-5 及 B 类项未动，留待后续。