# A-4 修复：握手成功→LINKED 漏休眠 DAC（调制器只唤醒不归还）

## Summary（做什么 / 为什么）

**问题**：调制器 [bsw_bfsk_mod.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c)
在 `send()` 内唤醒 DAC（L194 `bsw_dac_wave_sleep(false)`），但**正常发完（COOLDOWN→IDLE，L329-L334）
与 `stop()`（L349-L367）都只关功放、不休眠 DAC**。DAC 休眠的唯一业务点是
[app_link.c#L703](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L703)
（LINKED 内一帧发完收尾）。而**握手成功出口不经过该点**：

- 扫频方成功出口 [app_scan.c#L518-L522](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L518-L522)：
  仅 `app_msg_receive_stop()` + 上报 LINKED。此前 ASK_FREQ_PAIR 经调制器发出 → DAC 处于唤醒态。
- 监听方成功出口 [app_scan_listen.c#L731-L733](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L731-L733)：
  tx_done → 上报 LINKED。此前 FREQ_PAIR 经调制器发出 → DAC 处于唤醒态。
- FSM [_state_transition#L113-L150](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L113-L150)
  无退出钩子；`app_scan_stop()` 仅在失败放弃 `_abandon_scan`（app_scan.c:319）调用，
  `app_scan_listen_stop()` 全工程无调用点。
- [app_link_enter#L855-L958](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L855-L958)
  不休眠 DAC；仅当有暂存告警帧进 MOD 相位、发完走到 :703 才休眠。

**后果**：握手成功后无后续 TX 的节点，DAC+TIM4+DMA 持续空转输出末位频率（PA 已关，无总线信号，
纯耗电），直到下一次业务发射：
- **监听方（所有角色）**：建链后通常无 pending 帧 → 进 DEMOD 空闲监听，DAC 长期空转
  （井下端点仅在被查询/心跳时才发，间隔可达分钟级）。
- **井上扫频方**：`downstream_relinked` 告警仅中继发送（app_link.c:905 要求 `is_relay()`），
  井上非中继 → 无 TX → DAC **无限期**空转（井上仅上位机命令才发）。
- 中继扫频方：经恢复告警 TX 后在 :703 休眠（延迟覆盖，非立即）。

**不对称佐证**：所有失败/收尾路径都休眠 DAC（app_scan_stop:170、_enter_wait_reply:233、
扫频点发完:215、_reset_to_sweep:339、_run_self_reply 发完 1010:610），唯独成功路径遗漏。

**修复（根因层，仅改 bsw_bfsk_mod.c）**：让调制器完整持有 DAC 生命周期——
`send()` 唤醒（已有），**发完/停止/启动失败即归还休眠**：
1. COOLDOWN→IDLE：关 PA 后 `bsw_dac_wave_sleep(true)`；
2. `stop()`：关 PA 后 `bsw_dac_wave_sleep(true)`；
3. `_enter_warmup()` PA 失败 abort：撤销 send() 已做的唤醒（否则硬件失败重试期 DAC 空转）。

APP 层零改动：两条握手成功出口在上报 LINKED 前调制器必已回 IDLE（tx_done 判据 / ASK 早已发完），
DAC 届时已休眠；app_link.c:703 保留（幂等，见下）。

## Current State Analysis（现状，本轮已重新读码确认）

### DAC 休眠语义
- [bsw_dac_wave.c#L98-L114](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_dac_wave/bsw_dac_wave.c#L98-L114)：
  `sleep(true)` 清 `s_awake` + `mcal_dac_sine_stop()`；`sleep(false)` 置 awake + `_apply(活动槽)`。
- [mcal_dac.c#L191-L205](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_dac/mcal_dac.c#L191-L205)：
  `sine_stop` 停 TIM4 + DAC DMA，**`!s_running` 时直接返回 OK（幂等）**→ 重复休眠安全。
- 不休眠则 TIM4+DMA+DAC 持续搬运正弦表 → 持续功耗（PA 关断后无射频输出，纯浪费）。

### 调制器 DAC 生命周期现状（bsw_bfsk_mod.c）
- `send()` L190-L199：先 `sleep(false)` 唤醒（注释自述"收发链路在用完后会把 DAC 休眠"），
  唤醒失败 abort 回 IDLE。**但"用完后休眠"在调制器内并不存在**：
- COOLDOWN→IDLE L329-L334：仅 `bsw_power_ctrl_off(POWER_CH_PA)` + 清状态。
- `stop()` L349-L367：仅关 PA + 清状态。
- `_enter_warmup()` PA 失败 L216-L225：清状态回 IDLE 返回 ERR_HW，**send() 已唤醒的 DAC 未归还**。
  调用方 [app_msg_send.c#L205-L208](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.c#L205-L208)
  仅保留暂存重试，不调 stop()。

### 握手成功路径 DAC 状态追踪
- 扫频方：SWEEP 直接 DAC（自管 wake/sleep）→ WAIT_1010 收（DAC 已眠）→
  ASK 经调制器（**唤醒**）→ 调制器发完只关 PA（**仍醒**）→ 收 FREQ_PAIR →
  link_ready → 成功出口只停解调 → LINKED（**DAC 醒**）。
- 监听方：1010 直接 DAC（自管，发完 :610 休眠）→ 收 ASK → FREQ_PAIR 经调制器
  try_start（**唤醒**）→ tx_done=调制器 IDLE+无 pending（此时**仍醒**）→ LINKED（**DAC 醒**）。
- LINKED 进场：无 pending → DEMOD（ADC/TIM1 收，不需要 DAC）→ DAC 醒着空转；
  有 pending 告警 → MOD → send() 再唤醒（幂等）→ 发完 :703 休眠。

### stop() 全部调用点（加休眠的安全性核对）
1. [app_scan.c#L123](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L123)
   `_start_sweep_session` 开头防御性停调制器 → 同函数 L151 显式 `sleep(false)` 唤醒扫频，**顺序安全**。
2. [app_scan_listen.c#L742](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L742)
   兜底超时清理 → 随后 `_reset_to_sweep`（:339 本就休眠），一致。
3. [app_link.c#L656](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L656)
   强制停发分支 → fall-through 到 :703 休眠，一致。

### 直接 DAC 用户不受影响
- 扫频 SWEEP（app_scan.c:151/208/215）与监听 1010（app_scan_listen.c:563/610/628）
  均**不经调制器**，自管 wake/sleep；这些相位内调制器恒 IDLE，run() IDLE 分支无操作，
  半双工编排保证两者不与调制器活动重叠 → 调制器收尾休眠不会误伤直接输出。

## Root Cause（机理）

调制器 DAC 生命周期**只有一半**：send() 唤醒，但没有任何归还点。
工程约定"DAC 仅发射时唤醒、发完即休眠"（app_link.c:699-702 注释）目前仅靠
app_link 业务 TX 收尾（:703）单点兑现；握手路径（ASK/FREQ_PAIR 经调制器发出后
直接上报 LINKED）绕过了该单点，FSM 又无退出钩子兜底 → 成功建链反而比失败路径
（失败都调 stop/reset 休眠）多耗一份 DAC/TIM4/DMA 空转功耗，且井上/监听方可持续整个空闲监听期。

## Proposed Changes（逐文件 what/why/how）

### bsw_bfsk_mod.c — 三处补休眠 + 头注释同步（唯一改动文件）

**改动 1：COOLDOWN→IDLE（L329-L334）**，关 PA 后补：
```c
            /* 冷却完成，关闭功放，回到空闲状态 */
            bsw_power_ctrl_off(POWER_CH_PA);
            /* A-4：发完即归还 DAC（与 send() 的唤醒配对）。冷却期内 DAC 保持末位
             * 频率供接收端凑满末 bit 完整周期，冷却结束方可休眠；否则握手成功
             * 出口（不经 app_link 业务收尾）会让 DAC/TIM4/DMA 长期空转耗电。 */
            (void)bsw_dac_wave_sleep(true);
            s_ctx.state = BSW_BFSK_MOD_IDLE;
```

**改动 2：stop()（L357 关 PA 后）**，补：
```c
    bsw_power_ctrl_off(POWER_CH_PA);
    /* A-4：立即停止同样归还 DAC（send() 唤醒的载波不再需要）。幂等：
     * 已休眠/未运行时 sine_stop 直接返回 OK。调用方后续如需直接 DAC 输出
     * （扫频 _start_sweep_session）会自行 sleep(false) 唤醒，顺序安全。 */
    (void)bsw_dac_wave_sleep(true);
```

**改动 3：_enter_warmup() PA 失败 abort（L218-L224）**，清状态前补：
```c
        /* 功放控制失败：放弃本次发送，清状态回 IDLE 并如实上报 ERR_HW。
         * A-4：撤销 send() 已做的 DAC 唤醒，避免硬件失败重试期 DAC 空转；
         * 重试再经 send() 重新唤醒，功能无损。 */
        bsw_log("[MOD] PA on fail, tx abort\r\n");
        (void)bsw_dac_wave_sleep(true);
```

**改动 4：文件头状态机注释同步**（L24-L25 附近）：
- `COOLDOWN → 冷却完成 → IDLE（关闭功放）` → `（关闭功放、休眠 DAC）`
- `任何状态 → 调用 stop() → IDLE（立即停止，关闭功放）` → `（立即停止，关闭功放、休眠 DAC）`

### 不动的部分
- app_link.c:703 保留：`sine_stop` 幂等，重复休眠无副作用；其注释语义仍成立。
- 两条握手成功出口、app_link_enter、FSM：不加任何代码（调制器收尾已覆盖）。
- 冷却时长/PA 时序、send() 唤醒逻辑、扫频/1010 直接 DAC 路径：全部不动。

## Assumptions & Decisions（假设与已定决策）

1. **修复位置选调制器层而非 APP 层**：根因是调制器"只唤醒不归还"。在 COOLDOWN→IDLE/stop
   补休眠使模块自洽（唤醒-归还配对），一处覆盖所有现有及未来 TX 路径；
   若在 app_link_enter 或两条成功出口补，需改 2-3 处且仍漏 PA 失败 abort，属治标。
2. **冷却语义不变**：休眠发生在冷却期满、PA 关断之后；冷却期内 DAC 仍保持末位频率，
   接收端凑满末 bit 完整周期的设计（A-1/A-2 相关）不受影响。
3. **幂等安全**：`mcal_dac_sine_stop` 对 `!s_running` 返回 OK；`sleep(true)` 重复调用、
   从未唤醒时调用均安全。app_link.c:703 与调制器收尾的双重休眠无冲突。
4. **stop() 三调用点逐一核对安全**（见现状分析）：扫频入口随后显式唤醒；另两处本就接休眠。
5. **直接 DAC 用户（扫频/1010）与调制器活动无重叠**（半双工编排 + 调制器 IDLE 无操作），
   收尾休眠不会掐断合法直接输出。
6. **LINKED 空闲期不需要 DAC**：DEMOD/LBT/偷看均 ADC/TIM1 侧；任何 TX 都经 send() 重新唤醒。
7. **PA 失败 abort 补休眠属同一不变量**（谁唤醒谁归还），1 行、重试经 send() 再唤醒，功能无损；
   同时消除 A-5 场景（app_scan 兜底超时不清理）下 PA 失败残留的 DAC 空转。

## Verification（验证）

1. **Keil 编译**（Start-Process -Wait 取 ExitCode）：期望 0 Error / 0 Warning。
2. **静态自检（grep）**：bsw_bfsk_mod.c 内 `bsw_dac_wave_sleep(true)` 恰 3 处
   （COOLDOWN 收尾 / stop / PA 失败 abort），`sleep(false)` 仍仅 send() 1 处；
   APP 层文件无改动。
3. **逐路径逻辑复核**：
   - 扫频成功：ASK 发完（冷却期满）→ DAC 眠 → 收 FREQ_PAIR → LINKED 时已眠。✓
   - 监听成功：FREQ_PAIR 发完 → tx_done 成立时 DAC 已眠 → LINKED。✓
   - 中继恢复告警：LINKED 进 MOD → send() 唤醒 → 发完调制器休眠 + :703 再眠（幂等）。✓
   - 井上业务 TX：同上，发完即眠。✓
   - 失败路径：_abandon_scan→app_scan_stop（眠）、_reset_to_sweep（眠）、
     app_link 强制 stop（眠）+ :703（幂等）。行为不变或更一致。✓
   - 扫频会话入口：stop()（眠）→ L151 sleep(false)（醒）→ 扫频正常。✓
   - 1010/扫频直接 DAC：调制器 IDLE 不介入，自管 wake/sleep 不变。✓
   - PA 失败：abort 归还 DAC → 重试 send() 再唤醒；兜底超时路径不再残留空转。✓
   - 冷却期接收端：DAC 保持末位频率至冷却期满，末 bit 完整周期不受影响。✓
4. 本轮不做硬件在环；APP 层及其余模块不动。

## 复确认结论（本轮重新读码）

A-4 **真实存在**：调制器 send() 唤醒 DAC 但 COOLDOWN→IDLE/stop 均不归还；
扫频成功出口（app_scan.c:518-522）、监听成功出口（app_scan_listen.c:731-733）、
FSM 转移（无退出钩子）、app_link_enter 四处均无休眠；唯一业务休眠点 app_link.c:703
只覆盖 LINKED 内有 TX 的会话。监听方（所有角色）与井上扫频方建链成功后 DAC/TIM4/DMA
长期空转（井上可达无限期），失败路径反而都休眠——不对称确证遗漏。
修复选调制器层补全生命周期（3 处 sleep(true)），APP 层零改动，幂等安全，逐路径核对无误伤。

## 实施与验证结果（已闭环）

编辑均落地（仅 bsw_bfsk_mod.c，APP 层及其余模块未动）：
- COOLDOWN→IDLE：关 PA（L333）后补 `bsw_dac_wave_sleep(true)`（L337），再清状态回 IDLE。
- `stop()`：关 PA（L364）后补 `bsw_dac_wave_sleep(true)`（L368）。
- `_enter_warmup()` PA 失败 abort：补 `bsw_dac_wave_sleep(true)`（L222）撤销 send() 的唤醒。
- 文件头状态机注释（L24-L25）同步为"关闭功放、休眠 DAC"。

验证：
1. **Keil 编译 ExitCode=0，`0 Error(s), 0 Warning(s)`**（仅 bsw_bfsk_mod 增量重编+链接+hex，
   Code=61840 RO=2368 RW=348 ZI=23124）。
2. grep 核对：`sleep(true)` 恰 3 处（L222/L337/L368），`sleep(false)` 仍仅 send() L194 一处；
   两处 `bsw_power_ctrl_off` 后均紧跟休眠；APP 层文件零改动。
3. 逐路径复核通过：
   - 扫频成功：ASK 发完冷却期满 → DAC 眠 → 收 FREQ_PAIR → LINKED 时已眠（漏休眠消除）。
   - 监听成功：tx_done=调制器 IDLE，进 IDLE 即已眠 → LINKED 时已眠（漏休眠消除）。
   - 井上/中继业务 TX 与恢复告警：send() 唤醒 → 发完调制器休眠，app_link:703 再眠幂等
     （mcal_dac_sine_stop 对 !s_running 返回 OK）。
   - 失败路径（_abandon_scan/_reset_to_sweep/强制 stop）：行为不变或更一致。
   - 扫频会话入口：stop()（眠）→ app_scan.c:151 sleep(false)（醒），顺序安全，扫频正常。
   - 1010/扫频直接 DAC：调制器恒 IDLE 不介入，自管 wake/sleep 不变。
   - PA 失败 abort：DAC 归还，重试经 send() 再唤醒，功能无损。
   - 冷却期接收端：休眠在冷却期满判据之后，DAC 保持末位频率至冷却结束，
     末 bit 完整周期（A-1/A-2 相关设计）不受影响。
   - LINKED 空闲 DEMOD/LBT/偷看：均 ADC/TIM1 侧，不需要 DAC。

A-4 已修复闭环。本轮仅处理 A-4；A-5、ECC/NMI 及 B 类项未动，留待后续。