# A-5 修复：扫频方 ASK 发完兜底超时分支缺调制器清理（总线不释放 / 陈旧帧残留）

## Summary（做什么 / 为什么）

**问题**：扫频方 [app_scan.c#L469-L479](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L469-L479)
`_run_send_ask_freq_pair()` 子阶段 2 的兜底出口，`expired && !tx_done`（到期仍未发完）时
**直接 `_arm_rx()` 开解调并转 WAIT_ASK_FREQ_PAIR，既不停调制器也不清暂存**：

```c
bool tx_done = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE) && !app_msg_send_has_pending();
bool expired = ((int32_t)(now_tick - s_ctx.tx_done_deadline) >= 0);
if (tx_done || expired)
{
    _arm_rx(now_tick, true);
    s_ctx.scan_phase = SCAN_PHASE_WAIT_ASK_FREQ_PAIR;
}
```

两条具体后果链（按到期时调制器状态分）：

1. **调制器仍忙（WARMUP/SENDING/COOLDOWN）**：`_arm_rx()` →
   [app_msg_receive_start#L43-L50](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_receive/app_msg_receive.c#L43-L50)
   半双工守卫拒启（"start reject: mod busy"）→ 解调器根本没启动 → 整个收包窗口（13s）耳聋。
   窗口超时走 [_small_loop_failed#L272](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L272)
   → [_enter_wait_reply#L231-L248](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L231-L248)
   **不停调制器**；下一轮握手 [_send_ask_freq_pair#L352](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L352)
   `try_start()` 因调制器仍忙再次失败 → 同样耳聋循环，直至小循环用尽
   [_abandon_scan#L297-L323](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L297-L323)
   （亦不停调制器）→ GIVEUP 回 LINKED 时调制器仍忙、PA 可能仍开 → app_link 收发全堵。
   总线被故障调制器长期占用，且后续所有重试都在脏状态上叠加。

2. **调制器 IDLE 但 ASK 仍暂存**（`try_start()` 启动失败：PA/DAC 硬件故障、频点装载失败等，
   见 [app_msg_send.c#L174-L213](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.c#L174-L213)，
   失败保留暂存）：`_arm_rx()` 守卫通过、解调可启，但**陈旧 ASK_FREQ_PAIR 滞留暂存缓冲**。
   重开握手路径会被 `app_msg_send_ack()` 覆盖（无害）；然而一旦本轮收到迟到 FREQ_PAIR 建链成功、
   或小循环用尽 GIVEUP 回 LINKED，[app_link_enter#L947-L950](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L947-L950)
   见 pending 即进 MOD 相位把**陈旧握手帧当业务帧发出**（占用总线约 10~13s，向刚建链的对端
   广播一帧无意义 ASK）。

**不对称佐证**：同工程两处同范式兜底都做了清理——
- 业务侧 [app_link._run_mod#L653-L663](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L653-L663)：
  到期未回 IDLE → `bsw_bfsk_mod_stop()` + 日志；仍有暂存 → `app_msg_send_flush()`。
- 监听侧 [app_scan_listen._run_send_freq_pair#L740-L745](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L740-L745)：
  到期 → `stop()` + `flush()` + `_reset_to_sweep()`。
唯独扫频方这一处兜底"裸奔"。

**修复（仅改 app_scan.c 一处分支）**：在 `if (tx_done || expired)` 块内、`_arm_rx()` 之前，
对 `!tx_done`（即 expired 且未发完）补 `bsw_bfsk_mod_stop()` + `app_msg_send_flush()` + 诊断日志，
随后照旧 `_arm_rx()` 转 WAIT_ASK_FREQ_PAIR。**保留原语义**：扫频方此处不谎报 LINKED，
只是开一个收包窗口给对端回复机会，`peer_reply_deadline` 超时仍是诚实出口（回 WAIT_1010 / GIVEUP），
与监听侧"整体放弃"语义不同、无需照搬 `_reset_to_sweep`。

## Current State Analysis（现状，本轮已重新读码确认）

### 兜底分支现文（app_scan.c L460-L480）
子阶段 2 先校验下行频对仍锁定（L461，否则 `_abandon_scan`），再算 `tx_done`/`expired`，
`tx_done || expired` 即 `_arm_rx(now_tick, true)` + 转 WAIT_ASK_FREQ_PAIR。
`expired && !tx_done` 无任何调制器/暂存清理。

### _arm_rx 与半双工守卫
- [_arm_rx#L365-L390](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L365-L390)：
  频对锁定则 `app_msg_receive_start(...)`，`reset_deadline=true` 重开 13s 收包窗口。
- [app_msg_receive_start#L43-L50](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_receive/app_msg_receive.c#L43-L50)：
  `bsw_bfsk_mod_get_state() != IDLE` → 限频日志后 **return，不启动解调**。
  故调制器忙时 `_arm_rx` 静默失败，相位却已转 WAIT_ASK_FREQ_PAIR → 耳聋窗口。

### 下游失败出口均不清调制器
- [_enter_wait_reply#L231-L248](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L231-L248)：
  DAC 眠 / PA 关 / ADC 开 / 子阶段与计时复位，**无 mod stop、无 flush**。
- [_abandon_scan#L297-L323](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L297-L323)：
  作废下行频对 / 恢复方向 / `app_msg_receive_stop()` / `app_scan_stop()`（DAC/PA/ADC/TIM1），
  **无 mod stop、无 flush**。
- 故一旦兜底分支留下忙调制器或暂存帧，后续小循环 / GIVEUP / LINKED 全部继承脏状态。

### 暂存帧泄漏点
[app_link_enter#L945-L955](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L945-L955)：
`has_pending()` → 进 MOD 相位发出（M4 设计本意是发暂存告警/残留业务帧）。
陈旧 ASK_FREQ_PAIR 若滞留到此即被当业务帧广播。

### try_start 失败模式（产生"IDLE + 暂存"）
[app_msg_send_try_start#L174-L213](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.c#L174-L213)：
未初始化 / 无暂存 / 调制器忙 / `msg_send_load_freq()` 失败 / `bsw_bfsk_mod_send()` 返回非 OK
→ 一律 return false 且**保留暂存**。其中硬件失败（DAC 唤醒 / PA 开启）后调制器回 IDLE，
正是"IDLE + 暂存"组合。`flush()`（[L232-L241](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.c#L232-L241)）清暂存。

### 兜底时限覆盖合法发送（不会误杀正常帧）
- `SCAN_TX_ASK_FREQ_PAIR_DONE_MAX_MS = SCAN_HANDSHAKE_FRAME_MS = 13000ms`
  （[app_scan.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.h)，最坏 64bit×200ms=12800 向上取整整秒）。
- 调制器合法全程：WARMUP 10ms（[bsw_bfsk_mod.c#L48](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L48)）
  + SENDING 64×200=12800ms + COOLDOWN 60ms（[mcal_syscfg.h#L54](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_syscfg/mcal_syscfg.h#L54)，BIT/4+10）
  = **12870ms < 13000ms**，余量 130ms（> 10ms run 节拍量化误差）。
- 调制器周期任务已接线：[app_task.c#L95](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.c#L95)
  每 tick `app_msg_send_run(now)` → 正常发送必在到期前完成，`expired && !tx_done` 只在异常时触发。
  （极端任务饥饿下 M1 重锚会拉长帧，可能到期仍在 SENDING——此时强制 stop 与 app_link 兜底同取舍。）

### stop() 现状（A-4 已修，幂等安全）
[bsw_bfsk_mod_stop#L356-L378](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L356-L378)：
关 PA + `bsw_dac_wave_sleep(true)`（幂等）+ 清状态回 IDLE，任意状态可调、恒返回 OK。
调用后 DAC 休眠；下一次 `mod_send()` 内部自行唤醒（[L194](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L194)），
扫频会话入口亦显式唤醒（app_scan.c:151）→ 无"停后缺唤醒"路径。

## Root Cause（机理）

兜底超时分支只做了"相位推进 + 开解调"，漏了"把发射侧恢复到干净 IDLE"这一前置条件：
- 调制器忙时，半双工守卫使 `_arm_rx` 静默拒启，相位却已前进 → 收包窗口名存实亡（耳聋），
  且脏状态被下游所有出口继承，重试在脏状态上叠加直至 GIVEUP 后仍堵死 app_link。
- 调制器 IDLE 但暂存未清时，陈旧握手帧随后续 LINKED 进场被 app_link 当业务帧误发。
同工程 app_link / app_scan_listen 的同范式兜底均以 stop+flush 收尾，本处遗漏破坏了一致性。

## Proposed Changes（逐文件 what/why/how）

### app_scan.c — 兜底分支补清理（唯一改动文件、唯一改动点）

`_run_send_ask_freq_pair()` 子阶段 2（L474-L478），在 `_arm_rx()` 前插入：

```c
    if (tx_done || expired)
    {
        /* A-5：兜底到期仍未发完（!tx_done 即 expired 且调制器忙或 ASK 仍暂存）：
         * 先强制停调制器（关 PA 释放总线、回 IDLE 使解调守卫放行）+ 丢弃暂存 ASK
         * （防陈旧握手帧随后续 LINKED 进场被 app_link_enter 当业务帧误发），
         * 再开解调。与 app_link._run_mod / app_scan_listen 兜底同范式。
         * 正常 tx_done 路径调制器已 IDLE 且无暂存，不进此分支、零行为变化。 */
        if (!tx_done)
        {
            (void)bsw_bfsk_mod_stop();
            app_msg_send_flush();
            bsw_log("[SCAN] ASK tx done timeout, mod forced stop + pending flushed\r\n");
        }
        _arm_rx(now_tick, true);
        s_ctx.scan_phase = SCAN_PHASE_WAIT_ASK_FREQ_PAIR;
    }
```

说明：块入口条件为 `tx_done || expired`，故块内 `!tx_done` 等价于 `expired && !tx_done`，
无需重复判 expired。`bsw_bfsk_mod.h` / `app_msg_send.h` / `bsw_log.h` 均已 include（文件头现有）。

### 不动的部分
- 相位推进与 `_arm_rx(now_tick, true)` 收包窗口语义不变（仍给对端回复机会，peer_reply 超时诚实出口）。
- `_enter_wait_reply` / `_abandon_scan` / `_small_loop_failed`：兜底分支已恢复干净 IDLE+无暂存，
  下游无需再补清理（最小改动）。
- 监听侧 / app_link / 调制器 / 时序宏：全部不动。

## Assumptions & Decisions（假设与已定决策）

1. **保留"开收包窗口"而非照搬监听侧整体放弃**：扫频方此处不声称建链，只开 RX 等 FREQ_PAIR；
   若 ASK 实际已发出但发完判据异常，对端回复仍可被接收建链。peer_reply 超时回 WAIT_1010 是
   既有设计的诚实出口（app_scan.c:350-351 注释自述），无需改为 _reset_to_sweep 式放弃。
2. **stop() 幂等且 A-4 后已含 DAC 休眠**：IDLE 态调用无副作用；忙态调用关 PA+眠 DAC+回 IDLE，
   恰好解除守卫拒启与总线占用。后续任何 TX 经 mod_send() 自唤醒，无缺唤醒路径。
3. **flush() 只清暂存、不影响调制器内部已拷贝的在途帧**：在途帧由 stop() 掐断；
   二者组合覆盖"忙"与"IDLE+暂存"两种脏状态。
4. **不误杀合法发送**：13000ms 兜底 > 合法全程 12870ms（余量 130ms），正常 tx_done 先于 expired；
   极端饥饿拉长帧时强制 stop 与 app_link 兜底同取舍（对端 CRC 错丢帧，收包窗口超时重试）。
5. **!tx_done 分支内聚**：正常路径（tx_done）调制器已 IDLE 且无暂存，不进清理分支，零行为变化。
6. **单线程 FSM 任务**：L461 频对校验与 _arm_rx 之间无抢占，清理+开解调原子完成。

## Verification（验证）

1. **Keil 编译**（Start-Process -Wait 取 ExitCode）：期望 0 Error / 0 Warning。
2. **静态自检（grep）**：app_scan.c 兜底分支出现 `bsw_bfsk_mod_stop()` + `app_msg_send_flush()`
   各一处（位于 `if (!tx_done)` 内、`_arm_rx` 前）；其余文件零改动。
3. **逐路径逻辑复核**：
   - 正常发完（tx_done，未到期）：不进清理分支，_arm_rx 开解调收 FREQ_PAIR，行为不变。✓
   - 到期 + 调制器忙：stop 关 PA/眠 DAC/回 IDLE → flush 清暂存 → 守卫放行 → 解调真正启动，
     总线释放；peer_reply 超时 → _small_loop_failed 在干净 IDLE 上重开握手。✓
   - 到期 + IDLE + 暂存（try_start 失败）：stop 幂等 → flush 清陈旧 ASK → 解调启动；
     后续 LINKED 进场 has_pending=false → 进 DEMOD，不再误发陈旧帧。✓
   - 到期 + 频对已作废：L461 先拦截走 _abandon_scan，不到本分支（不变）。✓
   - 重开握手：_send_ask_freq_pair → ack 覆盖 + try_start（调制器已 IDLE）→ 正常发送。✓
   - GIVEUP：_abandon_scan 时调制器已 IDLE、无暂存 → app_link_enter 进 DEMOD 正常监听。✓
   - DAC 生命周期：stop 眠 DAC → 下次 mod_send 自唤醒 / 扫频入口显式唤醒，无空转、无缺唤醒。✓
4. 本轮不做硬件在环；仅 app_scan.c 一处分支改动。

## 复确认结论（本轮重新读码）

A-5 **真实存在**：app_scan.c:474-478 兜底出口 `expired && !tx_done` 无 stop/flush。
调制器忙时半双工守卫（app_msg_receive.c:43-50）使 _arm_rx 静默拒启 → 13s 耳聋，
且 _enter_wait_reply / _abandon_scan 均不清调制器 → 脏状态级联至 GIVEUP 后仍堵死 app_link、
PA 可能长期占用总线；调制器 IDLE 但 try_start 失败保留暂存时，陈旧 ASK 经 app_link_enter:947-950
在 LINKED 进场被当业务帧误发。app_link._run_mod:653-663 与 app_scan_listen:740-745 同范式兜底
均 stop+flush，本处遗漏确证。兜底时限 13000ms 覆盖合法全程 12870ms，正常路径不受影响。
修复仅在兜底分支 `!tx_done` 时补 stop+flush+日志，保留开收包窗口语义，最小改动、幂等安全。

## 实施与验证结果（已闭环）

编辑已落地（仅 app_scan.c 一处分支，+11 行、0 删除；其余模块零改动）：
- `_run_send_ask_freq_pair()` 子阶段 2 兜底块（L474-L489）：在 `_arm_rx()` 前插入
  `if (!tx_done) { bsw_bfsk_mod_stop(); app_msg_send_flush(); bsw_log(...); }`（L481-L486）。
  块入口为 `tx_done || expired`，故 `!tx_done` 等价 `expired && !tx_done`。
- 所需头文件（bsw_bfsk_mod.h / app_msg_send.h / bsw_log.h）文件原已 include，无新增。

验证：
1. **Keil 编译 ExitCode=0，`0 Error(s), 0 Warning(s)`**（仅 app_scan 增量重编+链接+hex，
   Code=61924 RO=2368 RW=348 ZI=23124；较 A-4 的 61840 增 84 字节，即本清理分支）。
2. grep 核对：app_scan.c 内 `bsw_bfsk_mod_stop()` 两处——L123（_start_sweep_session 既有防御停）、
   L483（本次兜底清理）；`app_msg_send_flush()` 仅 L484 一处；`if (!tx_done)` L481。
   git diff --stat 确认本轮仅 app_scan.c +11（bsw_bfsk_demod/bsw_bfsk_mod 的改动属 A-1/A-2/A-4 已闭环项）。
3. 逐路径复核通过：
   - 正常发完（tx_done，未到期）：!tx_done 为假，跳过清理，_arm_rx 开解调，零行为变化。
   - 到期+调制器忙：stop 关 PA/眠 DAC/回 IDLE → flush 清暂存 → 半双工守卫放行 → 解调真正启动，
     总线释放；peer_reply 超时 → _small_loop_failed 在干净 IDLE 上重开握手，不再级联脏状态。
   - 到期+IDLE+暂存（try_start 失败）：stop 幂等 → flush 清陈旧 ASK → 解调启动；
     后续 LINKED 进场 has_pending=false → 进 DEMOD，app_link_enter:947 不再误发陈旧握手帧。
   - 到期+频对已作废：L461 先拦截走 _abandon_scan，不到本分支（不变）。
   - 重开握手：_send_ask_freq_pair → ack 覆盖 + try_start（调制器已 IDLE）→ 正常发送。
   - GIVEUP：_abandon_scan 时调制器已 IDLE、无暂存 → app_link_enter 进 DEMOD 正常监听。
   - DAC 生命周期：stop 眠 DAC（A-4 已含，幂等）→ 下次 mod_send 内部自唤醒 / 扫频入口显式唤醒，
     无空转、无缺唤醒路径。
   - 不误杀合法帧：兜底 13000ms > 合法全程 12870ms（WARMUP10+SENDING12800+COOLDOWN60），
     正常 tx_done 先于 expired；极端饥饿拉长帧时强制 stop 与 app_link 兜底同取舍。

A-5 已修复闭环。本轮仅处理 A-5；ECC/NMI 及 B 类项未动，留待后续。