# 低危次要项收尾（3 项）

## Summary（做什么 / 为什么）

本轮处理 [task_robustness_fixes.md](file:///d:/work_code/BFSK_Demodulation/.trae/documents/task_robustness_fixes.md)
Summary 末尾记录为"本轮范围外"的 **3 项低危次要项**，一次性收口，确保无遗留：

1. **Cmd 噪声 `n` 与 Fsm-LBT 跨任务 TOCTOU** → Cmd 侧 ADC 的"门控判定 + enable/disable"整体加
   `taskENTER_CRITICAL` 临界区，使 check-then-act 相对 Fsm 原子，消除竞态。
2. **`app_link _run_process` dispatch 返回值被 `(void)` 忽略** → 捕获返回值，失败时告警 + 跳过全部
   路由副作用（防未受理帧误证明下级活着）+ 重启解调回 DEMOD。
3. **`app_link_enter` 双侧频点无效早退无告警** → 早退前补 `bsw_log` 告警，供现场诊断静默滞留。

**本轮不动**：`app_scan` / `app_scan_listen` 的 `(void)dispatch(..., NULL)`（握手路径有各自后置检查，
范围外）；状态机转移逻辑；噪声监测的两相位时序与门控语义。

## Current State Analysis（现状，已读代码确认）

### Fix1 — TOCTOU 机理
- 噪声监测仅井上开放（[app_remote_cmd.c#L364-L391](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L364-L391) `n` 命令 `role==SURFACE` 门禁），
  在 **Cmd 任务** `_noise_monitor_run` 两相位推进：
  - IDLE：门控 `state==LINKED && phase==DEMOD && mod==IDLE`（L248-250）→ `bsw_adc_ringbuf_enable()`（L255）→ SAMPLING。
  - SAMPLING：等 110ms（L263）→ 复查 `mod==IDLE && phase==DEMOD`（L268-269）→ `calc_rms_sq()` + `disable()`（L279-280）+ 打印；
    复查失败走"此处不动 ADC，放弃本轮"分支（L271-277）。
- ADC 其余**所有** enable/disable 均在 **Fsm 任务**：app_link 的 LBT（L522/558/601）、peek（L332/350）、
  `_set_phase` 离 DEMOD（L213）、enter（L823）、suppress（L917）；app_scan / app_scan_listen / node_fsm（L161）。
- 井上 `has_uplink()==false` → `_run_sweep_peek` 直接 return（L303），故**井上 DEMOD 期 ADC 唯一竞争者 = MOD-LBT**。
- **竞态**：Cmd 门控读 Fsm 态（phase/mod）与随后 enable/disable 之间无互斥，Fsm 可在间隙切 DEMOD→MOD-LBT：
  - Cmd `enable()` 落在 LBT `disable()` 之后 → TX 期间 ADC 被打开；SAMPLING 复查见 `mod!=IDLE` 走"不动 ADC"
    放弃分支 → **ADC 滞留 ON**，违反"TX 期 ADC 关闭"不变量（虽 ~1.1s 后下轮自愈，但期间违规）。
  - Cmd SAMPLING 复查 + `disable()` 与 Fsm LBT `enable()` 交错 → **Cmd disable 关掉 LBT 正用的 ADC** →
    LBT 读陈旧/零能量误判静默 → 抢发（半双工冲突）。
- 现有 `snapshot_n` 关中断（[bsw_adc_ringbuf.c#L223-L253](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.c#L223-L253)）仅防 DMA 写入污染拷贝，
  **不防跨任务 check-then-act**。
- 中断优先级：`configMAX_SYSCALL_INTERRUPT_PRIORITY = 5<<4 = 0x50`（[FreeRTOSConfig.h#L113-L120](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/FreeRTOSConfig.h#L113-L120)），
  DMA ISR=5、PendSV/SysTick=15 均 ≥ 阈值 → `taskENTER_CRITICAL` 可屏蔽，Fsm 无法在临界区内抢占。

### Fix2 — dispatch 返回值
- [app_link.c#L453-L454](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L453-L454)：`frame_handler_route_t route = {0,...}; (void)app_frame_handler_dispatch(&s_ctx.pending_frame, now_tick, &route);`
- 返回 `frame_handler_ret_t`：OK=0 / ADDR_MISMATCH=-1 / UNKNOWN_TYPE=-2 / SEND_FAIL=-3 / PARAM=-4 / ROLE_MISMATCH=-5
  （[app_frame_handler.h#L52-L59](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_frame_handler/app_frame_handler.h#L52-L59)）。
- dispatch 入口先清 route（L307-313），地址不匹配在填 `from_uplink` 前返回（L335-338）→ **失败时 route 恒清零**。
- 当前代码无视 ret 继续：L458 `(!route.from_uplink) && (src > hard_id)` → 取消 `downstream_alive_armed` +
  `app_link_fault_cache_clear_match`。即一个**未被受理的帧**（如 LINKED 期收到的广播帧 ADDR_MISMATCH，
  或 SEND_FAIL 转发/ALIVE 暂存失败）可能**误证明下级活着 / 误清故障缓存**，且无任何日志。
- SEND_FAIL 来源：中继转发 `app_msg_send_frame` 失败（L430-432）、心跳 ALIVE 暂存失败（L1224-1226）、
  多帧发送失败（L1310-1315）——均**未暂存新帧**，无 pending 可发。

### Fix3 — enter 早退
- [app_link.c#L873-L879](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L873-L879)：双侧频点均无效 → `return`，不启解调。
  注释称"交由 app_link_run() 上报 LINK_EVENT_NEED_LISTEN"。
- 但 `_detect_link_failure`（L1038-1064）对井上（`!has_uplink()`）**恒返回 NONE**（L1041-1044）→
  井上双侧失效时**静默滞留 LINKED-DEMOD**（解调未启、耳聋），无任何日志；早退也跳过 `LED_STATE_LINKED`（L893）。
- 中继/井下有上级，`_detect_link_failure` 检 `!is_locked(uplink)` → NEED_LISTEN → SCAN_LISTEN，不滞留。
  故告警主要价值在井上侧诊断。

## Proposed Changes（逐文件 what/why/how）

### 1. app_remote_cmd.c — Cmd 侧 ADC check+act 临界区（Fix1）
- 头部加 `#include "FreeRTOS.h"` + `#include "task.h"`（`taskENTER_CRITICAL`）。
- **IDLE 分支**（L239-258）：门控判定 + `enable()` + 置 `SAMPLING`/`sample_start` 整体包进
  `taskENTER_CRITICAL()/taskEXIT_CRITICAL()`；门控失败 `next_tick=now+100` 亦在区内（仅写 Cmd 私有变量）。
- **SAMPLING 分支**（L261-290）：复查（补 `state==LINKED`，与 IDLE 门控一致）+ `calc_rms_sq()` + `disable()`
  包进临界区，成功置 `sampled` 标志；**`bsw_log` 移到临界区外**（UART 轮询发送 ms 级，不可关中断发）；
  放弃/成功统一尾部 `phase=IDLE` + `next_tick=now+INTERVAL`（与原两分支尾部一致）。
- **`n` 关闭分支**（L380-390）：`SAMPLING` 复查（补 `state==LINKED`）+ `disable()` 包进临界区，`log OFF` 在外。
- 临界区时长：`enable` ≈ memset 1KB + DMA 启动 ~10μs；`calc_rms_sq` ≈ 35μs；均 ≪ 1ms 采样周期。
  DMA 硬件照常写缓冲（`_write_pos` 用 CNDTR 实时推算，ISR 延迟不影响快照精度）。
- **机理**：临界区屏蔽 PendSV/SysTick/DMA ISR → Fsm 无法在 check 与 act 之间抢占。门控通过时
  `phase==DEMOD` 保证 Fsm 不在 LBT；临界区内 Fsm 不能切 MOD → TOCTOU 消除。

### 2. app_link.c `_run_process` — dispatch 返回值检查（Fix2）
- L454 改捕获 `frame_handler_ret_t ret = app_frame_handler_dispatch(...)`。
- 紧接其后插入失败分支：`ret != FRAME_HANDLER_OK` 时
  `bsw_log("[LINK] WARN: dispatch failed ret=%d type=%u src=%u\r\n", ...)` →
  `pending_frame_valid=false` → `_restart_demod(now)` → `_set_phase(LINK_PHASE_DEMOD, now)` → `return`。
  **跳过全部路由副作用**（存活取消 / 故障清除 / link_fail_down 拦截 / ax 解锁）。
- 成功路径（L456 起）完全不变。

### 3. app_link.c `app_link_enter` — 早退告警（Fix3）
- L878 `return` 前加
  `bsw_log("[LINK] WARN: both up/down freq pairs invalid, demod not started (node=%u)\r\n", (unsigned)bsw_node_id_get());`
- 不改早退/状态机行为（清频点与转 SCAN_LISTEN 仍由状态机统一执行；井上滞留属设计，告警供诊断）。

## Assumptions & Decisions（假设与已定决策）

1. **Fix1 选临界区而非把噪声监测搬进 Fsm**：与项目既有跨任务模式一致（`app_link_request_tx` 用
   `taskENTER_CRITICAL` 单槽投递），改动最小（仅 app_remote_cmd.c），不新增 API / 任务接线 / 跨任务标志。
2. **临界区内只做 ADC 操作与 Cmd 私有变量写，`bsw_log` 一律在外**（轮询 UART 耗时 ms 级）。
3. **SAMPLING / n-off 复查补 `state==LINKED`**：与 IDLE 门控一致，闭合"离 LINKED 后 stale phase 误 disable"
   理论洞（井上实际恒 LINKED，属防御性一致化）。
4. **Fix2 失败统一回 DEMOD**：fire-and-forget 不回 NACK；SEND_FAIL 时 msg_send 未暂存新帧，无 pending 可发，
   回 DEMOD 继续监听正确。不动 app_scan / app_scan_listen 的 `(void)dispatch`（范围外）。
5. **Fix3 仅补告警**，不改早退 / 状态机逻辑（避免过度工程）。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，Start-Process -Wait 取 ExitCode）：期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`。
2. **静态自检（grep）**：
   - app_remote_cmd.c 含 `FreeRTOS.h` / `task.h`；`taskENTER_CRITICAL` 与 `taskEXIT_CRITICAL` 三处配对；
     临界区内无 `bsw_log`。
   - app_link.c `_run_process` 含 `frame_handler_ret_t ret` 与 `ret != FRAME_HANDLER_OK` 分支；
     无 `(void)app_frame_handler_dispatch` 残留。
   - app_link.c `app_link_enter` 早退分支含 `bsw_log` + `both up/down freq pairs invalid`。
3. 本轮不做硬件在环；三项均为低危收口，不引入新功能。
