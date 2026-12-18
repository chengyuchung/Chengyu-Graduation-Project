# 调制器发送失败静默丢帧修复（问题2）— 选项C 定稿

## Summary（做什么 / 为什么）

代码审查发现 **问题2：调制器把"启动失败"伪装成"启动成功"，上层把根本没发出去的帧判为已发送，
且暂存缓冲已被清空、无法重试 → 整帧静默丢失**。本轮按 **选项C（诚实放弃）** 一次性收口：

1. **PA 功放开启失败被吞** → `_enter_warmup()` 改为返回状态码，`send()` 失败时返回 `ERR_HW`，
   让 `app_msg_send_try_start()` 保留暂存帧、下拍重试，而非清缓冲判成功。
2. **DAC 唤醒失败仅打日志继续发** → 改为 abort 返回 `ERR_HW`（功放开但无载波的假发送），
   不再进入 WARMUP。
3. **头文件契约同步** → `send()` 文档补 `ERR_HW` 出口、`ERR_HW` 枚举注释扩为"DAC 唤醒失败 / 功放开启失败"。
4. **监听方路径③诚实放弃** → `app_scan_listen._run_send_freq_pair()` 的兜底到期分支
   （FREQ_PAIR 发送失败 / 调制器卡死超时）**不再谎报 LINKED**，改为
   `bsw_bfsk_mod_stop()` + `app_msg_send_flush()` + `_reset_to_sweep("freq pair tx failed")`
   退回 SWEEP 重新监听，返回 `SCAN_LISTEN_EVENT_NONE`（主状态留在 SCAN_LISTEN）。

**核心原则**：失败分支必须有明确标志（返回码）与出口（上层重试 / 超时诚实放弃），禁止静默吞错、
禁止把"没发出去"伪装成"已建链"。

**本轮不动（已核对正常）**：
- LINKED 路径 `app_link._run_mod`：已有每 tick 重试 + 130s 兜底（`LINK_MOD_TX_DONE_MAX_MS`），
  修复后 send 返回真实错误码即自然承接，**零改动**。
- 扫频方 `app_scan._send_ask_freq_pair`：`(void)try_start()` + `tx_done_deadline` 到期放弃/回退，
  既有出口正确，**零改动**。
- 消费端 `app_msg_send_try_start()`：已具备"失败保留缓冲、下拍重试"逻辑，**零改动**，
  仅靠 send 返回真实错误码即可激活。
- 握手**不加 bit 级紧重发**（破坏握手时序）；会话级重发（1010 重发×2 / 小循环）已存在，无需新造。
- 调制器 SENDING 逐 bit 累加节拍、解调 drain 竞态、Goertzel 饱和等**本轮范围外**。

## Current State Analysis（现状，已读代码确认）

### 缺陷链路（四环）
- [bsw_bfsk_mod.c#L159-L200](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L159-L200)：
  `bsw_bfsk_mod_send()` 拷贝帧、设 `tx_len/tx_bit_count` 后，L190-193 唤醒 DAC（失败仅 `bsw_log` 继续），
  L197 调 `_enter_warmup()`，**L199 无论成败一律 `return BSW_BFSK_MOD_OK`**。
- [bsw_bfsk_mod.c#L206-L220](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L206-L220)：
  `_enter_warmup()` 返回 **void**。L208 `bsw_power_ctrl_on(POWER_CH_PA) != POWER_CTRL_OK` 时
  L211-215 打日志 + `state=IDLE` + `tx_len=0` + `current_bit_idx=0`（**漏清 `tx_bit_count`**）后 return；
  成功才 L218 置 WARMUP。→ PA 失败时调制器已回 IDLE，但 `send()` 仍返回 OK。
- [app_msg_send.c#L199-L208](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.c#L199-L208)：
  `try_start()` 见 `mod_ret == OK` → L207 `msg_send_clear_buffer()` 清暂存 → return true；
  **仅 `mod_ret != OK` 才保留缓冲重试**（L201-204）。由于 send 恒返回 OK，PA 失败永远走"清缓冲"。
- 完成判据 `tx_done = (mod IDLE && !app_msg_send_has_pending())`：
  [app_link.c#L637](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L637)、
  [app_scan.c#L460](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L460)、
  [app_scan_listen.c#L712](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L712)。
  PA 失败后 mod 已 IDLE、缓冲已清 → `tx_done` 当拍即真 → FSM 判发完推进。

### 后果（按帧类型）
- 普通业务帧：即发即忘无重传 → 永久丢失。
- ALIVE 心跳回复：上级收不到 → 误报 `ALARM_LINK_FAIL`，正常链路被判断链。
- **握手 FREQ_PAIR 回复（路径③）**：监听方 `_run_send_freq_pair` 兜底到期仍 `return LINKED`，
  扫频方实际未收到频对 → 双方状态失步（监听方进 LINKED、扫频方仍在等 FREQ_PAIR），需重发 SCAN。
  **选项C 修复**：到期诚实放弃退回 SWEEP，与扫频方"无回应即放弃"对称，不再假建链。
- DAC 唤醒失败那条：功放开但无载波，走完 WARMUP→SENDING→COOLDOWN 计时后回 IDLE 仍判成功（白耗一帧空中时间）。

### 消费端出口（修复后自然生效 / 路径③需改）
- [app_link.c#L639-L654](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L639-L654)：
  `!tx_done && !expired` → return 等待；`expired`（130s 兜底）→ `bsw_bfsk_mod_stop()` +
  `app_msg_send_flush()` + 重启解调。修复后 PA 失败 → pending 保留 → `tx_done` 假 → 重试至恢复或兜底退出。**不改**。
- [app_scan.c#L341](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L341) `(void)try_start()` +
  `tx_done_deadline`：失败 → ASK 暂存 → `tx_done` 假 → 到期放弃/回退。**不改**。
- [app_scan_listen.c#L656](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L656)：
  进入 SEND_FREQ_PAIR 时 `(void)try_start()` **只调一次**（本相位不重试）。失败 → FREQ_PAIR 暂存 →
  `tx_done` 假 → `send_freq_pair_tx_done_deadline`（`LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS`=13s）到期。
  **现状到期 forced stop 后仍 return LINKED（缺陷）→ 本轮改为诚实放弃**。
- [app_msg_send.c#L170-L209](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.c#L170-L209)：
  `try_start()` 已具备"失败保留缓冲、下拍重试"逻辑，**本轮不改**。

### 关键架构事实（已核实，决定路径③改法）
- `ScanListenEvent_t` 仅 `NONE`/`LINKED` 两值（[app_scan_listen.h#L156-L159](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.h#L156-L159)），
  **无 GIVEUP 事件**。giveup 范式 = 内部 `_reset_to_sweep(reason)` + `return NONE`
  （见 [L502](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L502) 避让、
  [L690](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L690) 重发用尽）。
- FSM [app_node_fsm.c#L209-L217](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L209-L217)
  只消费 LINKED → NODE_LINKED；NONE → 主状态留在 SCAN_LISTEN。`_reset_to_sweep` 把子阶段复位为
  SELECT_FREQ（SWEEP），故"退回扫频监听"无需主状态迁移，**符合 FSM 分层（子模块不调主状态迁移）**。
- `_reset_to_sweep`（[L332-L350](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L332-L350)）
  做 DAC sleep + clear_uplink + 复位计数 + `app_scan_listen_enter(0)`；**enter 不停调制器、不清暂存帧**
  （[L159-L183](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L159-L183)）。
  → 路径③到期分支须**显式** `bsw_bfsk_mod_stop()`（关功放释放总线）+ `app_msg_send_flush()`（丢过期暂存帧），
  与 [app_link.c#L644-L654](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L644-L654) 兜底收尾同范式。

### 接口签名（已确认）
- `bsw_power_ctrl_on(POWER_CH_PA)` 返回 `power_ctrl_ret_t`（`POWER_CTRL_OK=0`）。
- `bsw_dac_wave_sleep(false)` 返回 `bsw_dac_wave_ret_t`（`BSW_DAC_WAVE_OK=0`）。
- 调制器返回码 [bsw_bfsk_mod.h#L72-L77](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.h#L72-L77)：
  `OK=0 / ERR_PARAM=-1 / ERR_STATE=-2 / ERR_HW=-3`（现注释仅"DAC 故障"）。
- `app_msg_send_flush(void)`（[app_msg_send.h#L153](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.h#L153)）：
  丢弃暂存帧，"在调制器兜底超时/复位路径前调用，避免发出过期帧"。

## Proposed Changes（逐文件 what/why/how）

### 1. bsw_bfsk_mod.c — `_enter_warmup()` 返回状态码
- 前向声明 L94 与定义 L206：`static void _enter_warmup(void)` → `static bsw_bfsk_mod_ret_t _enter_warmup(void)`。
- PA 失败分支（L208-216）：保留日志 + `state=IDLE` + 清 `tx_len`，**补清 `tx_bit_count=0u`**，
  末尾 `return BSW_BFSK_MOD_ERR_HW;`（替代裸 return）。
- 成功路径（L218-219）：置 WARMUP + `phase_start_ms=0` 后 `return BSW_BFSK_MOD_OK;`。
- 函数头注释补 "@retval OK 进入 WARMUP；ERR_HW 功放开启失败（已回 IDLE，调用方保留帧重试）"。

### 2. bsw_bfsk_mod.c — `send()` 传播失败 + DAC 唤醒失败 abort
- **DAC 唤醒失败**（L190-193）：由"仅日志继续"改为 abort——
  ```c
  if (bsw_dac_wave_sleep(false) != BSW_DAC_WAVE_OK)
  {
      bsw_log("[MOD] DAC wake fail, tx abort\r\n");
      s_ctx.tx_len = 0u;
      s_ctx.tx_bit_count = 0u;
      s_ctx.current_bit_idx = 0u;
      return BSW_BFSK_MOD_ERR_HW;   /* 不进入 WARMUP、不开功放，避免假发送 */
  }
  ```
- **传播 `_enter_warmup()` 结果**（L197-199）：`return _enter_warmup();`
  （失败分支内部已清 `tx_len/tx_bit_count/current_bit_idx` 并置 IDLE，send 无需重复清理。）
- 参数/状态检查（L162-176）、memcpy 与状态初始化（L179-186）**保持不变**。

### 3. bsw_bfsk_mod.h — 契约文档同步
- `ERR_HW` 枚举注释 L76：`"硬件错误（DAC 故障）"` → `"硬件错误（DAC 唤醒失败 / 功放开启失败）"`。
- `send()` 文档 @retval（L117-119）补一行 `ERR_HW`（未进入 WARMUP、保持 IDLE、调用方保留帧重试）。
- @note 2)（L122）`"唤醒 DAC、开启功放，状态置 WARMUP"` → `"唤醒 DAC、开启功放成功才置 WARMUP；任一失败返回 ERR_HW 且保持 IDLE"`。
- 状态机枚举、MAX_BYTES、#error 守卫、其余声明**不变**。

### 4. app_scan_listen.c — 路径③诚实放弃（选项C 核心）
- `_run_send_freq_pair()`（L708-728）拆分 `tx_done || expired` 合并出口：
  ```c
  bool tx_done = (bsw_bfsk_mod_get_state() == BSW_BFSK_MOD_IDLE) && !app_msg_send_has_pending();
  bool expired = ((int32_t)(now_tick - s_ctx.send_freq_pair_tx_done_deadline) >= 0);

  if (tx_done)                       /* 真正发完 → 建链完成 */
  {
      return SCAN_LISTEN_EVENT_LINKED;
  }
  if (expired)                       /* 兜底到期仍未发完：诚实放弃，不再谎报 LINKED */
  {
      (void)bsw_bfsk_mod_stop();     /* 关功放释放总线（enter 不停调制器）*/
      app_msg_send_flush();          /* 丢过期暂存 FREQ_PAIR，避免回 SWEEP 后误发 */
      _reset_to_sweep("freq pair tx failed");
      return SCAN_LISTEN_EVENT_NONE; /* 主状态留 SCAN_LISTEN，子阶段已复位 SWEEP */
  }
  return SCAN_LISTEN_EVENT_NONE;
  ```
- 函数头注释（L697-707）补"兜底到期未发完 → 诚实放弃退回 SWEEP"出口说明。
- `_reset_to_sweep` 注释（L328）"两个 giveup 出口" → "三个 giveup 出口"（补 SEND_FREQ_PAIR 发送失败/超时）。
- 头文件 [app_scan_listen.h#L181](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.h#L181)
  SEND_FREQ_PAIR 描述补"发完→LINKED；兜底到期未发完→放弃退回 SWEEP"。
- **不改** try_start 单次调用（L656）、不加重试、不改 deadline 时长。

### 5. 消费端 app_msg_send / app_link / app_scan — 不改
- 既有 `try_start()` 失败保留缓冲 + `tx_done=(IDLE && !pending)` + 超时兜底已构成完整出口，
  send 返回真实错误码后自动生效。本轮**零改动**，避免过度工程。

## Assumptions & Decisions（假设与已定决策）

1. **失败统一返回 `ERR_HW`**：PA 开启失败与 DAC 唤醒失败均属硬件层故障，复用既有 `ERR_HW`，不新增返回码。
2. **DAC 唤醒失败 abort 而非继续**：功放开但无载波是"假发送"，比 PA 失败更隐蔽，必须中止并返回错误。
3. **不在调制器内做重试计数/告警**：重试与超时兜底是应用层职责，调制器保持纯波形引擎，只如实上报启动成败。
4. **路径③选诚实放弃（选项C）**：SEND_FREQ_PAIR 相位 try_start 只调一次、不重试；兜底到期未发完即
   `_reset_to_sweep` 退回 SWEEP，与扫频方"无回应即放弃"对称。**不谎报 LINKED**，避免双方状态失步。
   放弃前显式 stop 调制器 + flush 暂存帧（enter 不做这两件事），与 app_link 兜底收尾同范式。
5. **LINKED / app_scan / app_msg_send 零改动**：既有重试/超时路径自然承接 send 的真实错误码。
6. **清理一致性**：调制器失败路径清 `tx_len/tx_bit_count/current_bit_idx` 并置 IDLE，保证下次 send 前置检查干净。
7. **1010 路径核查（顺带）**：`_enter_reply_1010`（L546-557）用 `bsw_dac_wave` 直发，DAC 唤醒/设频返回值
   全 `(void)` 忽略；scan_listen 无 `bsw_power_ctrl` 调用。仅核查报告 PA 由谁控制、失败如何感知，
   **除非与本缺陷同源且低风险才修**，否则本轮不动。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，必须 Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`（重点：`_enter_warmup` 改返回类型后无声明/定义不一致告警）。
2. **静态自检（grep）**：
   - `bsw_bfsk_mod.c` `_enter_warmup` 声明与定义均为 `bsw_bfsk_mod_ret_t`；PA 失败分支含 `return BSW_BFSK_MOD_ERR_HW` + 清 `tx_bit_count`。
   - `send()` 末尾为 `return _enter_warmup();`，不再有无条件 `return BSW_BFSK_MOD_OK`；DAC 唤醒失败分支含 abort `return ERR_HW`。
   - `bsw_bfsk_mod.h` send 文档含 `ERR_HW` 出口；`ERR_HW` 注释含"功放开启失败"。
   - `app_scan_listen.c` `_run_send_freq_pair`：`tx_done`→LINKED；`expired`→`bsw_bfsk_mod_stop`+`app_msg_send_flush`+`_reset_to_sweep`+NONE，不再有到期 return LINKED。
   - 消费端 `app_msg_send.c` / `app_link.c` / `app_scan.c` 本轮无改动。
3. **逻辑核对**：PA/DAC 失败 → send 返回 ERR_HW → try_start 保留 pending → mod IDLE 且 has_pending=true →
   `tx_done` 假 → 路径③到期诚实放弃退回 SWEEP（不再假建链）；LINKED/app_scan 沿既有重试/超时兜底退出。
4. 本轮不做硬件在环；范围外低危项不动。
