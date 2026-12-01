# 同步半双工重构方案

## Context（为什么做）

当前井下 BFSK 总线节点把"解调"和"调制"放在两个并行任务里异步推进：Fsm 任务跑解调泵（`app_msg_receive_run`），Tx 任务跑调制泵（`bsw_bfsk_mod_run`）+ 异步发送层（`app_msg_send_pump`）。发送方只把帧"暂存"，由 Tx 任务在调制器空闲时偷偷发出。这带来三类问题：

1. **半双工没有构造保证**：存在"解调运行中异步发帧"的路径（`app_link_enter` 暂存告警后直接重启解调，pump 在解调运行时发出 = M4），节点可能边收边发。
2. **调制器状态过度复杂**：7 个状态（IDLE/WARMUP/SENDING/COOLDOWN + LISTEN + 两个从不赋值的 DONE_OK/DONE_ERR），还挂着一个从未调用的 `on_bit_timer` ISR。用户反馈"调制器状态感觉非常复杂"。
3. **异步时序竞态漏洞**：监听方靠"调制器是否已离开 IDLE"推断回传帧是否已启动（H1），pump 没跑就漏判→空等 30s；ADC 写位置 256ms 粒度导致 100ms 能量窗恒读零、LBT 恒判安静（H2）；事务标志粘滞导致端点上行静默永不回落（H3）。

**目标**：节点任一时刻要么解调、要么调制，二者互斥由构造保证；删除 Tx 任务与异步 pump 层，发送统一由 FSM 在一个 TX 相位内同步完成（停解调 → 发前监听 → mod_send → 等 IDLE → 重启解调）；调制器精简为 4 态纯波形引擎；顺带修复 H1/H2/H3/M1/M2/M4 并清理死代码。

---

## 核心不变量（半双工由构造保证）

- **RX 模式**：解调运行（TIM1 IC 开 + 比较器开）。**TX 模式**：调制器非 IDLE，或发前监听（LBT）进行中。两者互斥。
- **唯一物理发送启动点** `app_msg_send_try_start()`：内部先 `app_msg_receive_stop()` 再 `bsw_bfsk_mod_send()`。任何调用方都无法绕过"先停收"。
- **防御守卫**：`app_msg_receive_start()` 在调制器非 IDLE 时拒绝启动（双向互锁）。
- ADC 能量采样归属应用层（LBT/TX_GUARD/扫频/噪声监测），调制器不再触碰 ADC。

---

## 改动清单（按模块）

### 1. `BSW/bsw_bfsk_mod/bsw_bfsk_mod.h/.c` — 精简为 4 态纯波形引擎
- 状态枚举仅留 `IDLE/WARMUP/SENDING/COOLDOWN`；删 `LISTEN/DONE_OK/DONE_ERR`。
- 删 `enable_listen()/listen_enabled()`、`listen_start_ms/listen_enabled` 字段、`LISTEN_FILL_MS/LISTEN_MAX_MS` 宏、`on_bit_timer()`（死 ISR）；不再 include/操作 `bsw_adc_ringbuf`。
- `send()`：仅 IDLE 可发 → memcpy → DAC 唤醒 → `_enter_warmup()`（开功放）。删 LISTEN 分支。
- `run()`：WARMUP(10ms) → SENDING → COOLDOWN(10ms) → IDLE。
- **M1 修复**：SENDING 改逐 bit 顺序推进——`if (now - bit_start >= bit_period) { bit_start += bit_period; idx++; ... }`，不再 `target = elapsed/period` 直接赋值跳 bit（任务延迟时拉长帧而非丢 bit）。
- `stop()`：关功放 → IDLE；删 `bsw_adc_ringbuf_disable()`。
- LBT 上限常量迁到 app_link：`APP_LINK_LBT_MAX_MS = 13×BIT`（数值不变，`app_link.c` 超时预算 L78/81 改引用此宏）。

### 2. `BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.c` — H2 修复
- 写位置改由 DMA 剩余计数实时推算：新增 `_write_pos()` = `s_running ? (CAPACITY - __HAL_DMA_GET_COUNTER(mcal_dma_get_handle_adc1())) & MASK : s_write_idx`；`snapshot_n()/read()` 用之替代 `s_write_idx`。include `mcal_dma.h`（`mcal_dma_get_handle_adc1()` 已存在，mcal_dma.h:41）。
- 效果：100ms 能量窗在采满 100ms 后即为真实采样（原半缓冲回调 256ms 粒度 → 100/110ms 时读到 memset 零 → rms 恒 0 → 恒判安静）。LBT/TX_GUARD/噪声监测能量检测恢复有效。QUIET_OBSERVE 不受影响。

### 3. `BSW/bsw_bfsk_demod` + `APP/app_msg_receive` — M2 修复 + 互锁守卫
- **M2**：`_push_bit()`（demod.c:295-308）缓冲满时**仅复位本 pipe**（`bit_count=0; consumed_bits=0; overflow=true`），不再置全局 `DONE_ERR`、不停 TIM1、不关比较器 → 另一通道继续收。
- `drain_bits()` 增加 overflow 输出；`app_msg_receive_run()` 见某通道 overflow → `proto_rx_init(该 ch)` 丢半帧继续监听。
- 删 `BSW_BFSK_DEMOD_DONE_ERR` 状态、`MSG_RECEIVE_EVENT_SESSION_END` 事件及 app_link/app_scan/app_scan_listen 三处 SESSION_END 分支（修复后不再产生）。
- 删死函数 `bsw_bfsk_demod_on_ic_edge()`。
- `app_msg_receive_start()` 开头加守卫：`if (bsw_bfsk_mod_get_state() != IDLE) return;`（双向互锁）。

### 4. `APP/app_msg_send/app_msg_send.h/.c` — 异步 pump → 同步发送服务
- 保留单槽暂存 `frame()/ack()`（ack 仍覆盖式；**删 `is_direct`**——LBT 已上移为 app_link 策略，mod_send 恒直发）。
- **新增 `app_msg_send_try_start(void)`**：`staged && mod IDLE` → `msg_send_load_freq()` → **`app_msg_receive_stop()`（中央互锁）** → `bsw_bfsk_mod_send()` → 成功清缓冲返回 true；失败保留暂存返回 false。
- **新增 `app_msg_send_run(now)`** = `bsw_bfsk_mod_run(now)`（Fsm 任务每 tick 调）。
- **删** `pump()/hold()/permit()/s_tx_held/msg_send_mod_send_direct()`。`has_pending()/flush()` 保留。
- 各调用方 tx_done 判据不变：`mod IDLE && !has_pending()`。

### 5. `APP/app_task/app_task.c/.h` — 删 Tx 任务
- 删除 Tx 任务（入口/注册表/栈/周期宏）。
- Fsm 任务每 tick：`app_freq_detector_task(now)` → `app_node_fsm_run(now)` → `app_msg_send_run(now)`。
- Fsm 栈 `1024 → 1536B`（承接 `calc_rms_sq` 200B 快照 + mod_run + try_start；Tx 删除释放 1536B，RAM 基本持平）。

### 6. `APP/app_link/app_link.c/.h` — TX 相位同步化 + M4/H3 + request_tx 跨任务修复
- 相位保持 `DEMOD/PROCESS/MOD/TX_GUARD`（app_link.h:36-41）。
- **MOD 内部两步**（替代旧"纯等待 pump"）：
  - LBT 步：`receive_stop` + ADC enable，等 `APP_LINK_TX_GUARD_WINDOW_MS`(110ms) 填窗，每 100ms 测 `calc_rms_sq`；安静 → 关 ADC + `try_start()` 进 TX 步；忙 → 至 `APP_LINK_LBT_MAX_MS`(2600ms) 强制发。（等价旧 mod LISTEN 策略，行为保持。）
  - TX 步：等 `mod IDLE && !pending`（兜底 `LINK_MOD_TX_DONE_MAX_MS` 130s → `mod_stop`+`flush`）→ followup 派发（重新 LBT+try_start，复位 deadline）→ 按 `pending_forwarded` 切发送方向 → `_restart_demod` → DEMOD。
- TX_GUARD 保持井上命令 abort-on-busy（110ms，忙则 flush+解锁+回 DEMOD），之后进 MOD。
- **M4 修复**：`app_link_enter`（L580-667）暂存告警（restore/fail L641/652）与残留帧后，**若 `has_pending()` → 直接 `_set_phase(MOD)`，不先启解调**；发完再 `_restart_demod`。无 pending 才启解调进 DEMOD。删 `permit()`(L586)/`enable_listen(true)`(L590) 调用。
- **H3 修复**：`_run_process`（L361 前）增加——本地消费帧（`!route.forwarded`）也 `app_node_fsm_flag_clear_all()`；转发帧维持四标志全 1 闭环（L351-358）。修复端点 rx_up 粘滞 → 场景 A 静默超时（L803）永不触发 → 上行静默永不回落 SCAN_LISTEN。
- **request_tx 跨任务修复**：`app_link_request_tx`（Cmd 任务调，app_remote_cmd.c:91/129）改为**投递单槽请求**（校验 role/state 后 `taskENTER_CRITICAL` 拷贝 frame+置 pending 标志）；Fsm 在 `app_link_run` 的 DEMOD 相位消费请求（临界区取走），执行原暂存/停解调/开 ADC/ax 武装/进 TX_GUARD 逻辑（原 L510-577  body 移入 Fsm 侧）。所有 `s_ctx` 写入收敛到 Fsm 任务。include FreeRTOS.h/task.h。

### 7. `APP/app_scan/app_scan.c` + `APP/app_scan_listen/app_scan_listen.c` — H1 修复 + 显式启动
- scan：`_send_ask_freq_pair`（L333）ack 暂存后**显式 `try_start()`**；`_run_send_ask_freq_pair` 等发完判据不变（L455）。删 `hold()`（L120）。
- **scan_listen H1**：`_run_wait_ask_freq_pair`（L805-866）收帧 dispatch 暂存 FREQ_PAIR 后，改为 `if (has_pending()) { try_start(); receive_stop(); 记 deadline; _set_phase(SEND_FREQ_PAIR); }`——**删除 L821 `mod != IDLE` 竞态推断**。`_run_send_freq_pair` 等发完判据不变（L883）。
- 扫频/1010 直接 DAC 路径不变（不经调制器，本就停解调）。

### 8. `APP/app_remote_cmd/app_remote_cmd.c` — 噪声监测 ADC 仲裁
- `_noise_monitor_run` 三处（L245 采样条件、L264 放弃、L377 归还）增加 `app_link_get_phase() == LINK_PHASE_DEMOD` 门控，避免与 Fsm 的 LBT/TX_GUARD/MOD 抢 ADC（调制器精简后 LBT 期间 mod 仍 IDLE，旧 mod-state 门控不足以避让）。

### 9. `APP/app_node_fsm` + `APP/app_main/app_main.h` — 死代码清理
- 删无调用者的 `on_quiet_timeout()/on_fault()/on_wdt_timeout()`（.c:579/599/612 + .h 声明）。
- 删不可达的 `NODE_SLEEP/NODE_FAULT` 状态 + entry/run + 转移表项（.c:135-136/181-204/312-331/392-393）+ `app_main.h:24 SYS_STATE_ERROR` 别名（grep 确认无其他引用）。
- 四标志机制保留（H3 修复后仍服务转发事务闭环与场景 B）。

---

## 行为保持 / 变化说明

- **超时预算数值全部不变**：LBT 上限 13×BIT、MOD 兜底 650×BIT、握手各窗（13s/30s/53s 等）、逐跳 alive 51.6s、上行静默 150s。
- **唯一行为变化**：H2 修复后 LBT/TX_GUARD/噪声监测的能量检测**真正生效**（此前恒判安静、形同虚设）。忙总线会更频繁退让/放弃发送——这是修复的 intended 效果；门限 `SIGNAL_THRESHOLD=50000`/`STRONG=200000` 可能需现场整定。
- 握手时序精密路径（scan/scan_listen）仍跳过 LBT 直发，与旧 `enable_listen(false)` 等价。

---

## 验证

1. **编译**（Keil ARMCC 5.06，路径已验证存在）：
   `Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru`，要求 ExitCode=0 且 0 Error 0 Warning。
2. **静态核对**（grep）：`pump/hold/permit/is_direct/BSW_BFSK_MOD_LISTEN/DONE_OK/DONE_ERR/on_bit_timer/on_ic_edge/on_quiet_timeout/SESSION_END` 无残留引用；`bsw_bfsk_mod_send` 唯一调用点 = `try_start`；`try_start` 内含 `receive_stop`；`bsw_bfsk_mod_run` 唯一调用点 = Fsm 任务。
3. **运行场景**（硬件/串口日志）：
   - 井上心跳全链路逐跳 ALIVE + 底节 RESPOND_HEARTBEAT；
   - 中继跨侧转发 + 端点本地回复；
   - **H3**：端点上行静默 150s → 回落 SCAN_LISTEN；
   - **H1**：监听方收 ASK → 回 FREQ_PAIR → 进 LINKED（不再空等 30s）；
   - **H2**：忙总线 LBT 退让/强制上限生效（rms 日志非恒 0）；
   - **M2**：单通道长噪声 overflow 不影响另一通道收帧；
   - **M4**：enter 告警帧在 TX 相位发出、期间解调停止；
   - **M1**：帧空中时长 = 字节×8×200ms（无跳 bit 缩短）。

---

## 实施顺序

1. bsw_bfsk_mod 精简 + M1 → 2. bsw_adc_ringbuf H2 → 3. demod M2 + receive 守卫/SESSION_END 清理 → 4. app_msg_send 同步化 → 5. app_task 删 Tx/Fsm 接 run/栈 → 6. app_link MOD-LBT/M4/H3/request_tx 拆分 → 7. scan/scan_listen H1+显式 try_start → 8. remote_cmd 噪声门控 → 9. node_fsm 死代码 → 10. 编译 + 静态核对。
