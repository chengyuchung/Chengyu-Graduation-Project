# 全工程审计问题修复计划（1 中危 + 7 低危）

## Summary（做什么 / 为什么）

本轮修复全工程审计确认的 **8 项真实问题**，按危害优先级分 7 步实施（第 7 步含日志互斥 + 格式两项）。
所有问题均已读码复核确认，2 项 Agent 误报（握手发送相位无超时、ALIVE 回显死分支）已剔除、不动。

**修复顺序与范围：**

1. **【中】临界区内间接轮询打印** —— `bsw_adc_ringbuf_enable/disable` 内部无条件 `bsw_log` 在
   `app_remote_cmd` 的 `taskENTER_CRITICAL` 内执行 → 轮询 UART 约 4~5ms/条屏蔽 TIM1_CC/SysTick →
   噪声监测（`'n'`）开启时破坏活跃解调。违反已确认"临界区零打印"约束。
2. **【低】解调 drain 与 ISR 游标竞态** —— `bsw_bfsk_demod_drain` 读 `bit_count`→memcpy→写
   `consumed_bits` 无保护，ISR `_reset_pipe`/溢出复位可落入窗口 → 吞新 bit/误喂旧 bit → 帧 CRC 错。
3. **【低】DS18B20 单总线时序无中断保护** —— `mcal_ow` 位时序 DWT 忙等无临界区，同优先级时间片
   轮转 + ISR 抖动拉宽 6µs 低脉冲超规范 → 事务失败/离线抖动。
4. **【低】uint16→uint32 指针别名写（UB）** —— `app_msg_send` 两处 `(uint32_t*)&packed_len` 32 位
   store 越界覆盖相邻 `is_staged`，严格别名 UB + 布局耦合。
5. **【低】偷看等待阈值把采样点数当 ms** —— `app_link` 以 `APP_LINK_PEEK_WINDOW_LEN`（点数）直接作
   ms 阈值，隐含 fs=1kHz；改扫频 END 频率后 fs≠1kHz → 等待不足 → 偷看识别恒失败。违反宏推导原则。
6. **【低】调制器长延迟 catch-up 压缩空中时长** —— `bsw_bfsk_mod` SENDING `bit_start_ms += period`
   累加，延迟 ≥2P 后按 10ms 节拍连发追平 → 每 bit 空中压至 ~10ms → 对端错位。
7. **【低】bsw_log 跨任务无互斥 + 日志格式瑕疵** —— 并发打印 HAL_BUSY 静默丢/字节交织；
   `bsw_freq_storage.c:197` 缺 `\r\n`，多处诊断日志缺 `[MODULE]` 前缀。

**本轮不动（明确排除）：**
- 参数漂移三项（LBT 上限 2600ms / 仲裁确认窗 200ms / 解调 push 门槛 125ms）：用户确认当前口径正确，后续再议。
- 设计边界（IWDG 启动时机、井上 GIVEUP 无结构化上报、SPI PA6 预留、ENERGY_THRESHOLD 字面量、Goertzel 去 DC）：文档化取舍，非缺陷。
- 已剔除误报：握手发送相位超时兜底（实际有界）、ALIVE 回显（端点可达）。
- 历史已修复项：全部核实无回退，不重复改动。

## Current State Analysis（现状，已读代码确认）

### Fix1 — 临界区内间接轮询打印

- [app_remote_cmd.c#L262-L301](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L262-L301)：
  IDLE 分支 L262 `taskENTER_CRITICAL` → L271 `bsw_adc_ringbuf_enable()`；SAMPLING 分支 L292 临界区 →
  L298 `disable()`；中止路径 L407 临界区 → L413 `disable()`。L289 注释声称"bsw_log 移到临界区外"，
  实际只移了显式 NOISE 打印（L307），enable/disable **内部**日志被遗漏。
- [bsw_adc_ringbuf.c#L186-L219](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.c#L186-L219)：
  enable/disable 内部 4 条 `bsw_log`（L186 DMA failed / L198 recovered / L200 enabled / L219 disabled）
  无条件执行。`bsw_log` 无编译开关（uvprojx Define 仅 `USE_HAL_DRIVER,STM32L476xx,ARM_MATH_CM4`），必然编译执行。
- [bsw_log.c#L49](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_log/bsw_log.c#L49) →
  [mcal_uart.c#L127](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_uart/mcal_uart.c#L127)
  `HAL_UART_Transmit(..., HAL_MAX_DELAY)` 轮询 TXE，115200 下每条约 4~5ms。
- 失效：临界区 BASEPRI 屏蔽优先级 ≥5 中断；TIM1_CC=5=configMAX_SYSCALL（[hal_msp.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_hal_msp.c)），
  100Hz 载波边沿间隔 5ms → 丢边沿 → 位判决错 → CRC 失败；SysTick 同屏蔽致节拍漂移。
  触发条件：井上 `'n'` 开启噪声监测且 LINKED DEMOD（恰为解调活跃期）。
- 调用面：enable/disable 共 ~20 处调用（app_link LBT/偷看、app_scan、app_scan_listen、app_node_fsm、
  app_remote_cmd）。**仅 app_remote_cmd 三处在临界区内**；其余在 Fsm 正常流程（非临界区）。
- init/deinit 日志（L139/L162）是一次性事件、临界区外，保留。

### Fix2 — 解调 drain 与 ISR 游标竞态

- [bsw_bfsk_demod.c#L483-L494](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L483-L494)：
  任务侧 L483 读 `bit_count`/`consumed_bits` → L487 算 `new_bits` → L493 memcpy → L494 写 `consumed_bits`，全程无保护。
- ISR 侧 [_reset_pipe#L155-L156](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L155-L156)
  （FREQ_UNKNOWN 触发）与 [_push_bit 溢出#L302-L303](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L302-L303)
  同时清零 `bit_count`/`consumed_bits`。
- 竞态：复位落入 drain 窗口 → `consumed_bits`(旧差值) > 复位后 `bit_count` → 新 bit 被吞至追平（至多 256）；
  或 L483 检查后、L487 减法前复位 → `0 - consumed` uint16 下溢 → 钳位 256 → 误喂旧 bit。帧 CRC 错，seek_head 自愈。
- 调用方 [app_msg_receive.c#L82](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_receive/app_msg_receive.c#L82)
  每 10ms 在 Fsm 任务 drain，LINKED DEMOD 期 TIM1 常开，噪声 UNKNOWN 复位可达。窗口 µs 级、低概率。
- demod 已含 `FreeRTOS.h`/`task.h`（L34-L35），可直接用 `taskENTER_CRITICAL`。

### Fix3 — DS18B20 单总线时序无中断保护

- [mcal_ow.c#L33-L107](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_ow/mcal_ow.c#L33-L107)：
  reset/write_bit/read_bit 全程 `mcal_timer_delay_us`（[mcal_timer.c#L49-L57](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_timer/mcal_timer.c#L49-L57) DWT 忙等），无临界区。
- 时序常量（mcal_ow.c L18-L20）：RESET=480µs、PRESENCE=70µs、RECOVERY=410µs；
  write-1 低 6µs、write-0 低 60µs、read _init 低 6µs + 9µs 后采样。
- 三任务均 osPriorityNormal、1ms tick 时间片轮转（[app_task.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.h)）；
  抢占/ISR 可把 6µs 低脉冲拉宽 >15µs → DS18B20 判写 0；read 采样迟 >15µs 误码；presence 漏检假 NO_DEVICE。
- 自愈：ds18b20 3 连错离线 + 5s 重试，但负载下离线抖动、温度间歇无效。
- MCAL 层不依赖 FreeRTOS；用 CMSIS `__get_PRIMASK()/__disable_irq()/__set_PRIMASK()` 保存恢复中断掩码（支持嵌套）。

### Fix4 — uint16→uint32 指针别名写

- [app_msg_send.c#L158](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.c#L158)（`app_msg_send_frame`）
  与 [#L259](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_send/app_msg_send.c#L259)（`app_msg_send_ack`）：
  `(uint32_t *)&s_tx_buffer.packed_len` 传入 `proto_frame_pack`，`*out_len=idx` 32 位 store。
- 结构布局（L37-L41）：`packed_buf[64]`（偏移 0~63）、`packed_len` uint16（偏移 64~65）、
  `is_staged` bool（偏移 66）。32 位 store 覆盖偏移 64~67 → 越界写 `is_staged` + 1 字节填充。
- 随后 L166/L267 立即 `is_staged=true`，当前无功能失效；但严格别名 UB + 布局耦合，结构调整即破坏。

### Fix5 — 偷看等待阈值把采样点数当 ms

- [app_link.c#L44](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L44)
  `APP_LINK_PEEK_WINDOW_LEN = MCAL_SYS_CFG_ADC_WINDOW_1BIT_LEN`（200 点）；
  [#L353](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L353)
  `(now_tick - enable_tick) < APP_LINK_PEEK_WINDOW_LEN` 把点数当 ms 等待阈值。
- fs 宏 [mcal_syscfg.h#L42](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_syscfg/mcal_syscfg.h#L42)
  `MCAL_SYS_CFG_ADC_FS_HZ = (SWEEP_END_DHZ/10)*10`，当前 END=100Hz → fs=1000Hz → 200 点=200ms 恰好正确。
- 改 END 后 fs≠1kHz：fs<1kHz 时等待不足 → 快照混 memset 零 → Goertzel 幅度拉低 → 偷看识别恒失败。违反宏推导原则。

### Fix6 — 调制器长延迟 catch-up 压缩空中时长

- [bsw_bfsk_mod.c#L267-L296](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L267-L296)：
  SENDING `while ((now - bit_start_ms) >= period)` 每轮推进 1 bit，L279 `bit_start_ms += period` 累加。
- 延迟 ≥2P（400ms）后，后续 bit 按 10ms run 节拍连发追平，每 bit 空中仅 ~10ms（20Hz 仅 0.2 载波周期）→ 对端错位。
  L269 注释称"拉长帧而非丢 bit"，catch-up 段实际压缩。
- 触发需 400ms 饿死：当前任务阻塞上限 I2C≤100ms/Flash≤40ms，正常难达，属潜在。

### Fix7 — bsw_log 跨任务无互斥 + 日志格式

- [mcal_uart.c#L122-L128](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_uart/mcal_uart.c#L122-L128)
  `HAL_UART_Transmit` 无锁；三任务同优先级时间片并发打印 → 后者 HAL_BUSY 整条静默丢弃，check-set 间隙可字节交织。
  [bsw_log.h#L32](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_log/bsw_log.h#L32) 已声明"非线程安全，调用方需保证互斥"但调用方未包裹。
- [bsw_freq_storage.c#L197](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L197)
  `bsw_log("[STORAGE] WARN flash mutex create fail")` 缺 `\r\n`（已核实）。
- 多处诊断日志缺 `[MODULE]` 前缀（Agent 报 app_frame_handler/app_task/app_main，实施时逐条 grep 核实后修）。
- bsw_log 仅任务上下文调用（ISR 零侵入）；Fix1 完成后临界区内无 bsw_log → 可安全用 osMutex。
  互斥模式沿用 [bsw_freq_storage.c#L15](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L15) cmsis_os。

## Proposed Changes（逐文件 what/why/how）

### Fix1 — bsw_adc_ringbuf.c + app_remote_cmd.c

- **bsw_adc_ringbuf.c**：删除 enable/disable 内部 4 条 `bsw_log`（L186/L198/L200/L219），
  使二者成为**静默硬件原语**（成功/失败均不打印，仅返回错误码）。保留 init/deinit 日志（L139/L162，一次性、临界区外）。
  `bsw_log.h` include 保留（init/deinit 仍用）。
  - why：BSW 硬件原语不应无条件日志；彻底消除任意调用点（含临界区）的打印路径，同时去除每轮高频日志（违反"仅状态沿/限频失败"约束）。
- **app_remote_cmd.c** IDLE 分支（L262-L275）：临界区内捕获 `enable()` 返回值到局部变量，
  `taskEXIT_CRITICAL` 后若失败则打印一条限频 WARN（临界区外）并复位 `s_noise.phase=IDLE`；成功才置 SAMPLING。
  - why：保留 ADC 启动失败的可观测性（原 enable 内部失败日志被删），且打印在临界区外。
  - SAMPLING/中止分支的 disable 无需补日志（disable 失败仅意味 ADC 未关，下轮幂等重试；app_link 侧已有自身日志）。
- **不改其余 ~17 处调用点**：app_link/app_scan/app_scan_listen/app_node_fsm 均在非临界区调用，
  且各自有状态沿日志；enable/disable 静默后不影响其可观测性。

### Fix2 — bsw_bfsk_demod.c

- `bsw_bfsk_demod_drain`：将 L483 游标读取 → L487 计算 → L493 memcpy → L494 回写整段包入
  `taskENTER_CRITICAL()/taskEXIT_CRITICAL()`（临界区含 memcpy，至多 256 字节 ~µs 级，有界）。
  早退分支（L475/L483）在临界区外或进入后立即退出。
  - why：消除 ISR 复位落入读-拷-写窗口的竞态；临界区短且有界，符合并发规范。
  - 注意：`pipe->overflow` 检查与清零（L470-L481）也纳入同一临界区，避免 overflow 置/清丢失窗。

### Fix3 — mcal_ow.c

- 用 CMSIS 中断掩码原语保护**时序敏感段**（保存/恢复 PRIMASK，支持嵌套）：
  - `write_bit`：整个 slot（拉低→延时→释放，≤66µs）关中断。
  - `read_bit`：拉低 init→释放→采样（≤20µs）关中断；采样后 recovery 延时可开中断。
  - `reset`：480µs 低脉冲段**不关中断**（低电平越长越安全，规范仅要求 ≥480µs）；
    释放后→presence 采样（~70µs 窗口）关中断；采样后 recovery 开中断。
  - why：仅保护短采样/低脉冲窗口（≤70µs），避免 480µs 长关中断影响解调；逐 slot 有界。
- 新增静态内联辅助（或直接在各函数内）`uint32_t primask = __get_PRIMASK(); __disable_irq(); ... __set_PRIMASK(primask);`。
  需 `#include "stm32l4xx.h"`（经 main.h 已含 CMSIS）。
- **不改时序常量、不改 bsw_ds18b20 状态机**（自愈逻辑保留）。

### Fix4 — app_msg_send.c

- L158 与 L259 两处：改用局部 `uint32_t packed_len_tmp = 0;` 接收 `proto_frame_pack` 输出，
  成功后 `s_tx_buffer.packed_len = (uint16_t)packed_len_tmp;`（pack 保证 ≤64，窄化安全）。
  - why：消除严格别名 UB 与越界 store，解耦结构布局。

### Fix5 — app_link.c

- 新增宏 `APP_LINK_PEEK_WAIT_MS = (APP_LINK_PEEK_WINDOW_LEN * 1000U / MCAL_SYS_CFG_ADC_FS_HZ)`
  （点数→ms 显式推导，当前 200×1000/1000=200ms）。
- L353 等待阈值改用 `APP_LINK_PEEK_WAIT_MS`；同步更正 L41-L43 注释（去掉"@1000Hz"硬编码口径，改为宏推导说明）。
  - why：改扫频 END 频率后等待时长随 fs 自动推导，消除隐含 1kHz 假设。

### Fix6 — bsw_bfsk_mod.c

- SENDING 分支 while 循环前新增重锚：
  ```c
  /* 调度延迟 ≥2 比特周期时重锚起始时刻，拉长当前 bit 而非压缩 catch-up，
   * 保证后续每 bit 仍获得完整 period 空中时长（对端半周期测频容忍更长 bit） */
  if ((now_tick - s_ctx.bit_start_ms) >= (2U * period))
  {
      s_ctx.bit_start_ms = now_tick;
  }
  ```
  - why：延迟时真正"拉长帧"，避免 catch-up 段每 bit 空中压至 10ms 致对端错位。
  - 重锚后本轮 while 条件不成立（now-bit_start=0<period），当前 bit 延续完整 period，后续按 period 正常推进。

### Fix7 — bsw_log.c/.h + bsw_freq_storage.c + 格式修正

- **bsw_log.c**：新增静态 `osMutexId_t s_log_mutex`；`bsw_log_init` 创建（`osMutexNew`）；
  `bsw_log` 在 `mcal_uart_write` 前后 `osMutexAcquire(s_log_mutex, 短超时)/osMutexRelease`，
  获取失败则跳过本条（不阻塞业务）。新增 `#include "cmsis_os.h"`。
  - why：序列化跨任务打印，消除 HAL_BUSY 静默丢与字节交织。仅任务上下文调用，osMutex 安全。
  - 短超时取 20ms（单条 UART 发送 ~ms 级，正常 contention 极短）；获取失败丢弃避免阻塞。
- **bsw_log.h**：更正 L29-L32 线程安全注释（init 后内部互斥，任务上下文安全；ISR 仍禁用）。
- **bsw_freq_storage.c** L197：补 `\r\n`。
- **[MODULE] 前缀**：实施时 grep 核实 app_frame_handler/app_task/app_main 缺前缀的诊断日志，逐条补 `[MODULE]`。
  仅修确实缺前缀者，不动已有前缀日志。

## Assumptions & Decisions（假设与已定决策）

1. **Fix1 静默原语**：enable/disable 不再自带日志，失败可观测性由 app_remote_cmd 临界区外补 WARN 承担；
   其余调用点已有自身状态沿日志，不补。避免 ~20 处调用点扩散改动。
2. **Fix3 仅保护短窗口**：reset 480µs 低脉冲不关中断（越长越安全），仅 presence 采样窗 ~70µs 关中断；
   write/read 逐 slot ≤70µs。对解调影响有界（TIM1 CCR 锁存边沿，≤70µs ISR 延迟不丢 5ms 间隔边沿）。
3. **Fix2 临界区含 memcpy**：至多 256 字节 ~µs 级，有界可接受；overflow 检查一并纳入。
4. **Fix6 重锚拉长当前 bit**：对端半周期测频容忍更长 bit（测实际半周期），拉长不破坏解调；优于压缩 catch-up。
5. **Fix7 互斥短超时丢弃**：日志非关键路径，获取失败丢弃优于阻塞业务；20ms 超时远大于单条发送时长。
6. **参数漂移三项不动**：用户确认当前口径正确，后续讨论。
7. **不新增功能/不重构**：仅修已确认缺陷，保持现有架构与状态机不变。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`。每步改完即可编译，或全部改完整体编译。
2. **静态自检（grep）**：
   - bsw_adc_ringbuf.c：enable/disable 内无 `bsw_log`；init/deinit 日志保留。
   - app_remote_cmd.c：IDLE 分支 enable 返回值在临界区外判失败补 WARN；三处临界区内无 bsw_log 路径。
   - bsw_bfsk_demod.c：drain 游标读-拷-写 + overflow 检查包入 taskENTER_CRITICAL。
   - mcal_ow.c：write_bit/read_bit/reset 采样窗含 PRIMASK 保存恢复；reset 480µs 段不关中断。
   - app_msg_send.c：无 `(uint32_t *)&s_tx_buffer.packed_len`；两处用局部 uint32 接收。
   - app_link.c：L353 用 APP_LINK_PEEK_WAIT_MS；宏由 MCAL_SYS_CFG_ADC_FS_HZ 推导。
   - bsw_bfsk_mod.c：SENDING 含 ≥2P 重锚分支。
   - bsw_log.c：含 osMutex 创建/获取/释放；bsw_freq_storage.c:197 含 \r\n。
3. **数值核对**：Fix5 当前 200×1000/1000=200ms（与原行为一致）；Fix6 重锚阈值 2×200=400ms。
4. 本轮不做硬件在环；DS18B20 负载下稳定性、噪声监测期解调完整性、catch-up 重锚空中时长留待实机验证。