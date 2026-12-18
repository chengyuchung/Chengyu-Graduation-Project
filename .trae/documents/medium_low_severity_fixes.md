# 中低危问题修复（USART1 自恢复 / 握手门禁 / 井上频对告警 / BMP280 离线 / DS18B20 ERR 恢复）

## Summary（做什么 / 为什么）

三项高危（继电器 PA12 / Flash Bank2 / DS18B20 init 调用）已修复并编译 0/0（见 high_severity_fixes.md）。
本轮收口该文档"本轮不动"段记录的 **5 个中低危问题**，并把 task_robustness_fixes.md 记录的 3 个低危项中
可顺带解决的 2 项一并处理：

1. **USART1 无 ErrorCallback** → IT 接收遇 ORE（阻塞错误）被 HAL 中止后无人重装 → **串口接收永久停摆**，
   上位机命令全部失效直至复位。补 `HAL_UART_ErrorCallback` 清标志 + 重装接收。
2. **握手 WAIT_ASK 业务帧无门禁** → app_scan_listen 在 WAIT_ASK_FREQ_PAIR 子阶段收到**任意**帧，
   只要 dispatch 后 send 缓冲有 pending 就推进到 SEND_FREQ_PAIR → LINKED。业务帧（QUERY/CONTROL）
   排队回复即触发**假建链**。改为仅当收到真正的 FREQ_PAIR 握手帧且 dispatch 成功才推进。
3. **井上双频对失效无恢复/无告警** → 井上（hard_id=0）无上行，`_detect_link_failure` 恒返 NONE；
   下行频对作废后井上滞留 LINKED 且解调未启动，仅 enter 时一次性 WARN，运行期无检测无提醒。
   补运行期下行失效周期告警（串口）+ 修正 enter 早退路径 LED 未置 LINKED。恢复路径=上位机重发 SCAN（既有，已验证可用）。
4. **BMP280 无离线计数** → `mcal_i2c_read_buf` 返回 void，read 恒返 OK，文件头声称的"连续失败→离线"未实现。
   read_buf 改返回 int；BMP280 加连续失败计数（≥3 置 ERR 离线），ERR 态仍尝试读取作恢复探测，成功自动回 OK。
5. **DS18B20 ERR 态无恢复路径** → on_error 连续 3 次失败置 ERR 后，trigger/get_result 门禁 `s_state!=OK` 恒返 -1，
   仅 init 能清 ERR。改 trigger 门禁允许 ERR 态作恢复探测，成功清 ERR 回 OK；app_sensor 既有 5s 快重试驱动自愈。

**顺带解决的 2 个低危项**（task_robustness_fixes.md 记录）：
- `_run_process` dispatch 返回值被 `(void)` 忽略：app_link 侧上一轮已修；本轮 app_scan_listen WAIT_ASK 改为检查 ret。
- `app_link_enter` 双侧频点无效早退滞留告警：并入 Fix3（LED 修正 + 运行期周期告警）。

**本轮不动（记录在案）**：Cmd 噪声 `n` 与 Fsm-LBT 跨任务 TOCTOU——需 ADC 所有权重设计，影响有限，留待专项。

## Current State Analysis（现状，已读代码确认）

### Fix1 — USART1 无 ErrorCallback
- [mcal_uart.c#L146-L158](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_uart/mcal_uart.c#L146-L158)：
  仅有 `HAL_UART_RxCpltCallback`（收满 1 字节→写环形缓冲→重装 Receive_IT）。**全工程无 `HAL_UART_ErrorCallback` 强实现**
  （grep 确认仅 HAL 弱定义 [stm32l4xx_hal_uart.c#L2735](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Drivers/STM32L4xx_HAL_Driver/Src/stm32l4xx_hal_uart.c#L2735) 空体）。
- HAL 错误语义 [stm32l4xx_hal_uart.c#L2395-L2453](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Drivers/STM32L4xx_HAL_Driver/Src/stm32l4xx_hal_uart.c#L2395-L2453)：
  非 DMA 接收下 **ORE 属阻塞错误** → `UART_EndRxTransfer`（禁 RXNEIE/EIE、RxState=READY、RxISR=NULL）→ 调 ErrorCallback。
  FE/NE 为非阻塞（清标志后继续收），但噪声常伴随 ORE 走阻塞路径。
- 后果：ORE 后接收被中止，弱 ErrorCallback 空体不重装 → `s_rx_byte` 不再更新 → `mcal_uart_rx_getc` 恒 -1 →
  上位机串口命令永久失效。ISR 入口 [stm32l4xx_it.c#L96-L99](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_it.c#L96-L99) 正常调 HAL_UART_IRQHandler。
- 接收目标 `s_rx_byte`（[L30](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_uart/mcal_uart.c#L30)），句柄 `s_huart1`。

### Fix2 — 握手 WAIT_ASK 业务帧无门禁
- 握手帧 ID：`PROTO_TYPE_ASK=0x2`、`PROTO_ASK_FREQ_PAIR=0xB`（[bsw_proto.h#L161](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_proto/bsw_proto.h#L161)、[#L226](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_proto/bsw_proto.h#L226)）。
  扫频方广播与监听方回复**共用**该 (type,msg_num)；帧字段 `frame.type_info.type / .msg_num`（[bsw_proto.h#L423-L432](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_proto/bsw_proto.h#L423-L432)）。
- frame_handler 已按子阶段门禁：[app_frame_handler.c#L905-L911](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L905-L911)
  NODE_SCAN_LISTEN 下仅 `LISTEN_PHASE_WAIT_ASK_FREQ_PAIR` 接收 FREQ_PAIR，否则拒；接受后回 FREQ_PAIR（[#L994-L1001](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L994-L1001)）经 send_ack 排队。
- **缺陷在 app_scan_listen `_run_wait_ask_freq_pair`**：收到任意帧 → `(void)dispatch` → 仅凭 `app_msg_send_has_pending()`
  就 `try_start` + `_set_phase(SEND_ASK_FREQ_PAIR)`。业务帧（如 dst=本机 的 QUERY_TEMP_PRESS）被 dispatch 接受并排队业务回复 →
  has_pending=true → 误推进 → TX 完成上报 SCAN_LISTEN_EVENT_LINKED → **假建链**。
- 对照：app_scan 侧 `_run_wait_freq_pair` 以 `s_ctx.link_ready`（仅 FREQ_PAIR 接受回调置位）门禁，**已安全**，本轮不改。
- dispatch 返回类型 `frame_handler_ret_t`，成功 `FRAME_HANDLER_OK=0`（[app_frame_handler.h#L53](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_frame_handler/app_frame_handler.h#L53)）。

### Fix3 — 井上双频对失效无恢复/无告警
- 井上 hard_id=0：has_uplink=false、has_downlink=true。`_detect_link_failure` 对井上恒返 LINK_EVENT_NONE（无上行可失效）。
- 下行频对作废路径：app_scan `_abandon_scan`（扫频放弃）调 `app_msg_freq_clear_downlink()` → 回 LINKED。
- `app_link_enter`：双侧频对均无效时 log WARN + **早退**（不启动解调、**未置 LED_STATE_LINKED**，LED 滞留 SCAN 态）。
- 运行期：井上下行作废后滞留 LINKED，解调未启动（聋），无周期检测/告警；上位机查询超时但无明确诊断提示。
- 恢复路径既有且可用：上位机串口下发 SCAN order → `app_node_fsm_on_scan_order(1)`（has_downlink 按地址判定，与频点锁定无关）→
  NODE_SCAN 重新扫频建链。**本轮不引入自发 SCAN**（遵守集中扫频控制：节点禁止自发 NODE_SCAN）。
- 频对权威源 API：`app_msg_freq_downlink()` / `app_msg_freq_is_locked(p)`（[app_msg_freq.h#L185-L197](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_freq/app_msg_freq.h#L185-L197)）。

### Fix4 — BMP280 无离线计数
- [mcal_i2c.c#L103](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_i2c/mcal_i2c.c#L103)：`mcal_i2c_read_buf` 返回 **void**；
  声明 [mcal_i2c.h#L53](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_i2c/mcal_i2c.h#L53)。I2C 超时已限 100ms（上一轮），但失败不上抛。
- 调用者仅 bsw_bmp280.c 两处：init 读校准（L205）、read 读 6 字节原始（L234）。grep 确认无其他调用者 → 改返回类型安全。
- bsw_bmp280.c 文件头声称"连续失败计数→自动标记离线"，**实际无 s_consec_err、read 恒返 OK**（init 成功后）。
- 对照 DS18B20 已有 `s_consec_err` + `BSW_DS18B20_MAX_CONSEC_ERR=3` + on_error 置 ERR 模式。

### Fix5 — DS18B20 ERR 态无恢复路径
- bsw_ds18b20.c：`on_error()` 连续 3 次失败置 `BSW_DS18B20_ERR`；`trigger()`/`get_result()` 门禁 `s_state != OK → return -1`。
  仅 `bsw_ds18b20_init()` 清 ERR。ERR 后 trigger 恒 -1 → 无自愈。
- app_sensor.c 两相位非阻塞采集（IDLE/WAIT_TEMP，≥750ms）：trigger 失败 → temp_valid=0 → finalize 按失败置 5s 快重试。
  **既有 5s 重试节奏天然适合驱动 trigger 恢复探测**，无需改 app_sensor。

## Proposed Changes（逐文件 what/why/how）

### 1. mcal_uart.c — 补 HAL_UART_ErrorCallback（清标志 + 重装接收）
- 在 `HAL_UART_RxCpltCallback` 之后新增强实现：
  ```c
  /* USART1 错误回调：ORE 等阻塞错误会被 HAL 中止接收（RxState=READY），
   * 必须在此清错误标志并重装单字节中断接收，否则串口接收永久停摆。
   * 非阻塞错误（FE/NE）时接收仍在进行，Receive_IT 返回 HAL_BUSY 无副作用。 */
  void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
  {
      if (huart == &s_huart1)
      {
          __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                                       UART_CLEAR_PEF | UART_CLEAR_FEF);
          huart->ErrorCode = HAL_UART_ERROR_NONE;
          (void)HAL_UART_Receive_IT(huart, &s_rx_byte, 1);
      }
  }
  ```
- 不改 RxCpltCallback / 环形缓冲 / 发送路径。
- 效果：ORE 后自动重装接收，串口命令链路自恢复；丢字节由协议 CRC + 重传兜底。

### 2. app_scan_listen.c — WAIT_ASK 仅握手帧才推进（检查帧类型 + dispatch ret）
- `_run_wait_ask_freq_pair` 收帧分支改为：
  ```c
  proto_frame_t frame;
  if (app_msg_receive_take_frame(&frame) == PROTO_ERR_OK)
  {
      /* 仅真正的 FREQ_PAIR 握手帧才推进建链；业务帧即便排队回复也不得假建链 */
      bool is_freq_pair = (frame.type_info.type == PROTO_TYPE_ASK)
                       && (frame.type_info.msg_num == PROTO_ASK_FREQ_PAIR);
      frame_handler_ret_t ret = app_frame_handler_dispatch(&frame, now_tick, NULL);
      if (is_freq_pair && (ret == FRAME_HANDLER_OK) && app_msg_send_has_pending())
      {
          (void)app_msg_send_try_start();
          _set_phase(LISTEN_PHASE_SEND_ASK_FREQ_PAIR, now_tick);
      }
  }
  return SCAN_LISTEN_EVENT_NONE;
  ```
- 业务帧在 WAIT_ASK 期间排队的残留回复，待真正 FREQ_PAIR 到达时由 send_ack 覆盖通道覆盖（既有机制），无副作用。
- 不改 frame_handler（其子阶段门禁已正确）、不改 app_scan 侧（link_ready 门禁已安全）。
- 效果：杜绝业务帧假建链；顺带检查 dispatch 返回值（低危项收口）。

### 3. app_link.c — 井上下行失效周期告警 + enter 早退置 LED
- **enter 早退修正**：`app_link_enter` 双侧频对无效早退分支，在 return 前置 `bsw_led_set_state(LED_STATE_LINKED)`
  （LED 只指示主状态，频点无效不改变主状态 LINKED 的指示）。
- **运行期告警**：新增文件作用域 `static uint32_t s_surface_dn_warn_tick = 0;` +
  宏 `APP_LINK_SURFACE_WARN_INTERVAL_MS 30000U`。在 `app_link_run`（或 `_detect_link_failure` 井上分支）：
  井上 && state==LINKED && `!app_msg_freq_is_locked(app_msg_freq_downlink())` 时，
  若 `(now - s_surface_dn_warn_tick) >= APP_LINK_SURFACE_WARN_INTERVAL_MS` →
  `bsw_log` WARN "[LINK] 井上下行频对失效，请下发 SCAN 重建" + 更新 s_surface_dn_warn_tick。返回 LINK_EVENT_NONE（滞留 LINKED，串口可控）。
- 不引入自发 SCAN；恢复仍由上位机 SCAN order 驱动（既有路径）。
- 效果：井上下行失效有周期串口诊断提示，LED 正确指示 LINKED；上位机可据此重发 SCAN 恢复。

### 4. mcal_i2c.h / mcal_i2c.c — read_buf 返回 int
- `mcal_i2c_read_buf` 签名 `void` → `int`（0=成功，-1=失败），与 write_reg/read_reg 返回约定一致。
- 实现：`HAL_I2C_Mem_Read(..., 100ms)` 返回 HAL_OK → 0，否则 -1。更新 .h 声明 + 文档注释。
- 仅 bsw_bmp280.c 两处调用，随 Fix5 一并适配。

### 5. bsw_bmp280.h / bsw_bmp280.c — 连续失败离线计数 + ERR 态恢复探测
- .h 新增 `#define BSW_BMP280_MAX_CONSEC_ERR 3U`；read() 文档改"连续失败≥3 置 ERR 离线；ERR 态仍尝试读取，成功自动恢复 OK"。
- .c 新增 `static uint8_t s_consec_err = 0;`。
- `bsw_bmp280_read()`：
  - UNINIT 守卫保留（return -1）。
  - **ERR 态不再拦截**（作为恢复探测继续读）。
  - `mcal_i2c_read_buf(...) != 0` → `s_consec_err++`；`>= BSW_BMP280_MAX_CONSEC_ERR` → `s_state=ERR`；return -1。
  - 成功 → `s_consec_err=0; s_state=OK;`（从 ERR 自愈）→ 补偿计算 → return 0。
- init()：校准 read_buf 改检查返回值，失败置 ERR（保留既有全 00/FF 校准校验）。
- 文件头注释更正：删"read 恒返 OK / HAL_MAX_DELAY"错误描述，写明离线计数 + 自动恢复。
- 效果：BMP280 总线故障/掉线连续 3 次→离线（press_valid=0 降级）；设备恢复后下次 read 探测成功自动回 OK。

### 6. bsw_ds18b20.h / bsw_ds18b20.c — trigger 允许 ERR 态恢复探测
- `bsw_ds18b20_trigger()` 门禁 `s_state != OK` → `s_state == UNINIT`（放行 OK 与 ERR）。
  start_convert 成功 → `s_consec_err=0; s_state=OK;`（清 ERR 自愈）；失败 → on_error()（既有计数/置 ERR）。
- `get_result()` 门禁 `s_state != OK` **保持不变**（仅健康态读数）。
- .h trigger() 文档补"ERR 态允许触发作为恢复探测，成功自动清 ERR 回 OK"。
- app_sensor.c **不改**（既有 5s 快重试驱动 trigger 探测）。
- 效果：DS18B20 临时故障置 ERR 后，5s 重试 trigger 探测；传感器恢复即自动回 OK 出温度，无需复位/重 init。

## Assumptions & Decisions（假设与已定决策）

1. **USART1 ErrorCallback 重装安全**：阻塞错误后 RxState=READY，Receive_IT 成功重装；非阻塞错误时 RxState=BUSY_RX，
   Receive_IT 返回 HAL_BUSY 无副作用。ISR 上下文与 RxCpltCallback 同优先级，s_rx_byte 无竞态。
2. **握手门禁只认 FREQ_PAIR 帧**：扫频广播与监听回复共用 (PROTO_TYPE_ASK, PROTO_ASK_FREQ_PAIR)，
   以此二元组 + dispatch ret + has_pending 三重门禁，业务帧无法假建链。frame_handler 子阶段门禁不动。
3. **井上不引入自发 SCAN**：遵守集中扫频控制设计；修复=检测+周期告警+LED 修正，恢复由上位机 SCAN order 驱动（既有可用路径）。
4. **BMP280/DS18B20 恢复探测复用既有重试节奏**：BMP280 由 app_sensor 每周期 read 探测；DS18B20 由 5s 快重试 trigger 探测。
   不新增定时器/任务，避免过度工程。
5. **read_buf 改返回类型影响面已核实**：仅 bsw_bmp280.c 两处调用，无其他模块依赖 void 签名。
6. **Cmd 噪声 TOCTOU 本轮不动**：需 ADC 所有权重设计，影响有限，记录留待专项。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，必须 Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`（重点：read_buf 签名变更无残留 void 调用、ErrorCallback 强实现覆盖弱定义）。
2. **静态自检（grep）**：
   - mcal_uart.c 含 `HAL_UART_ErrorCallback` 强实现 + Receive_IT 重装；无遗漏。
   - app_scan_listen.c WAIT_ASK 分支含 `is_freq_pair` + `ret == FRAME_HANDLER_OK` 门禁；无裸 has_pending 推进。
   - app_link.c enter 早退分支含 LED_STATE_LINKED；运行期含井上下行失效周期告警。
   - mcal_i2c.h/.c read_buf 返回 int；bsw_bmp280.c 含 s_consec_err + BSW_BMP280_MAX_CONSEC_ERR + ERR 态探测恢复。
   - bsw_ds18b20.c trigger 门禁为 `s_state == UNINIT`（放行 ERR），成功清 ERR；get_result 门禁不变。
3. 本轮不做硬件在环；ORE 自恢复/假建链杜绝/井上告警/传感器离线自愈留待实机验证。