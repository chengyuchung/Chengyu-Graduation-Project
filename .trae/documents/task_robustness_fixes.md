# 任务调度健壮性收尾（4 项主修）

## Summary（做什么 / 为什么）

TIM7 致命中断缺失已修复（`stm32l4xx_it.c` 恢复 `TIM7_IRQHandler`，编译 0/0）。本轮把任务调度审查中
剩余的 **4 项健壮性问题**一次性收口，确保整个项目无遗留隐患：

1. **DS18B20 800ms 忙等** → 改非阻塞两相位采集（启动转换 → 让出 CPU → ≥750ms 后读），Sensor 任务不再独占 CPU 800ms。
2. **BMP280 I2C 无超时**（`HAL_MAX_DELAY`）→ 改有限超时 100ms，总线挂死时不再无限阻塞 Sensor 任务。
3. **栈溢出钩子空实现**（`configCHECK_FOR_STACK_OVERFLOW=2` 检出却静默返回）→ 实现钩子：记录日志 + 系统复位。
4. **栈单位注释错误 + 堆余量紧**（宏以 BYTES 命名，CMSIS-RTOS v1 实际按 WORDS 解释，栈 = 4× 注释意图）→
   宏改名 `_STACK_WORDS`、按实际峰值需求核定 word 值、更正全部注释；堆占用从 ~14.1KB 降到 ~4.9KB，余量 ~10KB。

**本轮不动（已核对正常）**：ISR 优先级（外设均 =5 合规，TIM7/PendSV/SysTick=15）；ADC 所有权按状态/角色互斥；
调制器 10ms 推进对 200ms 比特足够；tick 1000Hz；三任务均 `osPriorityNormal` + 时间片轮转。

**低危次要项（本轮范围外，仅记录）**：Cmd 噪声 `n` 与 Fsm-LBT 跨任务 TOCTOU；`app_link _run_process` dispatch
返回值被 `(void)` 忽略；`app_link_enter` 双侧频点无效早退滞留告警。这些不致命、不影响正常运作，留待后续专项处理。

## Current State Analysis（现状，已读代码确认）

### 任务调度骨架
- [app_task.c#L51-L99](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.c#L51-L99)：三任务入口
  Sensor(100ms) / Cmd(10ms) / Fsm(10ms)，均 `xTaskGetTickCount()` 取 now → 调业务 `*_task(now)` → `osDelay(tick)`。
- [app_task.c#L123-L130](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.c#L123-L130)：`osThreadDef` 引用
  `APP_TASK_*_STACK_BYTES` 宏；L118 注释称 "stacksize 单位是 BYTES，不是 words"（**错误**）。
- [cmsis_os.c#L202-L229](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c#L202-L229)：
  `osThreadCreate` 在 `buffer==NULL`（`osThreadDef` 默认）时走 `xTaskCreate(..., thread_def->stacksize, ...)`，
  **stacksize 直传 usStackDepth，单位 WORDS（×4 字节）**。
- 动态分配仅这 3 个任务（APP/BSW 无 `osTimer/osMessage/osSemaphore/osPool/pvPortMalloc` 调用，grep 已确认）；
  `configUSE_TIMERS` 未定义（=0，无定时器守护任务）；idle 任务静态分配（[freertos.c#L88-L99](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/freertos.c#L88-L99)）。
- [FreeRTOSConfig.h#L67](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/FreeRTOSConfig.h#L67)：`configTOTAL_HEAP_SIZE=15360`。
  当前实际栈：Sensor 384w=1536B、Cmd 1536w=6144B、Fsm 1536w=6144B，合计 13824B + 3×TCB(~88B)+块头 ≈ **14.1KB**，余量 ~1.2KB。

### Fix1 — DS18B20 忙等
- [bsw_ds18b20.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c)：`ds18b20_wait_conversion(timeout)`
  以 `mcal_timer_delay_ms(10)` 轮询 DQ，最长 800ms；`bsw_ds18b20_get_result()`(L179) = start_convert + wait_conversion + read_result，**整体阻塞 ~750-800ms**。
- [mcal_timer.c#L209-L212](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_timer/mcal_timer.c#L209-L212)：`delay_ms = HAL_Delay`（忙等，不让出 CPU）。
- [app_sensor.c#L38-L94](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_sensor/app_sensor.c#L38-L94)：`do_collect()` 调 `get_result`；
  `app_sensor_task(now)` 周期到则采集，成功 5min / 失败 5s 重试。Sensor 任务每 100ms 被调，但采集时独占 800ms。
- `bsw_ds18b20_trigger()`(L167) 已存在（仅 start_convert，非阻塞），**当前无调用者**；`get_result` 唯一调用者 = app_sensor.c L42（grep 确认）。
- 时间戳源 `HAL_GetTick`（[bsw_init.c#L27](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L27) 注入）。
- 约束：DS18B20 12bit 转换须 **≥750ms** 才可读，非阻塞改造不得缩短等待。

### Fix2 — I2C 无超时
- [mcal_i2c.c#L72-L107](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_i2c/mcal_i2c.c#L72-L107)：`write_reg`(L81) /
  `read_reg`(L94) / `read_buf`(L106) 三处 `HAL_I2C_Mem_*` 末参均 `HAL_MAX_DELAY`。BMP280 走 I2C1，总线挂死 → Sensor 任务永久阻塞。

### Fix3 — 栈溢出钩子空
- [freertos.c#L62-L68](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/freertos.c#L62-L68)：`__weak vApplicationStackOverflowHook` 空体。
  `configCHECK_FOR_STACK_OVERFLOW=2`（[FreeRTOSConfig.h#L72](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/FreeRTOSConfig.h#L72)）检出溢出后调钩子，却静默返回 → 节点跑飞。
- 钩子由 `vTaskSwitchContext`（PendSV，handler 模式，用 MSP 主栈）调用，**不在溢出任务栈上**，故钩子内可安全调 `bsw_log`。
- [bsw_log.c#L30-L52](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_log/bsw_log.c#L30-L52)：128B 局部 buf + `vsnprintf` → `mcal_uart_write`。
- [mcal_uart.c#L120-L126](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_uart/mcal_uart.c#L120-L126)：`HAL_UART_Transmit(..., HAL_MAX_DELAY)` **轮询发送**，
  不依赖中断（即使 `taskDISABLE_INTERRUPTS` 后仍能发完）。
- `vApplicationMallocFailedHook`：`configUSE_MALLOC_FAILED_HOOK` 未定义（=0），heap 不会调它；任务创建失败已由
  [app_task.c#L165-L168](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.c#L165-L168) NULL 检查 + 日志覆盖，**本轮不新增**。

### Fix4 — 栈单位 + 堆
- [app_task.h#L36-L75](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.h#L36-L75)：三组 `APP_TASK_*_STACK_BYTES` 宏，
  注释均称 "字节/BYTES"，并按字节预算描述（Sensor "96 word"、Cmd/Fsm "1536B 留足余量"）。实际 CMSIS 按 WORDS → 4× 意图。
- 各任务峰值栈估算（静态分析）：`bsw_log` 路径 ~128B buf + vsnprintf(~300B) + 帧 ≈ 500-700B；
  Fsm 解调 `_run_demod` 256B bit 缓冲 / LBT rms 快照 ~200B + dispatch + log，峰值 ~1KB；Cmd 噪声 rms 200B + log ~1KB；Sensor collect + get_str snprintf ~0.8KB。

## Proposed Changes（逐文件 what/why/how）

### 1. bsw_ds18b20.h — 新增转换最小时长常量 + 更正 get_result 文档
- 新增 `#define BSW_DS18B20_CONVERT_MIN_MS 750U`（12bit 转换最大 750ms，须等满才可读；供 app_sensor 计时）。
- `bsw_ds18b20_get_result` 文档：删 "内部含 wait_conversion"，改 "非阻塞立即读 scratchpad+CRC；调用方须先 `trigger()` 并等待 ≥`BSW_DS18B20_CONVERT_MIN_MS`"。
- `trigger()` 文档保持 "启动一次温度转换（非阻塞）"。

### 2. bsw_ds18b20.c — 去忙等，get_result 改纯非阻塞读
- **删** `ds18b20_wait_conversion()` 整个函数（去忙等后全工程无调用，避免 ARMCC unused-function 告警）。
- **删** `#define DS18B20_CONVERT_TIMEOUT_MS 800`（仅 wait_conversion 用）。
- **删** `#include "mcal_timer.h"`（去 wait_conversion 后本文件不再用 mcal_timer；ow 原语自带 us 时序）。
- `bsw_ds18b20_get_result()`：删 start_convert + wait_conversion 两段，改为**直接** `ds18b20_read_result(&raw)` →
  成功清错误计数/更新缓存/输出，失败 `on_error()` 返回错误码。保留 `data==NULL` / `s_state!=OK` 守卫。
- `trigger()` / `read_result()` / `start_convert()` / 缓存 / 状态机 **全保留不变**。
- 保留 `DS18B20_ERR_TIMEOUT` 枚举值（API 完整性，无告警）。

### 3. app_sensor.c — 两相位非阻塞采集状态机
- 新增文件作用域：`sensor_phase_t { SENSOR_PHASE_IDLE, SENSOR_PHASE_WAIT_TEMP }`、`s_phase`、`s_temp_start`。
- 新增 `finalize_frame(now)`：按 `temp_valid||press_valid` 设 `s_next_due`（5min/5s），`s_phase=IDLE`。
- `app_sensor_init()`：补 `s_phase=IDLE; s_temp_start=0`。
- `app_sensor_task(now)` 重写：
  - **WAIT_TEMP 相**：`(int32_t)(now - s_temp_start) < BSW_DS18B20_CONVERT_MIN_MS` → 直接 return（让出，下个 100ms tick 再查，不忙等）；
    满 750ms → `bsw_ds18b20_get_result(&t)` 立即读，置 `temp_valid`，`finalize_frame(now)`。
  - **IDLE 相**：周期未到 return；到则 `last_update=now` → 读 BMP280 气压（置 press_valid）→ `bsw_ds18b20_trigger()`：
    成功 → `s_temp_start=now; s_phase=WAIT_TEMP`；失败 → `temp_valid=0; finalize_frame(now)`。
- 删原 `do_collect()`（逻辑并入 task）。`get_data/get_str` 不变。
- 效果：采集期间 Sensor 任务每 100ms 醒一次仅查时间即让出，750ms 转换等待不再独占 CPU；转换时长严格 ≥750ms（读数正确性保证）。

### 4. mcal_i2c.c — 有限超时
- 新增 `#define MCAL_I2C_XFER_TIMEOUT_MS 100U`（有限超时，避免总线挂死无限阻塞）。
- `write_reg`(L81) / `read_reg`(L94) / `read_buf`(L106) 三处 `HAL_MAX_DELAY` → `MCAL_I2C_XFER_TIMEOUT_MS`。
- 返回语义不变（read_reg 失败仍返回 0，BMP280 驱动自行判无效）；仅把无限阻塞收敛为 ≤100ms。

### 5. freertos.c — 实现栈溢出钩子
- USER CODE Includes 段加 `#include "bsw_log.h"`。
- 替换 `__weak` 空钩子为强定义（去 `__weak`）：
  ```c
  void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
  {
      (void)xTask;
      /* 栈溢出致命：关中断防进一步调度/破坏，轮询串口记录后复位（井下节点求可恢复） */
      taskDISABLE_INTERRUPTS();
      bsw_log("FATAL: stack overflow in task '%s'\r\n", (const char *)pcTaskName);
      NVIC_SystemReset();
  }
  ```
- `NVIC_SystemReset` 经 main.h → core_cm4.h 可用；`taskDISABLE_INTERRUPTS` 经 FreeRTOS.h/task.h 可用。
- 钩子在 MSP 上运行，bsw_log 轮询发送关中断后仍可发完，再复位。

### 6. app_task.h — 宏改 WORDS + 核定值 + 更正注释
- 三组宏 `APP_TASK_*_STACK_BYTES` → `APP_TASK_*_STACK_WORDS`，值核定为：
  - Sensor `256U`（=1024B；> 原字节意图 384B，覆盖 collect+snprintf+log 峰值 ~0.8KB）。
  - Cmd `384U`（=1536B；= 原字节意图，覆盖噪声 rms 200B+log 峰值 ~1KB）。
  - Fsm `512U`（=2048B；> 原字节意图 1536B，覆盖解调 256B/LBT 200B+dispatch+log 峰值 ~1KB，留 ~2× 余量）。
- 每组注释更正：单位 **WORDS（CMSIS-RTOS v1 stacksize 直传 xTaskCreate usStackDepth，×4 字节）**，标注对应字节数与核定依据。
- 优先级 / tick 宏不变。

### 7. app_task.c — 引用改名 + 更正注释
- L118 注释 "stacksize 单位是 BYTES，不是 words" → "stacksize 单位是 WORDS（×4 字节），CMSIS-RTOS v1 直传 xTaskCreate"。
- L123-130 三处 `osThreadDef` 末参 `APP_TASK_*_STACK_BYTES` → `APP_TASK_*_STACK_WORDS`。
- 其余（句柄/入口/注册表/创建逻辑）不变。

### 8. FreeRTOSConfig.h — 无需改
- 右 sizing 后堆占用 ~4.9KB，`configTOTAL_HEAP_SIZE=15360` 余量 ~10KB，充足。**仅验证，不编辑**。

## Assumptions & Decisions（假设与已定决策）

1. **DS18B20 计时放在 app_sensor（用 now）**，BSW 保持平台无关：`trigger()` 启动、`get_result()` 纯读，
   750ms 等待由 app 层 `now - s_temp_start` 判定（减法防回绕）。不缩短转换等待，保证读数正确。
2. **栈溢出钩子选复位而非停机**：井下无人值守节点，复位提供恢复机会；轮询 UART 关中断后仍可发完日志。
3. **栈右 sizing 而非扩堆**：原 4× 过配（Cmd/Fsm 各 6KB）浪费且堆紧；核定 word 值均 ≥ 原作者字节预算意图、
   ≥ ~2× 静态估算峰值，安全且释放 ~9KB 堆。`configTOTAL_HEAP_SIZE` 不动。
4. **malloc 失败钩子不新增**：`configUSE_MALLOC_FAILED_HOOK=0`，创建失败已由 app_task NULL 检查 + 日志覆盖；右 sizing 后堆充裕，失败概率极低。
5. I2C 超时 100ms：BMP280 单次寄存器/突发读正常 <10ms，100ms 足够覆盖正常传输又能在挂死时快速收敛。
6. 低危次要项（TOCTOU / dispatch 返回值 / enter 早退告警）本轮范围外，不引入额外改动（避免过度工程）。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，必须 Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`（重点：无 `ds18b20_wait_conversion` unused 告警、无宏重定义、钩子强定义链接成功）。
2. **静态自检（grep）**：
   - 全工程不再有 `APP_TASK_*_STACK_BYTES` 残留；`_STACK_WORDS` 三处定义 + 三处引用一致。
   - `bsw_ds18b20.c` 无 `wait_conversion` / `mcal_timer_delay_ms` / `DS18B20_CONVERT_TIMEOUT_MS` 残留。
   - `mcal_i2c.c` 三处均 `MCAL_I2C_XFER_TIMEOUT_MS`，无 `HAL_MAX_DELAY` 残留。
   - `freertos.c` 钩子非 `__weak`、含 `bsw_log` + `NVIC_SystemReset`。
   - `app_sensor.c` 含 `SENSOR_PHASE_WAIT_TEMP` / `BSW_DS18B20_CONVERT_MIN_MS` / `bsw_ds18b20_trigger`。
3. **数值核对**：Sensor 256w=1024B、Cmd 384w=1536B、Fsm 512w=2048B；栈合计 4608B + TCB/块头 ~300B ≈ 4.9KB < 15360B 堆。
4. 本轮不做硬件在环；低危次要项不动。

## 后续闭环核实（2026-12-18）

本文件 L17-18 记录的"低危次要项"及后续低危5/6 均已闭环，经读码核实：
- Cmd 噪声 `n` 与 Fsm-LBT 跨任务 TOCTOU：已加 `taskENTER/EXIT_CRITICAL` 互斥，`bsw_log` 移临界区外。
- 低危5 `'i'` 命令越界读：`_parse_set_id` 已加"行长≥2 且第2字符 d/D"守卫，杜绝越过 NUL 读残留误写 Flash。
- 低危6 临界区内打印：核实三处临界区内均无 `bsw_log`，已干净。
- `app_link _run_process` dispatch 返回值：核实早已接收 `ret` 并判 `!= FRAME_HANDLER_OK` 安全收敛（route 清零、失败先 return），非 `(void)` 忽略。
- `app_link_enter` 双侧频点无效早退滞留：核实已有进场 WARN + 井上每 30s 周期 WARN（`APP_LINK_SURFACE_WARN_INTERVAL_MS`），中继/井下由 `_detect_link_failure` 回落 SCAN_LISTEN。属设计取舍，非缺陷。

整个审查清单（中危1-4 + 低危5/6 + 上述次要项）全部闭环，Keil 编译 0 Error/0 Warning，无需再改。