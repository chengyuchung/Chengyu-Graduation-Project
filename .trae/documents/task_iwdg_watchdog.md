# 中危4 — 启用 IWDG 独立看门狗（实施计划，待批准）

## Summary（做什么 / 为什么）

全工程当前**没有任何看门狗**（IWDG/WWDG 均未启用）。所有致命故障出口都是死循环：
NMI/HardFault/MemManage/BusFault/UsageFault（`stm32l4xx_it.c`）、`Error_Handler`（`main.c`，关中断死循环）、
`configASSERT`（`FreeRTOSConfig.h`，关中断死循环）。一旦跑飞，井下无人值守节点将**永久挂死**，只能人工断电重启。

本计划启用 **IWDG 独立看门狗**作为最后一道安全网：
- 由 **LSI 内部低速时钟**驱动，独立于主时钟/中断/调度器，即使关中断死循环也能复位。
- **喂狗点放在 FreeRTOS idle hook**：正常工况 idle 频繁运行→频繁喂狗；任何"关中断死循环 / 饿死 idle 的忙等"都会停止喂狗→超时复位。
- 超时取 **~2s**（标称），远大于全工程最长合法非让出阻塞段（~120ms），**正常工况绝不会误复位**。
- **DBGMCU 调试冻结**：调试器 halt 内核时冻结 IWDG，开发期断点调试不会触发复位。
- 故障出口死循环**保持不动**，由 IWDG 被动复位（~2s 恢复），避免在故障上下文里打印带来二次风险（最小改动）。

**核心安全论证**：超时 ~2s（LSI 容差后最短 ~1.82s） vs 最长合法忙等 <500ms（保守）→ **>3.6× 裕量**；
典型工况忙等 ≤~120ms → **>15× 裕量**。tickless idle 用 `__wfi()`（Sleep 模式，IWDG 继续计数），
每次睡前 idle hook 已喂狗，单次睡眠 ≤~10ms，远小于超时。**无任何正常工况误复位路径**。

**本轮不动**：故障出口死循环（靠 IWDG 被动复位）；栈溢出钩子（上一轮已实现 log+主动复位，比 IWDG 更快）；
低危5/低危6（范围外）。

## Current State Analysis（现状，已读代码确认）

### 看门狗与故障出口
- 全工程 grep `IWDG/WWDG`：仅 `stm32l4xx_hal_conf.h` 中**被注释**的模块开关
  [stm32l4xx_hal_conf.h#L57](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/stm32l4xx_hal_conf.h#L57) `/*#define HAL_IWDG_MODULE_ENABLED   */`，
  无任何 IWDG 初始化/喂狗代码。
- 故障出口全死循环：[stm32l4xx_it.c#L29-L52](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_it.c#L29-L52)
  NMI/HardFault/MemManage/BusFault/UsageFault 均 `while(1){}`；
  [main.c#L60-L64](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/main.c#L60-L64) `Error_Handler` = `__disable_irq(); while(1){}`；
  [FreeRTOSConfig.h#L125](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/FreeRTOSConfig.h#L125) `configASSERT` = `taskDISABLE_INTERRUPTS(); for(;;);`。
- 栈溢出钩子已主动复位：[freertos.c#L62-L71](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/freertos.c#L62-L71)
  `taskDISABLE_INTERRUPTS()` + `bsw_log` + `NVIC_SystemReset()`（上一轮已修，本轮不动）。

### FreeRTOS 配置与 idle / tickless
- [FreeRTOSConfig.h#L61](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/FreeRTOSConfig.h#L61) `configUSE_IDLE_HOOK = 0`（需改 1）。
- [FreeRTOSConfig.h#L75](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/FreeRTOSConfig.h#L75) `configUSE_TICKLESS_IDLE = 1`。
  idle 任务静态分配（[freertos.c#L86-L97](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/freertos.c#L86-L97)，栈 `configMINIMAL_STACK_SIZE`=256 word）。
  `PreSleepProcessing/PostSleepProcessing` 为 `__weak` 空体（[freertos.c#L74-L84](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/freertos.c#L74-L84)）。
- tickless 端口实现 [port.c#L587-L600](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/port.c#L587-L600)：
  `configPRE_SLEEP_PROCESSING`（空）后 `xModifiableIdleTime>0` → **`__wfi()`**（Sleep 模式，非 Stop）。
  **Sleep 模式下 LSI/IWDG 继续计数**，任意中断唤醒；睡眠时长 = 距下个任务唤醒的 tick 数。
- 三任务均 `osPriorityNormal` + 周期 `osDelay`：Sensor 100ms / Cmd 10ms / Fsm 10ms
  （[app_task.c#L51-L99](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.c#L51-L99)）。
  → 正常工况下个任务唤醒 ≤~10ms，**单次 tickless 睡眠 ≤~10ms**；idle hook 每轮 idle 循环都执行（睡前喂狗）。

### 时钟 / LSI / DBGMCU
- [mcal_clock.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_clock/mcal_clock.c) 仅配 HSI+PLL→80MHz、PLLSAI1→ADC，**未启用 LSI**。
- [stm32l4xx_hal_conf.h#L141](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/stm32l4xx_hal_conf.h#L141) `LSI_VALUE = 32000U`。
- HAL IWDG 源码存在但**未加入 Keil 构建**：`Drivers/STM32L4xx_HAL_Driver/Src/stm32l4xx_hal_iwdg.c` 不在 uvprojx 文件列表。
  [stm32l4xx_hal_iwdg.c#L187-L188](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Drivers/STM32L4xx_HAL_Driver/Src/stm32l4xx_hal_iwdg.c#L187-L188)
  `HAL_IWDG_Init` 内 `__HAL_IWDG_START` 注释明确 **"LSI is turned on automatically"**（启动 IWDG 自动开 LSI），
  随后写 PR/RLR、等 SR 更新（带 `HAL_GetTick` 超时）、退出前自动 reload。`HAL_IWDG_Refresh` = 写 KR=0xAAAA（快寄存器写，无等待）。
- DBGMCU 冻结宏可用：[stm32l4xx_hal.h#L310-L312](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Drivers/STM32L4xx_HAL_Driver/Inc/stm32l4xx_hal.h#L310-L312)
  `__HAL_DBGMCU_FREEZE_IWDG()` = `SET_BIT(DBGMCU->APB1FZR1, DBGMCU_APB1FZR1_DBG_IWDG_STOP)`。
  L4 的 DBGMCU 无需显式时钟使能（rcc 头无 DBGMCU_CLK_ENABLE，冻结宏直接写寄存器即可）。
- 寄存器定义齐全（`stm32l476xx.h`）：`IWDG_KR_KEY`、`IWDG_PR_PR_2`(=/64)、`RCC_CSR_LSION/LSIRDY`、`DBGMCU_APB1FZR1_DBG_IWDG_STOP`(bit12)。
- **全工程无 Stop/Standby 使用**（grep `HAL_PWR_EnterSTOP/STANDBY` 无命中，仅电压调节 Scale1）。节点不进深度睡眠，IWDG 不会在无人喂狗的深睡态下空转。

### 初始化顺序（决定 IWDG 启动点）
- [main.c#L31-L44](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/main.c#L31-L44)：`HAL_Init()` → `app_main_init()` → `osKernelStart()`。
- [app_main.c#L78-L91](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_main/app_main.c#L78-L91)：`app_main_init` =
  `mcal_init_all()` → `bsw_init_all()` → `app_init_all()` → `bsw_log(boot)` → `app_task_create_all()`，随后 main 调 `osKernelStart()`。
- [bsw_init.c#L25-L77](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L25-L77)：含 DS18B20 init（1-Wire 复位 ~2ms）、
  BMP280 init（I2C 读，挂死时最坏数×100ms）、DAC/ADC ringbuf init（启动 DMA，非阻塞）等。**这些潜在慢初始化都在调度器启动前完成**。
  → 把 IWDG 启动放在 `app_main_init` **最末尾**（`app_task_create_all()` 之后），可保证所有慢初始化完成后才开狗，**杜绝启动期 boot-loop**。

### 最长合法非让出阻塞段（喂狗间隔上界论证）
idle 仅在**三任务全部阻塞（osDelay）**时运行。任一任务持续就绪（忙等）期间 idle 不运行。各任务最长连续忙等：
- **Flash 擦写**（[bsw_freq_storage.c#L106-L125](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L106-L125)）：
  `HAL_FLASHEx_Erase` 擦 1 页（Bank2 page255），轮询忙等。STM32L4 页擦除 typ ~22ms / max ~40ms；+2 次 doubleword 编程（~µs 级）。**≈40ms**。
  Flash 互斥 `osMutexWait(osWaitForever)`（[L202-L208](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L202-L208)）是**阻塞让出**，等锁期间 idle 可运行，不饿死 idle。
- **I2C 传输**（[mcal_i2c.c#L16,L86-L113](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_i2c/mcal_i2c.c#L16)）：`HAL_I2C_Mem_*` 轮询忙等，超时 `MCAL_I2C_XFER_TIMEOUT_MS=100ms`（上一轮已修）。**≤100ms**。
- **日志**（[bsw_log.c#L30-L52](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_log/bsw_log.c#L30-L52) → [mcal_uart.c#L122-L128](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_uart/mcal_uart.c#L122-L128)）：
  `HAL_UART_Transmit(HAL_MAX_DELAY)` 轮询忙等，128B@115200 ≈ **11ms**。
- **DS18B20**：上一轮已改非阻塞两相位，`trigger()`/`get_result()` 仅 ~2-5ms 位带忙等；750ms 转换等待由 app 层 `osDelay` 让出，**不忙等**。
- **解调/LBT/调制推进**：ADC DMA + 中断驱动，计算量小，无长忙等。

→ 单任务最长连续忙等 ≈ Sensor 的 I2C 挂死 100ms + DS18B20 ~7ms + log ~11ms ≈ **120ms**。
三任务时间片轮转（1ms），idle 在"三任务同时阻塞"时即运行；即使最坏链式叠加，保守上界 **<500ms**。

## Proposed Changes（逐文件 what/why/how，共 7 文件，0 新文件，1 处 uvprojx 插入）

> 放置决策：IWDG 函数**并入现有 `mcal_clock` 模块**（LSI/时钟域，已在 IncludePath 与 MCAL 构建组内），
> 避免新建模块带来的 3 处 uvprojx 改动（IncludePath + MCAL 组 + Drivers 组）。仅 HAL IWDG 源需加入 Drivers 组（1 处机械插入）。
> 函数名用 `mcal_iwdg_*`（外设名清晰），在 `mcal_clock.c/.h` 内以独立小节注释标明共置原因。

### 1. stm32l4xx_hal_conf.h — 启用 HAL IWDG 模块
- L57 `/*#define HAL_IWDG_MODULE_ENABLED   */` → `#define HAL_IWDG_MODULE_ENABLED`（去注释）。
- 使 `stm32l4xx_hal.h` 包含 `stm32l4xx_hal_iwdg.h`，暴露 `IWDG_HandleTypeDef`/`HAL_IWDG_Init`/`HAL_IWDG_Refresh`/`IWDG_PRESCALER_64`/`IWDG_WINDOW_DISABLE`。

### 2. BFSK.uvprojx — 把 HAL IWDG 源加入构建（1 处插入）
- 在 `Drivers/STM32L4xx_HAL_Driver` 组 `</Files>`（L654）前插入：
  ```xml
  <File>
    <FileName>stm32l4xx_hal_iwdg.c</FileName>
    <FileType>1</FileType>
    <FilePath>../Drivers/STM32L4xx_HAL_Driver/Src/stm32l4xx_hal_iwdg.c</FilePath>
  </File>
  ```
- 与同组其它 HAL 源格式完全一致（机械插入，改后重读校验 XML 配对）。**不改 IncludePath、不改 MCAL 组**。

### 3. mcal_clock.h — 新增 IWDG 配置宏 + 接口声明
- 新增小节（中文注释，Allman 无关宏）：
  ```c
  /* ========== IWDG 独立看门狗（LSI 驱动，系统安全网；共置时钟域模块） ==========
   * 超时 = 预分频 × 重装载 / LSI。标称 LSI=32kHz：64 × 1000 / 32000 = 2.0s。
   * LSI 有容差（保守按 ±10%）：最短 64×1000/35200 ≈ 1.82s，最长 ≈ 2.22s。
   * 远大于全工程最长合法忙等（保守 <500ms，典型 ~120ms），正常工况不误复位。 */
  #define MCAL_IWDG_PRESCALER        IWDG_PRESCALER_64   /* /64 → tick=2ms@32kHz */
  #define MCAL_IWDG_RELOAD           1000U               /* 重装载值（≤4095） */
  ```
- 声明（带 doxygen 中文文档：启动后不可停、首喂由 idle hook 承担、调试冻结）：
  ```c
  void mcal_iwdg_init(void);      /* 启动 IWDG（自动开 LSI）+ 调试冻结 + 立即喂狗；须在全部初始化完成后调用 */
  void mcal_iwdg_refresh(void);   /* 喂狗（快寄存器写），由 idle hook 周期调用 */
  ```

### 4. mcal_clock.c — 实现 IWDG 启动 / 喂狗
- 新增文件作用域静态句柄：`static IWDG_HandleTypeDef s_hiwdg;`（注释：IWDG 仅一个实例，句柄需持久供 refresh 用）。
- `mcal_iwdg_init()`：
  ```c
  void mcal_iwdg_init(void)
  {
      /* 调试器 halt 内核时冻结 IWDG，避免开发期断点触发复位（正常运行仍计数） */
      __HAL_DBGMCU_FREEZE_IWDG();

      s_hiwdg.Instance       = IWDG;
      s_hiwdg.Init.Prescaler = MCAL_IWDG_PRESCALER;
      s_hiwdg.Init.Reload    = MCAL_IWDG_RELOAD;
      s_hiwdg.Init.Window    = IWDG_WINDOW_DISABLE;   /* 禁用窗口，任意时刻可喂 */

      /* HAL_IWDG_Init 内部启动 IWDG（自动开 LSI）、写 PR/RLR、等 SR 更新、退出前 reload。
       * 一旦启动不可软件停止（仅复位可停）。失败进 Error_Handler（IWDG 尚未起，安全）。 */
      if (HAL_IWDG_Init(&s_hiwdg) != HAL_OK)
      {
          Error_Handler();
      }
      /* 立即喂狗，确保从启动到 idle 首喂之间计数器为满量程 */
      mcal_iwdg_refresh();
  }
  ```
- `mcal_iwdg_refresh()`：
  ```c
  void mcal_iwdg_refresh(void)
  {
      /* 快寄存器写（KR=0xAAAA），无阻塞，可在 idle hook 安全调用 */
      HAL_IWDG_Refresh(&s_hiwdg);
  }
  ```
- `Error_Handler` 已在本文件 `extern` 声明（L15），复用。`IWDG`/`__HAL_DBGMCU_FREEZE_IWDG` 经 main.h→stm32l4xx_hal.h 可用。

### 5. app_main.c — 在全部初始化完成后启动 IWDG
- include 段加 `#include "mcal_clock.h"`。
- `app_main_init()` 末尾（`app_task_create_all();` 之后、函数结束前）加：
  ```c
  /* 所有 MCAL/BSW/APP 初始化与任务创建已完成，最后启动看门狗：
   * 慢初始化（BMP280 I2C / DS18B20）均在开狗前结束，杜绝启动期误复位。
   * 随后 main 调 osKernelStart → idle 运行 → idle hook 首喂（间隔 ms 级 << 2s）。 */
  mcal_iwdg_init();
  ```
- 不改 main.c（保持其精简职责）；app_main_init 本就是顶层 boot 编排（已直接调 mcal_init_all），此处调 MCAL 函数与既有模式一致。

### 6. FreeRTOSConfig.h — 启用 idle hook
- L61 `#define configUSE_IDLE_HOOK  0` → `1`。使 idle 任务每轮循环调用 `vApplicationIdleHook`。

### 7. freertos.c — 实现 idle hook 喂狗
- USER CODE Includes 段加 `#include "mcal_clock.h"`。
- USER CODE 4 段（栈溢出钩子之后）新增：
  ```c
  void vApplicationIdleHook(void)
  {
      /* idle 运行 = 三任务均阻塞让出 = 系统正常。在此喂狗：
       * 任何关中断死循环（HardFault/Error_Handler/configASSERT）或饿死 idle 的忙等
       * 都会使 idle 不再运行 → 停止喂狗 → IWDG ~2s 超时复位。
       * tickless 睡前本钩子已执行，单次 WFI 睡眠 ≤~10ms << 超时，不会误复位。 */
      mcal_iwdg_refresh();
  }
  ```
- 钩子签名 `void vApplicationIdleHook(void)` 与 FreeRTOS 原型一致；idle 任务静态栈 256 word 足够（仅一次快寄存器写）。

## Assumptions & Decisions（假设与已定决策）

1. **超时 ~2s（预分频 /64 + 重装载 1000）**：标称 2.0s；LSI 保守 ±10% 后最短 ~1.82s。
   vs 最长合法忙等保守 <500ms（>3.6× 裕量）、典型 ~120ms（>15× 裕量）。**正常工况无误复位路径**。
   不取更短超时（如 500ms）以免压缩裕量；不取更长（如 8s）以免故障恢复过慢。2s 是恢复速度与裕量的平衡。
2. **喂狗点 = idle hook**（而非各任务循环或专用任务）：
   - 同时覆盖"关中断死循环"（idle 永不运行）与"开中断忙等饿死 idle"（idle 得不到调度）两类致命故障。
   - 正常 osDelay 让出时 idle 频繁运行→频繁喂狗；tickless 睡前已喂，单次睡眠 ≤~10ms。
   - `HAL_IWDG_Refresh` 为快寄存器写，idle 上下文安全。
   - **诚实边界**：idle-hook 喂狗**无法**检测"所有任务永久阻塞但 idle 仍运行"的死锁，或"任务活着但业务逻辑卡死仍 osDelay"。
     本工程三任务为周期 osDelay 循环，唯一阻塞 IPC 是 Flash 互斥（持锁者仅做有界擦写即释放，无嵌套阻塞），
     **不存在 idle 空转喂狗的现实死锁路径**；主要致命故障（HardFault/assert/Error_Handler）均被覆盖，栈溢出已主动复位。
3. **故障出口死循环保持不动**：由 IWDG 被动复位（~2s 恢复）。不在 HardFault 等上下文加打印（栈可能已损坏，打印有二次风险）。
   井下无人值守节点 ~2s 复位恢复可接受。栈溢出钩子上一轮已 log+主动复位（更快），本轮不动。
4. **DBGMCU 调试冻结**：`__HAL_DBGMCU_FREEZE_IWDG()` 使调试器 halt 时 IWDG 停计数，开发期断点/单步不会复位；
   正常运行（无 halt）IWDG 照常计数。无需 DBG_STOP/STANDBY（工程不进 Stop/Standby）。
5. **IWDG 启动点 = app_main_init 最末尾**：所有慢初始化（BMP280 I2C 最坏数×100ms、DS18B20）完成后才开狗，
   启动到 idle 首喂间隔 ms 级 << 2s，**杜绝 boot-loop**。软件启动（HAL_IWDG_Init，不改选项字节），一旦启动不可停（仅复位可停）。
6. **LSI 由 HAL_IWDG_Init 自动开启**（HAL 源码注释确认），无需单独使能 LSI；IWDG 独立于主时钟，主时钟异常也能复位。
7. **共置 mcal_clock 而非新建模块**：避免新建模块的 3 处 uvprojx 改动（IncludePath/MCAL 组/Drivers 组），
   仅 HAL IWDG 源加入 Drivers 组（1 处机械插入）。IWDG 属 LSI/时钟域，共置语义可接受，独立小节注释标明。
8. 低危5（'i' 命令越界读）/低危6（临界区内打印）本轮范围外，不引入额外改动。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，必须 Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','C:\Users\hp\AppData\Local\Temp\bfsk_build.log' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`（重点：HAL_IWDG_MODULE_ENABLED 生效、hal_iwdg.c 链接成功、
   `vApplicationIdleHook` 强定义链接成功、无 IWDG 宏重定义）。
2. **静态自检（grep）**：
   - `stm32l4xx_hal_conf.h` L57 `#define HAL_IWDG_MODULE_ENABLED` 已去注释。
   - uvprojx Drivers 组含 `stm32l4xx_hal_iwdg.c`，XML `<File>`/`</Files>` 配对完整。
   - `FreeRTOSConfig.h` `configUSE_IDLE_HOOK 1`。
   - `freertos.c` 含 `vApplicationIdleHook` 且调 `mcal_iwdg_refresh`；include `mcal_clock.h`。
   - `mcal_clock.c/.h` 含 `mcal_iwdg_init/refresh`、`MCAL_IWDG_PRESCALER=IWDG_PRESCALER_64`、`MCAL_IWDG_RELOAD=1000`、`__HAL_DBGMCU_FREEZE_IWDG`。
   - `app_main.c` 末尾调 `mcal_iwdg_init()`（在 `app_task_create_all()` 之后）。
3. **数值核对**：64×1000/32000=2.0s 标称；LSI ±10% → [1.82s, 2.22s]；最短 1.82s > 保守忙等上界 500ms（3.6×）。
4. **整体复查**：确认故障出口/栈溢出钩子未被改动；tickless `__wfi` 路径未受影响；无 Stop/Standby 引入；
   三任务周期与优先级未变；Flash 互斥/I2C 超时/DS18B20 非阻塞等上一轮修复未回退。
5. 本轮不做硬件在环；低危5/6 不动。
```