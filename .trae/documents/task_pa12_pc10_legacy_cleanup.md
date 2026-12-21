# PA12 / PC10 固件遗留初始化与驱动逻辑清理

## Summary（做什么 / 为什么）

硬件已取消两路控制：**PA12 继电器控制**（5V 母线改为硬件直供，见网表"5V直接供电接口"）与
**PC10 比较器电路使能**（COMP_EN / transfer_control）。引脚表已标"未用"，但固件仍保留初始化与驱动逻辑。
本轮把这些遗留**彻底清除**，并同步更新引脚表，使文档与固件一致：

1. **mcal_gpio**：删 `GPIO_PIN_RELAY` / `GPIO_PIN_COMP_EN` 编号宏与映射表项、PA12 / PC10 初始化块；
   **保留并迁移 GPIOA / GPIOC 端口时钟使能**（关键风险，见下）；其余编号连续重排 0..9。
2. **bsw_power_ctrl**：删 `POWER_CH_RELAY` 枚举 + 配置表项（原子同步，PA 顺移为 0）；
   删整段 `bsw_relay_*` 兼容层（全工程无调用方 = 死代码）。
3. **bsw_init**：删 `bsw_power_ctrl_on(POWER_CH_RELAY)` 上电调用；更正"5V 稳态"等过时注释。
4. **bsw_bfsk_demod**：删 `COMPARATOR_OPEN/CLOSE` 宏、两处调用、`mcal_gpio.h` include 及相关注释。
5. **main.h**：删 `Relay_Control_Pin / Relay_Control_GPIO_Port` 宏。
6. **工程收尾**：uvprojx 删残留 include 路径 `../../BSW/bsw_relay`；删陈旧产物 `bsw_relay.o/.crf/.d`。
7. **引脚表**：PA12 / PC10 行模式改"未配置"、电平/极性/固件引用改"—"、备注改"固件遗留已清理"。

**保留不动**：PC8（PA_POWER 功放电源）、PC7（AP_ERRO 故障检测）及全部初始化/驱动；
网络"中继"语义（`NODE_ROLE_RELAY`、`BSW_NODE_ADDR_RELAY_1`、app_link 等，与继电器硬件无关）。

**不动 .ioc（用户已确认）**：BFSK.ioc 仍配置 PA12/PC10 为输出，手工编辑需重排 Mcu.Pin 索引易出错，
且本工程实际不使用 `MX_GPIO_Init()`。风险记录见 Assumptions & Decisions 第 6 条。

## Current State Analysis（现状，已读代码确认）

### GPIO 层与时钟（关键风险）
- [mcal_gpio.h#L17-L28](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_gpio/mcal_gpio.h#L17-L28)：
  编号宏 `RELAY=0, AMP_EN=1, DS18B20=2, LED_LISTEN=3, LED_RESERVED=4, LED_LINK=5, LED_SCAN=6,
  LED_ERROR=7, AD9833_FSYNC=8, COMP_EN=9, PA_POWER=10, AP_ERRO=11`。
- [mcal_gpio.c#L17-L33](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_gpio/mcal_gpio.c#L17-L33)：
  `s_gpio_map[]` **指定下标初始化**（下标 = 编号宏），`GPIO_PIN_COUNT = sizeof(map)`（当前 12）；
  读写守卫 `pin >= COUNT || port == 0` 直接返回。
- [mcal_gpio.c#L51-L67](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_gpio/mcal_gpio.c#L51-L67)：
  PA12 初始化块（L51-58，含 `__HAL_RCC_GPIOA_CLK_ENABLE()` L52）；
  PC10 初始化块（L60-67，含 `__HAL_RCC_GPIOC_CLK_ENABLE()` L61）。
- **`__HAL_RCC_GPIOC_CLK_ENABLE()` 全应用代码仅 mcal_gpio.c:61 一处**（grep 确认，其余命中均为 HAL 库定义）。
  删 PC10 块若不迁移该时钟使能，**PC8 / PC7 / PC12 全部失效**。
- GPIOA 时钟另在 mcal_uart.c:48、mcal_dac.c:50、mcal_spi.c:23、mcal_adc.c:39、hal_msp.c:54 使能；
  但 DS18B20（PA2）经 [mcal_ow.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_ow/mcal_ow.c)
  调 `mcal_gpio_set_output_od/set_input/read/write` 动态切换，**mcal_ow 自身不使能 GPIOA 时钟**。
  启动顺序 [mcal_init.c#L20-L32](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_init/mcal_init.c#L20-L32)：
  clock → gpio → uart → …；[bsw_init.c#L36](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L36)
  ds18b20_init 在 uart 之后，当前依赖 uart 已开 GPIOA 才正常——属隐式顺序依赖，应显式保留。
- 全工程 `mcal_gpio_write/read/set_*` 调用**均用符号宏，无数字引脚实参**（grep 确认）→ 编号重排安全。

### 电源控制模块
- [bsw_power_ctrl.h#L34-L38](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_power_ctrl/bsw_power_ctrl.h#L34-L38)：
  `POWER_CH_RELAY=0 → POWER_CH_PA(=1) → POWER_CH_COUNT(=2)`。
- [bsw_power_ctrl.c#L37-L51](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_power_ctrl/bsw_power_ctrl.c#L37-L51)：
  `s_channel_config[POWER_CH_COUNT]` **顺序初始化**（数组下标 = 枚举值）：RELAY 表项 L38-43、PA 表项 L45-50。
  **删枚举必须与删表项原子同步**，否则 PA 配置错位。
- [bsw_power_ctrl.h#L111-L176](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_power_ctrl/bsw_power_ctrl.h#L111-L176)：
  兼容层 `BSW_RELAY_*` 宏 + `bsw_relay_active_t/ret_t` typedef + 6 个 `static inline bsw_relay_*` 函数。
  grep 确认**全工程无任何调用方**（死代码），且内部引用 `POWER_CH_RELAY`，删枚举后必编译失败 → 整段删除。
- `POWER_CH_RELAY` 唯一业务调用 = [bsw_init.c#L63](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L63)。
- `POWER_CH_PA` 调用方（**保留勿动**）：bsw_bfsk_mod.c L216/333/364、app_scan_listen.c L340/558/611、app_scan.c L145/171/234。
- init/on/off/set/toggle/get 全部经 `POWER_CH_COUNT` 遍历/校验 + 符号名访问，删通道后逻辑代码无需改动。

### 初始化序列
- [bsw_init.c#L62-L67](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L62-L67)：
  L62 注释"5V 母线上电" + L63 `bsw_power_ctrl_on(POWER_CH_RELAY)`；
  L65-67 ADC 注释"必须在 5V 稳态下开始，避免上电尖峰污染首个分析窗口"——继电器取消后 5V 常开，该时序假设过时。
- L34 注释"不依赖 5V 继电器"、L42-44 注释"管理继电器、功放等所有电源开关"提及继电器。

### 解调模块
- [bsw_bfsk_demod.c#L37-L44](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L37-L44)：
  L37 `#include "mcal_gpio.h"`（本文件唯一用途即比较器宏）；L42-44 `COMPARATOR_OPEN/CLOSE` 宏。
- 调用点仅 2 处：[L434-L435](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L434-L435)
  `_launch()` 内 `_reset_all` 后、`mcal_timer_ic_start` 前；
  [L447-L448](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L447-L448)
  `bsw_bfsk_demod_stop()` 内 `ic_stop` 后、`_reset_all(0)` 前。
- RX 启停门控由 `mcal_timer_ic_start/stop` + 状态机承担；比较器宏只是附加 PC10 电平控制，
  硬件已不用该引脚，**移除无功能影响**。init/start/run/ISR/drain 均不另操作比较器。
- 过时注释：.c L317"不关比较器"、.h L143"不关比较器"。
  .c L16/L120"一路比较器 + TIM1"是信号链架构描述（比较器电路仍在，仅取消 MCU 使能控制），**保留**。

### main.h / 工程文件 / 引脚表
- [main.h#L64-L65](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/main.h#L64-L65)：
  `Relay_Control_Pin GPIO_PIN_12` / `Relay_Control_GPIO_Port GPIOA`，仅 mcal_gpio.c:18 引用。
  位于 CubeMX "Private defines" 区（**非 USER CODE 保护区**）。
- [BFSK.ioc](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/BFSK.ioc) L74/77/131-134/173-176：
  PA12(Relay_Control)、PC10(transfer_control) 仍配置 GPIO_Output + Locked。本轮不动（用户确认）。
- [BFSK.uvprojx#L343](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/MDK-ARM/BFSK.uvprojx#L343)：
  IncludePath 含 `../../BSW/bsw_relay`（目录已不存在）；MDK-ARM/BFSK/ 下陈旧产物 bsw_relay.o/.crf/.d。
- 引脚表（只读核实当前状态）：PA12 = 第 11 行、PC10 = 第 22 行；
  E="未用"、F="推挽输出(固件遗留)"、I="Low"、J="Low(断开/关)"、K="高有效"、
  M="mcal_gpio.c / bsw_power_ctrl.c"、N="…固件仍保留…（遗留待清理）"。
  用户会主动重排/改写表格，**执行时按 B 列引脚名动态定位行，不硬编码行号**。

## Proposed Changes（逐文件 what/why/how）

### 1. mcal_gpio.h — 删编号宏 + 连续重排
- 删 L17 `GPIO_PIN_RELAY`、L26 `GPIO_PIN_COMP_EN`。
- 其余宏连续重排：`AMP_EN=0, DS18B20=1, LED_LISTEN=2, LED_RESERVED=3, LED_LINK=4, LED_SCAN=5,
  LED_ERROR=6, AD9833_FSYNC=7, PA_POWER=8, AP_ERRO=9`（注释随宏保留）。
- L4 文件注释"供继电器/功放/DS18B20 等使用" → "供功放/DS18B20/LED 等使用"。

### 2. mcal_gpio.c — 删表项/初始化块 + 迁移时钟使能
- 删 map L18 `[GPIO_PIN_RELAY]`、L27 `[GPIO_PIN_COMP_EN]`（指定下标随宏重排自动对齐）。
- 删 PA12 初始化块 L51-58、PC10 初始化块 L60-67（含注释）。
- **在 `mcal_gpio_init()` 开头（GPIO_InitStruct 声明后）新增端口时钟前导**：
  ```c
  /* 端口时钟使能：GPIOA（DS18B20/PA2，mcal_ow 动态切换模式）、
     GPIOC（PC8 功放电源 / PC7 故障检测 / PC12 故障 LED） */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  ```
  GPIOB/GPIOD 时钟使能留在原块不动（最小改动）。时钟使能宏幂等，与其他模块重复使能无害。
- PC8 / PC7 / PC12 / PB3-5 / PD2 初始化块**全保留**。`GPIO_PIN_COUNT` 随 map 自动变 10，守卫自适应。

### 3. bsw_power_ctrl.h — 删枚举 + 删兼容层 + 更正注释
- 删 L35 `POWER_CH_RELAY = 0,`；`POWER_CH_PA` 自动 = 0、`POWER_CH_COUNT` = 1。
- **整段删除 L111-176 兼容层**（分隔注释 + BSW_RELAY_* 宏 + typedef + 6 个 inline 函数）。
- 注释更正：L5"（继电器、功放、传感器供电等）"→"（功放等电源开关）"；删 L9 继电器硬件说明行；
  @usage 删 L18 继电器示例、L21 查询示例改用 `POWER_CH_PA`；L71/L80 @param"（POWER_CH_RELAY / POWER_CH_PA）"→"（POWER_CH_PA）"。

### 4. bsw_power_ctrl.c — 删表项（与枚举原子同步）
- 删 RELAY 表项 L38-43（含注释）；PA 表项成为下标 0，内容不变（`.gpio_pin = GPIO_PIN_PA_POWER`）。
- L4 注释"支持继电器、功放等"→"支持功放等"。
- init/on/off/set/toggle/get 逻辑代码**零改动**。

### 5. bsw_init.c — 删继电器上电 + 更正注释
- 删 L62-63（"5V 母线上电"注释 + `bsw_power_ctrl_on(POWER_CH_RELAY);`）。
- L65-67 ADC 注释改为：5V 母线由硬件直供常开（继电器已取消），ADC 启动不再依赖上电时序；
  保留"启动后约一个容量时长（512 点 / 1000Hz = 512ms）环形 buffer 一圈采样满，之后上层方可信任 snapshot()"。
- L34"3.3V 常开域供电，不依赖 5V 继电器"→"3.3V 常开域供电"。
- L42"管理继电器、功放等所有电源开关"→"管理功放等电源开关"；L43-44 安全上电说明保留（对 PA 仍成立）。
- ADC 启动位置不动（仍在外设初始化之后）。

### 6. bsw_bfsk_demod.c — 删比较器控制
- 删 L37 `#include "mcal_gpio.h"`（本文件无其他 mcal_gpio 用途，grep 确认）。
- 删 L42-44 宏块（分隔注释 + COMPARATOR_OPEN/CLOSE）。
- `_launch()`：删 L434-435（注释 + `COMPARATOR_OPEN();`），`_reset_all` 与 `mcal_timer_ic_start` 之间留一个空行。
- `bsw_bfsk_demod_stop()`：删 L447-448（注释 + `COMPARATOR_CLOSE();`），`ic_stop` 与 `_reset_all(0)` 之间留一个空行。
- L317 注释"不再置全局 DONE_ERR、不停 TIM1、不关比较器"→"不再置全局 DONE_ERR、不停 TIM1"。
- L16/L120 信号链架构注释保留。

### 7. bsw_bfsk_demod.h — 更正注释
- L143"缓冲满仅复位本流水线（不停 TIM1、不关比较器）"→"（不停 TIM1）"。

### 8. main.h — 删 Relay 宏
- 删 L64-65 `Relay_Control_Pin` / `Relay_Control_GPIO_Port`。
- 注意：该区域非 USER CODE 保护区，.ioc 仍含 PA12/PC10 配置；将来若用 CubeMX 重新生成，
  须先在 GUI 删除这两个引脚，否则宏被恢复（本轮不动 .ioc，用户已确认）。

### 9. BFSK.uvprojx — 删残留 include 路径
- L343 IncludePath 中删 `../../BSW/bsw_relay;` 一段，其余路径不动
  （含既有重复条目 mcal_dac/bsw_dac_wave，非本轮范围）。

### 10. 陈旧构建产物 — 删除
- 删 `MDK-ARM/BFSK/bsw_relay.o`、`bsw_relay.crf`、`bsw_relay.d`（模块已不存在）。

### 11. 引脚表 xlsx — 同步 PA12/PC10 行（用户已确认）
- 按 B 列引脚名动态定位 PA12/PC10 行（当前 11/22 行，不硬编码）。
- 两行统一改：F 模式"推挽输出(固件遗留)"→"未配置(空闲GPIO)"；I 初始电平 / J 上电默认 / K 有效极性 →"—"；
  M 固件引用 →"—"；N 备注 →"硬件已取消继电器控制，PA12 释放为空闲 GPIO；固件遗留已清理（无初始化/驱动）。" /
  "硬件已取消比较器使能控制，PC10 释放为空闲 GPIO；固件遗留已清理（无初始化/驱动）。"。
- E 状态保持"未用"；D 功能名、L 连接描述（已含"已取消"）不动。
- 检查"硬件设计要点"sheet 是否有"固件遗留待清理"类表述，有则同步更正。
- 保留用户现有格式（填充色 FF 前缀等），PC7/PC8 行不动。

## Assumptions & Decisions（假设与已定决策）

1. **GPIO 编号连续重排（而非留空洞）**：所有调用方均用符号宏（grep 确认无数字实参），map 指定下标初始化、
   COUNT=sizeof 自适应，重排消除死槽、语义更清晰，且完全局限于 mcal_gpio.h 一个文件。
2. **GPIOA/GPIOC 时钟使能保留并迁移至函数前导**：GPIOC 时钟全工程仅此一处，不迁移则 PC8/PC7/PC12 全失效；
   GPIOA 虽另有 uart/dac/spi/adc 使能，但 mcal_ow（DS18B20）自身不使能，显式保留避免隐式初始化顺序依赖。
3. **POWER_CH_RELAY 枚举与表项原子删除**：表为顺序初始化（下标=枚举值），单删一侧会错位。
   删后 PA=0、COUNT=1，调用方全用符号名不受影响。
4. **bsw_relay 兼容层整段删除**：全工程无调用方（死代码），且引用被删枚举，保留必编译失败。
5. **解调功能不受影响**：RX 门控由 TIM1 IC 启停 + 状态机承担；比较器电路硬件仍在（仅取消 MCU 使能），
   信号链架构注释（.c L16/L120）保留。
6. **.ioc 不动（用户确认）**：手工编辑需重排 Mcu.Pin 索引并改引脚计数，易出错；本工程不使用 MX_GPIO_Init。
   **风险记录**：将来用 CubeMX 重新生成代码前，须先在 GUI 删除 PA12(Relay_Control)/PC10(transfer_control)
   配置，否则 main.h 遗留宏与 GPIO 初始化会被恢复。
7. **PC8/PC7 及网络"中继"语义全保留**：静态自检用精确标识符匹配（GPIO_PIN_RELAY 等），
   不误伤 NODE_ROLE_RELAY / BSW_NODE_ADDR_RELAY_1 / app_link 中继逻辑。
8. **5V 母线现由硬件直供常开**（网表"5V直接供电接口"），bsw_init ADC"5V 稳态"时序假设过时，
   仅更正注释，ADC 启动位置与其余初始化顺序不变。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，必须 Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`（重点：无 POWER_CH_RELAY/GPIO_PIN_RELAY/COMP_EN 未定义、
   无 bsw_relay 残留引用、无 unused 告警）。
2. **静态自检（grep，02_MCU_Code 下 *.c/*.h）**：
   - 无 `GPIO_PIN_RELAY` / `GPIO_PIN_COMP_EN` / `POWER_CH_RELAY` / `bsw_relay` / `BSW_RELAY_` /
     `COMPARATOR_OPEN` / `COMPARATOR_CLOSE` / `Relay_Control` 残留。
   - mcal_gpio.c 仍含 `__HAL_RCC_GPIOA_CLK_ENABLE` 与 `__HAL_RCC_GPIOC_CLK_ENABLE`；
     PC8/PC7/PC12 初始化块仍在；无 GPIO_PIN_10(GPIOC) / GPIO_PIN_12(GPIOA) 初始化。
   - mcal_gpio.h 编号 0..9 连续（PA_POWER=8、AP_ERRO=9）；map 共 10 项。
   - bsw_power_ctrl.h 枚举仅 POWER_CH_PA=0 / COUNT=1；.c 表仅 1 项（GPIO_PIN_PA_POWER）。
   - bsw_init.c 无继电器调用；bsw_bfsk_demod.c 无 mcal_gpio.h include。
   - uvprojx IncludePath 无 bsw_relay；MDK-ARM/BFSK/ 无 bsw_relay.* 产物。
   - POWER_CH_PA 调用方（bsw_bfsk_mod / app_scan_listen / app_scan）未被改动。
3. **引脚表核对**：只读 dump PA12/PC10 行，确认 F/I/J/K/M/N 已更新、E 仍"未用"；PC7/PC8 行未变。
4. 本轮不做硬件在环；.ioc 不动。