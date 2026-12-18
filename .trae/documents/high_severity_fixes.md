# 三项高危问题修复（继电器 / Flash 存储 / DS18B20）

## Summary（做什么 / 为什么）

全工程审计发现的 **3 个高危问题**，按危害顺序一次性修复：

1. **继电器 PA12 从未配置为输出** → `mcal_gpio_init()` 遗漏 PA12，引脚保持复位模拟态，
   `bsw_power_ctrl` 写 ODR 无法到达引脚 → 继电器永不吸合 → **5V 总线（外设供电）永远无法上电**。
2. **Flash 擦除 Bank/页号错误** → `Banks=FLASH_BANK_1 + Page=511` 实际擦除 **Bank1 页255（0x0807FE00）**，
   而写入目标是 **Bank2 页255（0x080FFE00）** → 擦错页（代码区尾部隐患）+ 目标页未擦除 →
   **第二次保存起 PGSERR，频点/地址掉电持久化失效**。
3. **`bsw_ds18b20_init()` 全工程无调用** → 状态恒 `UNINIT`，`trigger()/get_result()` 被状态门禁拦截恒返 -1 →
   **温度永久无效（T-NA）**。

**本轮不动**：审计发现的中低危项（USART1 无 ErrorCallback、握手 WAIT_ASK 业务帧无门禁、
井上双频对失效无恢复、BMP280 无离线计数、DS18B20 ERR 态无恢复路径等）记录在案，留待后续专项。
DS18B20 非阻塞两相位采集（上一轮 Fix1）已完成，本轮不重复改动。

## Current State Analysis（现状，已读代码确认）

### Fix1 — 继电器 PA12 未配置为输出

- [mcal_gpio.c#L43-L91](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_gpio/mcal_gpio.c#L43-L91)：
  `mcal_gpio_init()` 只配置 PC10/PC8/PC12、PB3/PB4/PB5、PD2，**无 PA12**。
- [mcal_gpio.c#L45](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_gpio/mcal_gpio.c#L45)：
  注释声称 "CubeMX MX_GPIO_Init() 已完成所有引脚初始化"，但 grep 全工程 `MX_GPIO_Init` **仅出现在这条注释里**，
  工程中不存在该函数（main.c 无 CubeMX GPIO 初始化）→ 注释是错误前提，PA12 实际无人配置。
- [main.h#L64-L65](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/main.h#L64-L65)：
  `Relay_Control_Pin = GPIO_PIN_12`、`Relay_Control_GPIO_Port = GPIOA`。
- [bsw_power_ctrl.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_power_ctrl/bsw_power_ctrl.c)：
  init/on/off 全部只经 `mcal_gpio_write()` 写 ODR，无任何引脚模式配置。
  STM32L4 复位后 GPIO MODER 为模拟态，**ODR 写入不驱动引脚** → 继电器永不吸合。
- 引脚表（`01_Docs/02_design/STM32L476VGT3_引脚使用情况表.xlsx`）：PA12 推挽输出、高有效、
  NPN 驱动 → 继电器 → 5V 总线供电；上电默认 Low（断开），外设初始化完成后才闭合。
- 时钟注意：`mcal_gpio_init()` 是 [mcal_init.c#L23](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_init/mcal_init.c#L23)
  第 2 步，早于 uart/adc/dac（它们各自使能 GPIOA 时钟），故 PA12 配置块**必须自行使能 GPIOA 时钟**。

### Fix2 — Flash 擦除 Bank/页号错误

- [bsw_freq_storage.c#L19-L27](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L19-L27)：
  注释 "每页 2KB，共 512 页"、`FREQ_STORAGE_PAGE_NUM = 511U`；
  [L96](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L96)
  `Banks = FLASH_BANK_1`，注释 "STM32L476 只有一个 Bank"（**错误**）。
- 器件事实：STM32L476VG（1MB）出厂默认 **DBANK=1 双 Bank**：Bank1 = 0x08000000~0x0807FFFF，
  Bank2 = 0x08080000~0x080FFFFF，每 Bank 256 页、每页 2KB。
  `FREQ_STORAGE_ADDR = 0x080FFE00` = **Bank2 页255**（全局页号 511）。
- HAL 行为证据 [stm32l4xx_hal_flash_ex.c#L551-L588](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Drivers/STM32L4xx_HAL_Driver/Src/stm32l4xx_hal_flash_ex.c#L551-L588)：
  L476 分支下 `Banks=FLASH_BANK_1` → 清 BKER（选 Bank1）；`PNB = Page & 0xFF = 511 & 0xFF = 255`
  → 实际擦除 **Bank1 页255 = 0x0807FE00**，与写入目标 0x080FFE00 不符。
- 后果链：① 擦错页——0x0807FE00 位于代码区尾部（scatter 文件代码区覆盖全 1MB），代码增长越过 512KB 即毁代码；
  ② Bank2 目标页从未被擦——出厂 Flash 全 0xFF 时**首次保存侥幸成功**，第二次保存向未擦除页编程 →
  **PGSERR，save_all 返回 -1，持久化失效**（本机地址/频点掉电丢失）。
- [stm32l4xx_hal_conf.h#L196](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/stm32l4xx_hal_conf.h#L196)：
  `USE_FULL_ASSERT` 关闭，`IS_FLASH_PAGE(511)` 断言不会拦截非法页号。
- [BFSK.sct](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/MDK-ARM/BFSK/BFSK.sct)：
  代码区 0x08000000 起 1MB；当前代码量远小于 512KB，Bank2 末页作配置区安全。

### Fix3 — bsw_ds18b20_init 无调用点

- 声明 [bsw_ds18b20.h#L79](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.h#L79)、
  定义 [bsw_ds18b20.c#L124-L134](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c#L124-L134)
  （内部 `mcal_ow_reset()` 存在性检测，成功置 OK、失败置 ERR）；grep 全工程**无任何调用点**。
- [bsw_init.c#L27](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L27)：只注入 tick，未调 init
  → `s_state` 恒 `BSW_DS18B20_UNINIT`。
- 门禁：[trigger L143](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c#L143)、
  [get_result L159](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c#L159)
  均 `s_state != OK → return -1` → [app_sensor.c#L112](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_sensor/app_sensor.c#L112)
  trigger 恒失败 → 温度永久无效。
- 供电事实（引脚表 + 硬件设计要点）：DS18B20 外部 4.7kΩ 上拉到 **3.3V 常开域**，不依赖 5V 继电器
  → init 可放在继电器闭合之前（与 BMP280 相同模式，[bsw_init.c#L36](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L36)）。
- 依赖就绪：`mcal_ow_reset()` 用 `mcal_timer_delay_us`（TIM2，mcal 第 5 步）+ GPIOA 时钟
  （mcal_uart 第 3 步已使能）；`bsw_init_all()` 执行时 MCAL 已全部就绪。
- 头文件约定（[bsw_ds18b20.h#L62](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.h#L62)）：
  tick 源须在 `bsw_ds18b20_init()` **之前**注入 → 调用点放在两条 `set_tick_source` 之后。

## Proposed Changes（逐文件 what/why/how）

### 1. mcal_gpio.c — 补 PA12 推挽输出配置 + 更正误导注释

- `mcal_gpio_init()` 内（`GPIO_InitStruct` 声明后、PC10 块前）新增 PA12 块，模式与 PC8/PC10 完全一致：
  ```c
  /* PA12（继电器控制，5V 总线）：推挽输出低，上电默认断开（安全上电） */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitStruct.Pin   = GPIO_PIN_12;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
  ```
- L45 注释更正为：本工程无 CubeMX 生成的 `MX_GPIO_Init()`，所有输出引脚在此手动初始化（默认低，安全上电）。
- 文件头 L4 `@note` 同步更正（"复用 CubeMX 已配置的 GPIO" → 手动初始化）。
- **不改 bsw_power_ctrl.c**：引脚模式配置归 MCAL（与 PC8/PC10 既有分工一致），power_ctrl 只管逻辑开关 + ODR 写入。
- 效果：`bsw_power_ctrl_on(POWER_CH_RELAY)`（bsw_init.c L43）写高电平真正到达 PA12 → 继电器吸合 → 5V 上电。

### 2. bsw_freq_storage.c — Bank2 + Bank 内页号 255

- 配置注释块（L19-L22）更正为双 Bank 布局说明：每 Bank 256 页 × 2KB；配置区 = Bank2 最后一页
  （Bank2 内页号 255，全局页号 511，地址 0x080FFE00）；HAL 擦除按 **Bank 内页号**寻址。
- `FREQ_STORAGE_PAGE_NUM 511U` → 改名 `FREQ_STORAGE_BANK_PAGE_NUM 255U`（名字自文档化，防止再误用全局页号）。
- `_erase_config_page()`：`Banks = FLASH_BANK_2`（删 "只有一个 Bank" 错误注释）；`Page = FREQ_STORAGE_BANK_PAGE_NUM`。
- 新增编译期地址一致性检查（沿用本文件既有 `freq_config_size_check` 静态断言模式）：
  ```c
  /* Bank2 基址 + Bank 内页号×页大小 必须等于配置区地址，防止 Bank/页号/地址再次漂移 */
  typedef char freq_storage_addr_check[
      (0x08080000U + FREQ_STORAGE_BANK_PAGE_NUM * FREQ_STORAGE_PAGE_SIZE
       == FREQ_STORAGE_ADDR) ? 1 : -1];
  ```
- `FREQ_STORAGE_ADDR` 计算式、读取路径、版本门禁、save/load 逻辑**全不动**。
- 效果：擦除与写入同页（0x080FFE00），重复保存不再 PGSERR；不再触碰 Bank1 代码区尾部。

### 3. bsw_init.c — tick 注入后调用 bsw_ds18b20_init

- 在两条 `set_tick_source` 之后新增：
  ```c
  /* DS18B20 初始化（1-Wire 复位存在性检测；3.3V 常开域供电，不依赖 5V 继电器）
   * 失败不阻断启动：模块置离线态，app_sensor 按温度无效降级处理 */
  (void)bsw_ds18b20_init();
  ```
- 其余初始化顺序与参数**全不动**（符合本文件 "顺序与参数必须保持原样" 约束，仅补缺失调用）。
- 效果：传感器在位时 `s_state=OK` → trigger/get_result 放行 → app_sensor 两相位采集正常出温度。

## Assumptions & Decisions（假设与已定决策）

1. **DBANK=1（出厂默认双 Bank）**：L476VG 1MB 器件默认值，工程内无选项字节修改代码。
   若未来烧写 DBANK=0（单 Bank 512 页），本修复需重新评估——已在注释中写明前提。
2. **继电器修复放 mcal_gpio_init 而非 power_ctrl**：MCAL 拥有引脚模式配置权（PC8/PC10 同模式），
   BSW power_ctrl 保持纯逻辑，不引入跨层 GPIO 配置。
3. **DS18B20 init 放继电器闭合之前**：硬件上拉到 3.3V 常开域（引脚表已确认），与 BMP280 同模式；
   init 失败仅降级（ERR 离线态）不阻断启动，与 BMP280 失败语义一致。
4. **不新增 ERR 态恢复路径**：现有状态机 ERR 后无 re-init 属设计局限，但超出本轮三项范围，记录为后续候选。
5. **中低危项不动**（USART1 ErrorCallback、握手门禁、双频对恢复、BMP280 离线计数等），避免过度工程。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，必须 Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`（重点：静态断言通过、无宏残留引用）。
2. **静态自检（grep）**：
   - `mcal_gpio.c` 含 GPIOA + GPIO_PIN_12 推挽输出块；无 "MX_GPIO_Init() 已完成" 误导注释残留。
   - `bsw_freq_storage.c` 无 `FLASH_BANK_1` / `511U` / `FREQ_STORAGE_PAGE_NUM` 残留；
     `Banks = FLASH_BANK_2`、页号 255、地址一致性静态断言在位。
   - `bsw_init.c` 含 `bsw_ds18b20_init()` 调用，且位于 `set_tick_source` 之后。
3. **数值核对**：0x08080000 + 255×2048 = 0x08080000 + 0x7FE00 = **0x080FFE00** = `FREQ_STORAGE_ADDR` ✓。
4. 本轮不做硬件在环；继电器吸合/温度读数/重复保存掉电恢复留待实机验证。