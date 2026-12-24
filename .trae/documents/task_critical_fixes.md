# 关键缺陷修复（#1 互斥量崩溃 / #2 气压恒 0 / #3 命名更正）

## Summary（做什么 / 为什么）

对上一轮审查清单中的 #1/#2/#3 逐项**独立读码 + 官方手册复核**后：

1. **#1 `osMutexCreate(NULL)` 启动即 HardFault（真实严重 bug，必修）**
   `bsw_log.c:41` 与 `bsw_freq_storage.c:200` 传 NULL 给 CMSIS 包装 `osMutexCreate`，
   包装层解引用 `mutex_def->controlblock`（偏移 4）→ 读向量表 `0x4`（Reset_Handler，非 NULL）
   → 误走静态分配、向 Flash 代码地址写控制块 → 总线错误 HardFault。崩溃早于 IWDG 启动 → 永久挂死。
   **修复**：提供有效 `osMutexDef_t` 定义对象（`controlblock=NULL` → 动态分配），传其地址。

2. **#2 BMP280 气压多除 256 → 恒 0 kPa（真实高危 bug，必修）**
   Bosch 官方 int64 补偿末行已含 `>>8`，结果即 Pa；代码又 `return (uint32_t)(p >> 8)` → 输出 `Pa/256`。
   `app_sensor` 再 `/1000` → 恒 0 kPa。**修复**：`return (uint32_t)p;`（与官方一致）。

3. **#3 INA226 "Die ID 错配"（复核后确认是误报，仅命名/注释更正，不改行为）**
   上一轮假设 `0xFE=Die ID=0x2260 / 0xFF=Manufacturer ID=0x5449`，**与 TI 官方手册相反**。
   官方手册（及 PX4 驱动一致）：**`0xFE = Manufacturer ID = 0x5449`，`0xFF = Die ID = 0x2260`**。
   代码读 `0xFE` 比 `0x5449` → **实际匹配，init 成功，CAL 正常写入，电流/功率功能正常**。
   故 #3 **不是功能缺陷**，仅命名/注释把 Manufacturer ID 误称 Die ID。
   **处理（用户已确认）**：仅更正命名/注释（`INA226_REG_DIEID→MFRID`、`BSW_INA226_DIE_ID_EXPECTED→MFR_ID_EXPECTED`、
   局部 `die_id→mfr_id`、相关注释），消除误导、防止后人据"Die ID=0x5449"误把值改成 0x2260 反而改坏。**零行为变更**。

**本轮不动**：#3 的寄存器地址（0xFE）、期望值（0x5449）、init 流程、CAL/Config 写入、read 逻辑全部保持原样。
其余审查清单项（#4 起）不在本轮范围。

## Current State Analysis（现状，已读码/手册确认）

### #1 崩溃链（逐环确认）
- [cmsis_os.h#L303-L308](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.h#L303-L308)：
  `osMutexDef_t = { uint32_t dummy; osStaticMutexDef_t *controlblock; }`，`controlblock` 为**指针，偏移 4**；
  [cmsis_os.h#L269](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.h#L269) `osStaticMutexDef_t = StaticSemaphore_t`。
- [cmsis_os.c#L597-L617](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c#L597-L617)：
  `configUSE_MUTEXES=1 && static=1 && dynamic=1` 编译分支 `if (mutex_def->controlblock != NULL) return xSemaphoreCreateMutexStatic(mutex_def->controlblock); else return xSemaphoreCreateMutex();`
  —— **对 `mutex_def` 本身无 NULL 守卫**。
- [FreeRTOSConfig.h#L59-L60](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/FreeRTOSConfig.h#L59-L60) static=1/dynamic=1、[#L70](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/FreeRTOSConfig.h#L70) `configUSE_MUTEXES=1` → 上述危险分支被编译。
- [BFSK.uvprojx#L1138](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/MDK-ARM/BFSK.uvprojx#L1138)：编译的是 `CMSIS_RTOS/cmsis_os.c`（无守卫）；
  带 NULL 守卫的 `Drivers/CMSIS/RTOS2/Template/cmsis_os1.c:115` **未参与编译**。
- 调用点仅 2 处：[bsw_log.c#L41](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_log/bsw_log.c#L41)、[bsw_freq_storage.c#L200](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L200)（grep 全工程确认无其它 `os*Create(NULL)`）。
- 时序：[bsw_init.c#L29](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L29) `bsw_log_init()` 为 `bsw_init_all` 首调用；
  [app_main.c#L82-L94](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_main/app_main.c#L82-L94) `bsw_init_all` 在 `mcal_iwdg_init` 之前 → 崩溃早于看门狗，`HardFault_Handler while(1)` 永久挂死。
- 既有降级设计：创建失败（返回 NULL）时 `bsw_log` 无锁直发、`bsw_freq_storage` lock/unlock 空操作 —— 动态分配失败仍安全降级，非崩溃。

### #2 气压补偿（对照 Bosch 官方）
- [bsw_bmp280.c#L124-L130](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bmp280/bsw_bmp280.c#L124-L130)：与官方 `bmp280_compensate_pressure_int64` 逐行一致，
  末行 `p = ((p + var1 + var2) >> 8) + (dig_P7 << 4)` 结果即 **Pa**；官方 `return (BMP280_U32_t)p;`，代码却 `return (uint32_t)(p >> 8);`（多除 256）。
- 消费端唯一：[app_sensor.c#L123](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_sensor/app_sensor.c#L123) `pressure_kpa = pressure_pa / 1000`（grep 确认无其它补偿/消费）。
  协议文档 [bsw_proto.h#L293](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_proto/bsw_proto.h#L293) 明示"101.325 kPa → pressure_kpa=101"，当前 bug 使其恒 0。

### #3 INA226 ID（官方手册复核，推翻原结论）
- TI 官方数据手册寄存器表：`FEh = Manufacturer ID = 5449h`，`FFh = Die ID = 2260h`
  （来源：ti.com INA226 datasheet §7.6.9/7.6.10；PX4 `ina226.cpp` `INA226_MFG_ID=0xfe/0x5449`、`INA226_MFG_DIEID=0xff/0x2260`）。
- [bsw_ina226.c#L88-L98](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_ina226/bsw_ina226.c#L88-L98)：读 `0xFE` 比 `BSW_INA226_DIE_ID_EXPECTED=0x5449` → 实际返回 0x5449 → **匹配通过**。
- 改名目标（grep 确认仅限本模块，无外部引用）：
  - .c：L31 宏 `INA226_REG_DIEID`、L86 注释、L88 引用、L93 局部 `die_id`、L94 引用+比较。
  - .h：L37 宏 `BSW_INA226_DIE_ID_EXPECTED`、L45 枚举注释、L85/L88 文档注释。
  - 枚举名 `BSW_INA226_ERR_CHIP_ID` 保留（"芯片 ID 不匹配"语义通用），仅改注释；BMP280 的 `BSW_BMP280_ERR_CHIP_ID` 无关、不动。
  - 宏名等长替换（DIEID↔MFRID 均 5 字符、DIE↔MFR 均 3 字符），对齐不变。

## Proposed Changes（逐文件 what/why/how）

### 1. bsw_log.c — 提供互斥量定义对象
- 在 `s_log_mutex` 声明（L30）后新增文件作用域静态定义：
  ```c
  /* 互斥量定义对象：controlblock=NULL → 动态分配（configSUPPORT_DYNAMIC_ALLOCATION=1）。
   * 为什么不能传 NULL：CMSIS 包装 osMutexCreate 会解引用 mutex_def->controlblock（偏移 4），
   * 传 NULL 将读向量表 0x4（Reset_Handler，非 NULL）误走静态分配、向 Flash 写控制块
   * → 总线错误 HardFault。必须提供有效定义对象。 */
  static const osMutexDef_t s_log_mutex_def = { 0, NULL };
  ```
- L41：`osMutexCreate(NULL)` → `osMutexCreate(&s_log_mutex_def)`。
- 其余（幂等守卫、失败降级日志、bsw_log 主体）不变。

### 2. bsw_freq_storage.c — 提供互斥量定义对象
- 在 `s_flash_mutex` 声明（L82）后新增：
  ```c
  /* 互斥量定义对象：controlblock=NULL → 动态分配。不能传 NULL 给 osMutexCreate
   * （CMSIS 包装会解引用 mutex_def->controlblock，NULL 将误走静态分配写 Flash → HardFault）。 */
  static const osMutexDef_t s_flash_mutex_def = { 0, NULL };
  ```
- L200：`osMutexCreate(NULL)` → `osMutexCreate(&s_flash_mutex_def)`。
- 其余（幂等守卫、失败降级、lock/unlock、save_all）不变。

### 3. bsw_bmp280.c — 气压补偿去多余 >>8
- L130：`return (uint32_t)(p >> 8);` → `return (uint32_t)p;`，并加防回归注释：
  ```c
  /* 官方补偿末行（p = ((p+var1+var2)>>8) + (dig_P7<<4)）结果即 Pa，
   * 不得再 >>8（否则输出 Pa/256，app_sensor /1000 后恒 0 kPa）。 */
  return (uint32_t)p;
  ```
- 温度补偿、校准解析、init/read 状态机不变。

### 4. bsw_ina226.c — 命名/注释更正（零行为变更）
- L31：`#define INA226_REG_DIEID 0xFEU /* Die ID（固定 0x5449） */`
  → `#define INA226_REG_MFRID 0xFEU /* Manufacturer ID（固定 0x5449，TI） */`
- L86 注释：`Die ID 校验` → `Manufacturer ID 校验`（其余语义不变）。
- L88：`INA226_REG_DIEID` → `INA226_REG_MFRID`。
- L93：`uint16_t die_id` → `uint16_t mfr_id`。
- L94：`if (die_id != BSW_INA226_DIE_ID_EXPECTED)` → `if (mfr_id != BSW_INA226_MFR_ID_EXPECTED)`。
- 寄存器地址 0xFE、期望值 0x5449、CAL/Config 写入、read 逻辑**全不变**。

### 5. bsw_ina226.h — 命名/注释更正（零行为变更）
- L37：`#define BSW_INA226_DIE_ID_EXPECTED 0x5449U /* INA226 Die ID（TI 固定值） */`
  → `#define BSW_INA226_MFR_ID_EXPECTED 0x5449U /* INA226 Manufacturer ID 寄存器(0xFE)固定值（TI） */`
- L45：枚举注释 `Die ID 不匹配 (非 0x5449)` → `Manufacturer ID 不匹配 (非 0x5449)`（枚举名不变）。
- L85：文档 `BSW_INA226_ERR_CHIP_ID Die ID 不匹配` → `... Manufacturer ID 不匹配`。
- L88：文档 `流程：Die ID 校验 → ...` → `流程：Manufacturer ID 校验 → ...`。

## Assumptions & Decisions（假设与已定决策）

1. **#1 选动态分配（controlblock=NULL）而非静态控制块**：与既有"创建失败→安全降级"设计一致；
   堆余量 ~10KB（见 task_robustness_fixes.md），两个互斥量 ~176B 可忽略；调度器启动前创建 FreeRTOS 允许。
   不修改 CMSIS 包装层（第三方代码，保持原样，仅在调用侧提供有效定义）。
2. **#1 用文件作用域 `static const osMutexDef_t` 手动定义**（而非 `osMutexDef` 宏）：宏会生成全局符号，
   手动 static 符合本工程文件作用域约定；`{0, NULL}` 对应 `{dummy, controlblock}`（static=1 固定，两成员初始化正确）。
3. **#2 在源头修（return p）**：消费端仅 app_sensor /1000，无其它补偿，源头修最简且语义正确。
4. **#3 仅命名/注释，零行为变更**（用户已确认）：保留枚举名 ERR_CHIP_ID；宏等长替换保对齐；
   不改寄存器/期望值/流程，避免把本来正确的校验改坏。
5. 本轮范围严格限定 #1/#2/#3，不触碰其余清单项，不引入额外重构。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`（重点：无 `osMutexDef_t` 初始化告警、无 INA226 宏未定义/重定义、无 unused 变量）。
2. **静态自检（grep）**：
   - 全工程不再有 `osMutexCreate(NULL)`；两处均 `osMutexCreate(&s_*_mutex_def)`，且各有一处 `static const osMutexDef_t s_*_mutex_def = { 0, NULL };`。
   - `bsw_bmp280.c` 气压补偿为 `return (uint32_t)p;`，无 `(p >> 8)` 残留。
   - 全工程不再有 `INA226_REG_DIEID` / `BSW_INA226_DIE_ID_EXPECTED` / `die_id` 残留；`INA226_REG_MFRID` / `BSW_INA226_MFR_ID_EXPECTED` / `mfr_id` 定义+引用一致。
   - INA226 寄存器仍 `0xFEU`、期望值仍 `0x5449U`（行为未变）。
3. 本轮不做硬件在环；建议修复后板级回归：启动不挂死 + 气压读数 ~101 kPa + 电流非 0。