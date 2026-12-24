# INA226 电量采集驱动（bsw_ina226）实现计划

## Summary（做什么 / 为什么）

硬件已定稿：INA226（U10，MSOP-10）挂 I2C1（PB8=SCL / PB9=SDA，与 BMP280 共总线），
A0=A1=GND → 7 位地址 **0x40**；分流电阻 R30=10mΩ 串在电池（+24V）与负载（VDDP）之间，
测整机总电流；VBUS 接电池侧 +24V；VS=3.3V 常开域；Alert→PB2（板载 R23 10kΩ 上拉）。
I2C 上拉由 BMP280 模块 / H2 外接板提供（到 3.3V），本板无上拉。

本轮新增 **bsw_ina226** BSW 驱动并打通"电池查询→真实应答"全链路：

1. **mcal_i2c 补 16 位写接口**：现有 `mcal_i2c_write_reg` 只写 1 字节，INA226 寄存器
   全部 16 位（MSB 在前），必须新增 `mcal_i2c_write_reg16`。
2. **新增 bsw_ina226.c/.h**：照 bsw_bmp280 模板（init / read / get_cached / is_online /
   tick 注入 / UNINIT-OK-ERR 状态机 / 连续失败离线 / 状态沿日志），输出母线电压 mV、
   电流 mA、功率 mW 物理量。
3. **bsw_init.c 接入**：tick 注入 + init 调用（紧随 BMP280，同总线同供电域），失败不阻断启动。
4. **app_sensor 扩展**：快照新增电池字段（电压 / 电流 / 百分比 / valid），IDLE 相周期采集，
   V→pct 线性换算（满电 / 空电电压宏定义，见假设 1）。
5. **_handle_query_battery 落地**：替换预留空壳，读快照组装 RESPOND_BATTERY
   `[source(1)][batt_pct(1)]`；无效时不回复（fire-and-forget，井上查询超时兜底）。
6. **Keil 工程纳入**：uvprojx BSW 组加 bsw_ina226.c + include 路径。

**本轮不动**：bsw_proto（电池帧格式已定义）、app_remote_cmd（RESPOND_BATTERY 串口回显
已实现，L506-509）、MCU ADC（仍用于 BFSK 解调）、PB2 Alert（轮询方案不用，见假设 4）。

## Current State Analysis（现状，已读代码确认）

### 硬件参数与 INA226 寄存器事实

- 网表 `03_Hardware/Netlist_Schematic1_2026-12-21.tel` 已核对：U10 十脚全接对，
  R30=2512/10mΩ 串入电池回路，IN+ 经 R24=10Ω 接 +24V、IN- 经 R27=10Ω 接 VDDP，
  C23=1µF 差分滤波，VS=3.3V（C64/C66 旁路），A0/A1=GND。
- INA226 寄存器（16 位，MSB 在前，寄存器指针自动递增支持突发读）：
  00 Config / 01 ShuntV（LSB 2.5µV，有符号）/ 02 BusV（LSB 1.25mV，无符号）/
  03 Power（无符号）/ 04 Current（有符号）/ 05 Calibration / 06 MaskEnable /
  FE DieID（=0x5449）/ FF RevID。
- **标定计算**（Rshunt=10mΩ，满量程分流电压 ±81.92mV → ±8.192A）：
  - Current_LSB = 250µA → CAL = 0.00512 / (250µA × 10mΩ) = **2048 = 0x0800**（写 reg 05）。
  - Power_LSB = 25 × Current_LSB = **6.25mW**；电流满量程 ±8.192A（覆盖最坏 ~6A）。
  - BusV 量程 0~40.96V，覆盖 24V 电池组（满电 25.2V）。
- **Config 寄存器位域**（复位值 0x4127）：[15:12] 保留（复位 0100）、AVG[11:9]、
  VBUSCT[8:6]、VSHCT[5:3]、MODE[2:0]。
  取 AVG=16（010）、VBUSCT=1.1ms（100）、VSHCT=1.1ms（100）、MODE=111（分流+母线连续）：
  Config = 0x4000 | 0x0400 | 0x0100 | 0x0020 | 0x0007 = **0x4527**。
  刷新周期 = 16 × (1.1+1.1)ms = 35.2ms，均值抑制功放脉冲抖动。
- INA226 无软复位寄存器；上电默认 CAL=0（电流/功率恒 0），**读电流/功率前必须先写 CAL**。
  init 显式写 CAL + Config，热重启（MCU 复位、INA226 不断电）残留配置被覆盖，确定性就绪。

### 代码现状

- [mcal_i2c.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_i2c/mcal_i2c.h)：
  只有 `write_reg`（1 字节）/ `read_reg`（1 字节，无 status）/ `read_buf`（0=成功/-1=失败，
  100ms 有限超时，失败自动总线恢复）。**无 16 位写接口**。
- [mcal_i2c.c#L136-L151](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_i2c/mcal_i2c.c#L136-L151)：
  `write_reg` 用 `HAL_I2C_Mem_Write`（8BIT 寄存器地址，dev_addr<<1），失败 `_i2c1_bus_recover()`。
  总线恢复注释称 "BMP280 是唯一 I2C 设备"——新增 INA226 后需更正（仍仅 Sensor 任务访问，无竞态）。
- [bsw_bmp280.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bmp280/bsw_bmp280.c)：
  现成 I2C 传感器驱动模板——init 读 ID 校验→配置→置 OK；read 突发读→连续失败计数
  （≥3 置 ERR 离线，仅 OK→ERR / ERR→OK 沿打日志）→更新缓存；ERR 态仍尝试读作恢复探测；
  tick 由上层注入（`set_tick_source`），BSW 不直接调 HAL/FreeRTOS。
- [bsw_init.c#L30-L52](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L30-L52)：
  tick 注入区（L31-32）+ BMP280 init（L48，失败仅日志不阻断）。I2C1 由 MCAL 先初始化，
  `bsw_init_all()` 执行时 MCAL 全部就绪。INA226 VS=3.3V 常开域、VBUS=电池常接 →
  与 BMP280 同供电域，init 紧随其后即可，不依赖继电器。
- [app_sensor.c#L94-L119](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_sensor/app_sensor.c#L94-L119)：
  IDLE 相周期到 → 读 BMP280（per-field valid）→ 触发 DS18B20 转 WAIT_TEMP 相。
  `finalize_frame`（L50-58）：任一 valid → 5min 慢采；全失败 → 5s 快重试。
  Sensor 任务 100ms tick（[app_task.c#L51-L59](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_task/app_task.c#L51-L59)），
  I2C 仅此任务访问（init 在调度器启动前）→ INA226 同任务读写，无跨任务竞态。
- [app_frame_handler.c#L657-L668](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L657-L668)：
  `_handle_query_battery` 预留空壳（WARN 日志 + 不回复）。函数表已注册（L230），
  分发/角色门禁/中继透传/发送路径全部现成，只需填函数体。
  温压查询（L599-640）是现成参照：读快照→valid 门禁→组装 RESPOND 帧→reply_count=1。
- [bsw_proto.h#L208](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_proto/bsw_proto.h#L208)：
  `PROTO_RESPOND_BATTERY` 载荷 `[source(1)][batt_pct(1)]`，`PROTO_RESPOND_BATTERY_PAYLOAD_SIZE=2`；
  协议 §6.3 明确"按电压-放电曲线换算百分比，不直接上报原始电压"。
- [app_remote_cmd.c#L506-L509](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L506-L509)：
  井上串口回显 `BATTERY src=%u pct=%u%%` 已实现，无需改动。
- [BFSK.uvprojx#L1366-L1382](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/MDK-ARM/BFSK.uvprojx#L1366-L1382)：
  BSW 组 File 条目模式（FileName/FilePath 相对路径）；IncludePath 在 L343（分号分隔）。
- [mcal_gpio.c](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_gpio/mcal_gpio.c)：
  PB2 未配置（复位态模拟输入）。Alert 开漏 + 外部 10kΩ 上拉，轮询方案不读 Alert，
  PB2 保持复位态无副作用，**不新增 GPIO 配置**。

## Proposed Changes（逐文件 what/why/how）

### 1. mcal_i2c.h / mcal_i2c.c — 新增 16 位寄存器写

- `.h` 新增声明（紧随 `write_reg`）：
  ```c
  /**
   * @brief   I2C 写 16 位寄存器（MSB 在前，INA226 等 16 位寄存器器件用）
   * @retval  0=成功 -1=失败（I2C 号无效或 HAL 传输失败/超时，失败自动总线恢复）
   */
  int mcal_i2c_write_reg16(uint8_t id, uint8_t dev_addr, uint8_t reg, uint16_t data);
  ```
- `.c` 实现完全照 `write_reg` 模式：`uint8_t buf[2] = { (uint8_t)(data >> 8), (uint8_t)(data & 0xFFU) }`
  → `HAL_I2C_Mem_Write(hi2c, dev_addr<<1, reg, I2C_MEMADD_SIZE_8BIT, buf, 2, MCAL_I2C_XFER_TIMEOUT_MS)`
  → 失败 `_i2c1_bus_recover()` + return -1。
- 文件头 `@note` "用于 BMP280 温压传感器" → "用于 BMP280 温压 / INA226 电量传感器"；
  总线恢复注释 "BMP280 是唯一 I2C 设备" → "BMP280/INA226 均仅 Sensor 任务访问"。
- 读侧**不改**：`read_buf` 已满足 16 位读（突发读 2/6 字节，驱动层拼 MSB）。

### 2. BSW/bsw_ina226/bsw_ina226.h / .c — 新驱动（照 bsw_bmp280 分层与命名）

**.h 公共接口**（与 bsw_bmp280 同构）：
- 常量：`BSW_INA226_I2C_ADDR_0x40`（A0=A1=GND）、`BSW_INA226_DIE_ID_EXPECTED 0x5449U`、
  `BSW_INA226_MAX_CONSEC_ERR 3U`。
- 返回码 `bsw_ina226_ret_t`：OK=0 / ERR_PARAM=-1 / ERR_I2C=-2 / ERR_CHIP_ID=-3 / ERR_NOT_INIT=-4。
- 状态 `bsw_ina226_state_t`：UNINIT / OK / ERR（语义同 BMP280）。
- 数据 `bsw_ina226_data_t`：
  ```c
  typedef struct {
      uint32_t           bus_voltage_mv;  /* 母线电压 mV（LSB 1.25mV 换算，截断到 mV） */
      int32_t            current_ma;      /* 电流 mA（LSB 250µA，放电为正；±8192 满量程） */
      uint32_t           power_mw;        /* 功率 mW（LSB 6.25mW） */
      uint32_t           timestamp;       /* 采样时刻（注入 tick，ms） */
      bsw_ina226_state_t state;
  } bsw_ina226_data_t;
  ```
- API：`set_tick_source(fn)` / `init(i2c_id, dev_addr_7bit)` / `read(out)` /
  `get_cached(out)` / `is_online()`，注释契约照 BMP280（ERR 态 read 即恢复探测等）。

**.c 实现要点**：
- 寄存器宏：CONFIG 0x00 / BUSV 0x02 / CAL 0x05 / DIEID 0xFE；
  `INA226_CAL_VALUE 0x0800U`（注释写明 0.00512/(250µA×10mΩ)=2048 推导）；
  `INA226_CONFIG_VALUE 0x4527U`（按位域宏组合：保留 0x4000 | AVG16<<9 | VBUSCT_1.1ms<<6 |
  VSHCT_1.1ms<<3 | MODE_SHUNT_BUS_CONT，注释写明 35.2ms 刷新）。
- 内部静态：s_i2c_id / s_dev_addr / s_state / s_consec_err / s_cached / s_has_cached / s_tick_fn
  （全部照 BMP280，@rationale 注释）。
- `init`：保存配置、清状态 → `read_buf(DIEID, 2)` 拼 16 位校验 0x5449
  （读失败→ERR_I2C；不匹配→ERR_CHIP_ID，含无应答语义）→ `write_reg16(CAL, 0x0800)` →
  `write_reg16(CONFIG, 0x4527)`，任一写失败置 ERR 返 ERR_I2C → 成功置 OK。
  无软复位、无延时等待（INA226 无复位寄存器，配置写入即生效）。
- `read`：NULL/UNINIT 门禁 → **突发读 6 字节起始 0x02**（BusV/Power/Current，指针自动递增，
  一次 I2C 事务）→ 失败走 BMP280 同款连续计数（≥3 置 ERR，仅离线沿打
  `[INA226] offline: %u consecutive I2C read failures`）→ 成功清计数，MSB 在前拼装：
  - `bus_voltage_mv = (uint32_t)raw16 * 5U / 4U`（1.25mV→mV，≤327675 无溢出）
  - `current_ma = (int32_t)(int16_t)raw16 / 4`（250µA=0.25mA，±8192 无溢出）
  - `power_mw = (uint32_t)raw16 * 25U / 4U`（6.25mW→mW，≤1638375 无溢出）
  - timestamp 注入、更新缓存、仅恢复沿打 `[INA226] recovered: I2C read OK`、置 OK。
- `get_cached` / `is_online` / `set_tick_source`：与 BMP280 逐行同构。
- 物理量不做范围校验（与 BMP280 一致，有效性由 App 层 valid 位判定）。
- 依赖：mcal_i2c / bsw_log / stddef.h；**不依赖 mcal_timer**（无延时需求）。

### 3. bsw_init.c — tick 注入 + init 调用

- `#include "bsw_ina226.h"`。
- tick 注入区追加 `bsw_ina226_set_tick_source(HAL_GetTick);`（紧随 bmp280 行）。
- BMP280 init 块之后新增（同总线同供电域，失败不阻断启动）：
  ```c
  /* INA226 初始化（地址 0x40，A0=A1=GND；VS=3.3V 常开域，VBUS=电池常接）
   * 失败不阻断启动：模块置离线态，app_sensor 按电池无效降级处理 */
  bsw_ina226_ret_t ina226_ret = bsw_ina226_init(I2C_ID_1, BSW_INA226_I2C_ADDR_0x40);
  if (ina226_ret != BSW_INA226_OK)
  {
      bsw_log("[INIT] INA226 init failed ret=%d, offline at boot\r\n", (int)ina226_ret);
  }
  ```
- 其余初始化顺序与参数全不动。

### 4. app_sensor.h / .c — 电池快照 + V→pct 换算 + 周期采集

**.h**：
- 换算宏（业务规则归 APP 层，BSW 只出物理量）：
  ```c
  #ifndef APP_BATT_FULL_MV
  #define APP_BATT_FULL_MV   25200U  /* 满电 25.2V（6S 锂电 4.2V/节，见计划假设 1） */
  #endif
  #ifndef APP_BATT_EMPTY_MV
  #define APP_BATT_EMPTY_MV  18000U  /* 空电 18.0V（6S 锂电 3.0V/节） */
  #endif
  ```
- `app_sensor_data_t` 追加：`uint32_t battery_mv; int32_t current_ma; uint8_t batt_pct;`
  + 位域 `uint8_t batt_valid : 1;`（与 temp_valid/press_valid 并列，语义一致：
  无效时字段保持上次值，调用方凭 valid 位判定）。

**.c**：
- `#include "bsw_ina226.h"`。
- IDLE 相 BMP280 读取之后、DS18B20 触发之前新增：
  ```c
  /* 电池：INA226（同 I2C1 总线，突发读 V/P/I，有限超时） */
  bsw_ina226_data_t bat = {0};
  if (bsw_ina226_read(&bat) == BSW_INA226_OK) {
      s_data.battery_mv = bat.bus_voltage_mv;
      s_data.current_ma = bat.current_ma;
      s_data.batt_pct   = _batt_mv_to_pct(bat.bus_voltage_mv);
      s_data.batt_valid = 1U;
  } else {
      s_data.batt_valid = 0U;
  }
  ```
- 新增 static `_batt_mv_to_pct(uint32_t mv)`：≥FULL→100；≤EMPTY→0；
  否则 `((mv - EMPTY) * 100U + SPAN/2) / SPAN`（四舍五入，SPAN=FULL-EMPTY=7200，
  中间量 ≤723600 无溢出；uint8_t 结果 0~100 已钳位）。
- `finalize_frame`：`temp_valid || press_valid` → `temp_valid || press_valid || batt_valid`
  （任一成功慢采 5min；三者全失败快重试 5s。仅电池失败不触发快重试——电池变化慢，
  且避免 INA226 单器件故障导致 5s 一次总线骚扰）。
- `app_sensor_get_str`：buf 48→96，追加 `B=%u%% %u.%02uV I=%s%dmA`（电流绝对值拆分
  避免负号 + %u 不兼容，照温度既有模式）+ `(B-NA)` 无效标记。

### 5. app_frame_handler.c — _handle_query_battery 落地

- 替换 L657-668 空壳（照 `_handle_query_temp_press` 模式）：
  1. `app_sensor_get_data(&sensor_data)`，失败返 ERR_PARAM；
  2. `!batt_valid` → WARN 日志 `[FRAME_HANDLER] WARN battery query: INA226 invalid, no reply`
     + reply_count=0 + OK（fire-and-forget，井上查询超时兜底，与温压全无效路径一致）；
  3. 组装 RESPOND_BATTERY：dst=frame->addr.src（下一跳）、src=bsw_node_id_get()、
     payload[0]=本机地址（端到端来源）、payload[1]=batt_pct、
     payload_len=PROTO_RESPOND_BATTERY_PAYLOAD_SIZE（2）、reply_count=1。
- 函数 docblock 与文件头 L16 状态注释同步更正（预留→已完成：INA226 采集 + 快照门禁）。
- 无需新增 include（app_sensor.h / bsw_proto.h 已在）。分发/门禁/透传/发送路径零改动。

### 6. BFSK.uvprojx — 工程纳入

- BSW 组（bsw_bmp280 条目后）新增：
  ```xml
  <File>
    <FileName>bsw_ina226</FileName>
    <FileType>1</FileType>
    <FilePath>../../BSW/bsw_ina226/bsw_ina226.c</FilePath>
  </File>
  ```
- L343 IncludePath 追加 `../../BSW/bsw_ina226`（分号分隔，照既有风格）。

## Assumptions & Decisions（假设与已定决策）

1. **电池类型 = 6S 锂电（满电 25.2V / 空电 18.0V），线性插值 + 钳位**。
   依据：系统标称 24V，TPA3116D2 供电上限 26V 与 6S（22.2V 标称/25.2V 满电）吻合；
   协议只要求"电压-放电曲线换算"，无电芯实测数据时线性近似是合理工程口径。
   阈值以 `APP_BATT_FULL_MV / APP_BATT_EMPTY_MV` 宏定义，换电池类型只改两个宏。
   **若实际为铅酸（25.6V/21.0V）或 7S 锂电（29.4V/21.0V），改宏即可，逻辑不变。**
2. **轮询而非 Alert 中断**：INA226 连续转换 + 35.2ms 均值刷新，app_sensor 周期读缓存即可；
   Alert（PB2）不配置、不读，避免中断/EXTI 过度工程。PB2 复位态 + 外部上拉无副作用。
3. **采集节奏并入 app_sensor 5min 周期**：电池电压变化慢，与温压同节奏；查询走快照
   （与温压查询同模式，不阻塞）。电流读数反映最近 35.2ms 均值窗口（功放脉冲被均值平滑）。
4. **V→pct 换算归 APP 层**：BSW 只出物理量（与 BMP280"不做业务校验"分层一致），
   放电曲线是业务规则，放 app_sensor。
5. **并发口径与既有架构一致**：init 在调度器启动前；read 仅 Sensor 任务；
   get_cached/快照跨任务读沿用 app_sensor 既有无锁快照模式（32 位对齐字段 + valid 门禁），
   不新增锁。I2C 总线仍仅 Sensor 任务访问，总线恢复无跨任务竞态。
6. **DieID 校验用 read_buf（带 status）**：优于 BMP280 的 read_reg（无 status），
   无应答/读失败归 ERR_I2C，ID 不匹配归 ERR_CHIP_ID，失败语义更精确。
7. **不做 CAL 回读验证**：DieID 已证明器件在位且通信正常，与 BMP280 模板一致，避免过度工程。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，必须 Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`。
2. **静态自检（grep）**：
   - mcal_i2c.c 含 `write_reg16` 实现（buf[2] MSB 在前 + 失败总线恢复）；.h 含声明。
   - bsw_ina226.c：CAL=0x0800、CONFIG=0x4527、DieID=0x5449、突发读起始 0x02 长度 6、
     连续失败阈值 3、仅状态沿日志；无 TODO 空壳。
   - bsw_init.c 含 `bsw_ina226_set_tick_source` + `bsw_ina226_init`（tick 注入在前）。
   - app_sensor.c 含 INA226 读取 + `_batt_mv_to_pct` + finalize 三 valid 或；
     app_frame_handler.c 无 "source not wired" 残留，含 RESPOND_BATTERY 组装。
   - uvprojx 含 bsw_ina226.c 条目 + include 路径。
3. **数值核对**：
   - CAL：0.00512/(0.00025×0.01)=2048=0x0800 ✓
   - Config：0x4000|0x0400|0x0100|0x0020|0x0007=0x4527 ✓（AVG16/VBUSCT1.1ms/VSHCT1.1ms/连续）
   - 量程：65535×1.25mV=81.9V>40.96V 上限截断于器件（25.2V 安全）；
     32767×250µA≈8.19A>6A 最坏 ✓；65535×6.25mW≈409.6W>206W 最大 ✓
   - pct：25200mV→100、18000mV→0、21600mV→50 ✓
4. 本轮不做硬件在环；实机验证（DieID 读出、静态电流≈待机电流、发射时电流上升、
   井上 `b` 命令查询回 pct）留待烧录后执行。
