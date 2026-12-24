# 审查清单 #4–#10 修复（逐项亲自读码复核后制定）

## Summary（做什么 / 为什么）

对清单 #4–#10 逐项**亲自读码复核**（不委托 agent），7 项全部确认真实存在。按最小改动原则修复：

| # | 问题 | 复核结论 | 修复策略 |
|---|------|---------|---------|
| 4 | 启动期故障无复位源 | 真实（高） | Error_Handler + 4 个 fault handler 改 NVIC_SystemReset；IWDG 启动点前移到任务创建之前（覆盖 configASSERT 窗口） |
| 5 | 传感器 ERR→OK 恢复不重配置 | 真实（中，条件触发） | 恢复沿重写 INA226 CAL+Config / 重跑 BMP280 init；本帧数据作废下帧取新 |
| 6 | QUIET_OBSERVE 时隙锚点竞态 | 真实（中） | STEP 300→500ms 留检测相位余量 + 槽点到期发前单窗强能量监听 |
| 7 | Goertzel 门限 5000 量级失配 | 真实（中） | 门限改按最大窗×噪声方差上界推导（400×50000=2e7），幅度输出标度不变 |
| 8 | 解调 ISR 长间隙回绕混叠 + overflow 残留 | 真实（低概率/低危） | ISR 加 ms 级边沿间隙检测（>300ms 强制复位管道）；_reset_pipe 清 overflow |
| 9 | 频率去重吞 max-hold 峰值 | 真实（中） | SCAN_LISTEN 每分析窗注入（幅度 max-hold）；SCAN 保持频率变化去重（1010 切换检测） |
| 10 | 决选失败不清幅度表 | 真实（低/中） | 决选失败 memset 幅度表（与偷看到期清表一致） |

**本轮不动**：清单其余项（低危 21 项等）、NMI ECCD 分支（已正确）、configASSERT 宏语义（保留关中断死循环，由 IWDG 被动复位覆盖）。

## Current State Analysis（复核证据链，均已读码确认）

### #4 启动期故障无复位源
- [main.c#L60-L64](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/main.c#L60-L64)：`Error_Handler = __disable_irq(); while(1){}`。
- [stm32l4xx_it.c#L67-L85](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_it.c#L67-L85)：HardFault/MemManage/BusFault/UsageFault 均 `while(1){}`。NMI ECCD 分支已按地址分类恢复（L29-65，不动）；非 ECCD 兜底 while(1)（本工程无其它 NMI 源，不可达，不动）。
- [FreeRTOSConfig.h#L125](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/FreeRTOSConfig.h#L125)：`configASSERT = taskDISABLE_INTERRUPTS(); for(;;);`。
- [app_main.c#L88-L94](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_main/app_main.c#L88-L94)：`app_task_create_all()`(L89) → `mcal_iwdg_init()`(L94)。IWDG 前任何故障永久挂死。
- Error_Handler 调用者：MCAL 各 init 共 ~35 处（clock/i2c/timer/adc/uart/dac/spi/dma，grep 确认），全部在 IWDG 启动前。
- 设计背景 [task_iwdg_watchdog.md](file:///d:/work_code/BFSK_Demodulation/.trae/documents/task_iwdg_watchdog.md)：IWDG ~2s（/64×1000@32kHz，LSI 容差后最短 1.82s），idle hook 喂狗；故意末尾启动避免慢初始化误复位；故障出口死循环靠 IWDG 被动复位——**运行期**成立，**启动期**（IWDG 未起）是缺口。it.c NMI 注释自证："启动阶段…早于 mcal_iwdg_init，挂死时连看门狗复位都尚未就绪"。
- 慢初始化上界：BMP280 init ~6 次 I2C×100ms 超时 + 2ms ≈ 602ms，DS18B20 ~ms 级；任务创建 ~ms 级。IWDG 启动点前移到任务创建之前后，启动→idle 首喂间隔仍 ms 级 ≪ 1.82s，安全。

### #5 传感器 ERR→OK 恢复不重配置
- [bsw_ina226.c#L148-L173](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_ina226/bsw_ina226.c#L148-L173)：read 成功仅打 recovered 日志 + 置 OK，不补写 CAL/Config。器件独立掉电复位后 CAL=0（上电默认）→ 电流/功率恒 0 当有效上报；init 失败（state=ERR）后器件恢复同理（CAL 从未写入）。BusV 不依赖 CAL 仍正确。
- [bsw_bmp280.c#L253-L288](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bmp280/bsw_bmp280.c#L253-L288)：read 成功不重 init。init 失败时 s_calib 全 0 → dig_P1=0 → var1=0 → 气压 return 0；温度 T=(0+128)>>8=0 → 假 0°C/0Pa 置 OK 上报。器件复位后 ctrl_meas=sleep → 数据寄存器停更，读成功但数据陈旧。
- [app_sensor.c#L120-L138](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_sensor/app_sensor.c#L120-L138)：每帧无条件 read（ERR 态即恢复探测），恢复沿缺口真实可达。
- INA226 init 配置序列 = 写 CAL(0x0800) + 写 Config（[bsw_ina226.c#L100-L112](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_ina226/bsw_ina226.c#L100-L112)）；BMP280 init(i2c_id, dev_addr) 自包含（chip_id+软复位+config+ctrl+calib，含 2ms 忙等），s_i2c_id/s_dev_addr 已存于两模块静态变量。

### #6 QUIET_OBSERVE 时隙锚点竞态
- 锚点独立：[app_scan_listen.c#L213-L217](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L213-L217) start_tick=本地首次命中；[_run_sweep#L264-L285](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L264-L285) 会话 3800ms 到期 → `_enter_handshake(now)` → phase_enter_tick=该时刻。各节点锚点差 δ = 首次命中时刻差（检测节拍门控 200ms 相位差 + 信号质量致首中频点差）。
- 槽位：[bsw_node_id.c#L33-L39](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_node_id/bsw_node_id.c#L33-L39) `my_id × STEP`；[bsw_node_id.h#L54-L57](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_node_id/bsw_node_id.h#L54-L57) STEP=3×能量窗=300ms，注释自述"填窗100+确认200=300"**恰无余量**。
- 退让检测：[_run_quiet_observe#L489-L533](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L489-L533) 每 100ms 查 RMS²>200000，连续 2 次（200ms）才退让；最坏检测延迟 D≈300ms（首查部分窗未过阈则 +100ms）。
- 相撞推导：槽间距 S=300，锚点差 δ。A 先发时 B 槽在 T_A+S-|δ|，B 退让需 D≈300 → |δ|>0 即 B 先发撞；B 先发时对称。相撞带 |δ|∈(S-D, S+D)=(0,600)。**任何非零锚点差（≤600ms）都撞**。1010 回发 4000ms（LISTEN_REPLY_1010_MS），相撞后双方握手超时重发，多节点恢复场景真实竞态。
- 时序宏全推导链：STEP → SCAN_WORST_SLOT_MS=ceil(49×STEP/1000)×1000（[app_scan.h#L53](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.h#L53)）→ SCAN_WAIT_1010_TIMEOUT（L67-72）；LISTEN_QUIET_OBSERVE_MAX_MS=49×STEP+10×BIT（[app_scan_listen.h#L54](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.h#L54)）。改 STEP 单点自动传播。

### #7 Goertzel 绝对门限量级失配
- [bsw_freq_analyzer.c#L62-L106](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_analyzer/bsw_freq_analyzer.c#L62-L106)：`_goertzel_power` 返回 real²+imag²=|X_k|²，**未除 N**。白噪声单 bin 期望 N·σ²。
- [bsw_freq_analyzer.h#L45](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_analyzer/bsw_freq_analyzer.h#L45)：门限 5000U。N=400（SCAN_LISTEN 窗）；[bsw_adc_ringbuf.h#L57](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.h#L57) 自述噪声方差典型<10000 → 噪声 bin 功率可达 4e6 ≫ 5000。σ>3.5 LSB 即恒判有信号（5000/400=12.5=σ²）。
- 危害链：噪声→analyze OK→[app_freq_detector#L178-L188](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_freq_detector/app_freq_detector.c#L178-L188) 频率变化注入→幅度表喂噪声→[app_sweep_ident_select#L80-L97](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_sweep_ident/app_sweep_ident.c#L80-L97) max×70% 相对表决（≥4 强）噪声可凑满→假频对握手→无上级扫频时空发 1010 污染总线；LINKED 偷看 [app_link.c#L374-L396](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L374-L396) 每窗决选，噪声凑强→sweep_confirmed→误回落 SCAN_LISTEN 丢链。
- 真实信号量级：1010/扫频经功放，RMS² 达强门槛 200000 级（A_peak≥632）→ |X_k|=N·A/2≥126400 → 功率≥1.6e10，饱和 UINT32_MAX。新门限 2e7 介于噪声（≤1.5e7 最坏 9-bin max）与真实信号（≥1e9）之间，裕量充足。
- 幅度输出 `sqrt(energy)×0.5`（L161）标度不变 → 所有幅度消费端（70% 相对表决、REPLY_MIN_AMPLITUDE_MARGIN=50）不受影响。头文件 L100-101 注释"绝对能量门限对长窗更宽松（安全）"对噪声不成立（噪声亦随 N 增长），须更正。

### #8 解调 ISR 长间隙回绕混叠 + overflow 残留
- [bsw_bfsk_demod.c#L568-L572](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L568-L572)：t_full 单次 +DEMOD_ARR_OVERFLOW(65536) 补偿。TIM1 计数时钟 200kHz（[mcal_syscfg.h#L89-L91](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_syscfg/mcal_syscfg.h#L89-L91)）→ 65536 tick=327.68ms。静默>327.68ms 后 t_full 模 65536 混叠，可落 20~100Hz 合法频带（如 350ms 静默→混叠 44.8Hz）→ 伪 bit。对称性检查（L574-586）多能吸收但非全部。
- 合法边沿间隙上界：最高频 100Hz 半周期 5ms、最低 20Hz 半周期 25ms，连续周期间隙 ≤25ms；bit 边界混合周期 ≤~50ms。300ms 门槛 ≫ 合法上界且 < 327.68ms 混叠限。
- [_reset_pipe#L149-L160](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L149-L160)：清 window/bit 游标但**不清 pipe->overflow**。overflow 语义（L109/L311-317/L487-492）：缓冲满置位、drain 上报后清。复位后残留 → 下次 drain 误报 overflow → 上层误丢半帧。
- ISR 已有 ms 时间戳 `now_tick = xTaskGetTickCountFromISR()`（L538）；ctx 无 last_edge_tick 字段（L112-126），需新增。_reset_all（L166-174）调 _reset_pipe 遍历两管道。

### #9 频率去重吞 max-hold 峰值
- [app_freq_detector.c#L178-L188](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_freq_detector/app_freq_detector.c#L178-L188)：仅 `freq != s_prev_freq` 才注入。扫频每频点驻留 400ms（DWELL_BITS=2×200ms），检测每 200ms 一次 → 同频第 2 次分析（满窗、幅度更高）被去重丢弃；首中常为跨频点边界的部分窗（幅度偏低）→ [app_sweep_ident_update#L48-L52](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_sweep_ident/app_sweep_ident.c#L48-L52) max-hold 契约被架空。
- [app_node_fsm_on_sweep_detected#L383-L398](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L383-L398)：SCAN_LISTEN → 仅喂幅度表（无状态转换，每窗注入安全）；SCAN → app_scan_on_freq_detected 做 1010 f0/f1 切换检测（**依赖频率变化事件，须保留去重**）。
- 幅度表门禁（仅 SELECT_FREQ 子阶段累积）在 app_scan_listen_on_freq_detected 内部，不受影响。

### #10 决选失败不清幅度表
- [app_scan_listen.c#L269-L276](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L269-L276)：会话到期 start_tick=0；select 失败仅 return，amp_table 保留 → 下轮首次命中重新计时后旧 max-hold 与新累积合并 → 陈旧峰值污染决选。
- 对比：偷看到期 memset 清表（[app_link.c#L401-L406](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L401-L406)）；giveup/enter 清表（app_scan_listen_enter L165）。两处不一致，失败路径独漏。

## Proposed Changes（逐文件 what/why/how）

### 1. main.c — Error_Handler 主动复位
L60-64 改为：
```c
void Error_Handler(void)
{
    /* 启动期 IWDG 尚未启动（app_main_init 末尾才开狗），死循环=永久挂死。
     * 无人值守节点改为立即复位重试：瞬时故障复位后恢复，持久硬件故障
     * 表现为周期复位重试（仍优于永久挂死）。运行期另有 IWDG 兜底。 */
    __disable_irq();
    NVIC_SystemReset();
}
```
（NVIC_SystemReset 经 main.h→stm32l4xx_hal.h→core_cm4.h 可用。）

### 2. stm32l4xx_it.c — 4 个 fault handler 主动复位
L67-85 四个 handler 体改 `NVIC_SystemReset();`，组前加注释：
```c
/* 致命 fault：启动期 IWDG 未起，死循环永久挂死；立即复位重试。
 * 不在 fault 上下文打印（栈可能已损坏，二次风险）；运行期另有 IWDG 兜底。 */
```
NMI（含非 ECCD 兜底 while(1)）与 DebugMon **不动**。

### 3. app_main.c — IWDG 启动点前移（覆盖任务创建期 configASSERT）
把 L91-94 的注释+`mcal_iwdg_init();` 移到 `app_task_create_all();`(L89) **之前**：
```c
    /* 看门狗在全部慢初始化（BMP280 I2C / DS18B20）完成后、任务创建前启动：
     * 杜绝启动期误复位，同时覆盖任务创建期 configASSERT 死循环（IWDG ~2s 被动复位）。
     * 启动→idle 首喂间隔 ms 级 ≪ 2s。随后 main 调 osKernelStart。 */
    mcal_iwdg_init();

    /* ============ 创建所有 FreeRTOS 任务（任务管理由 app_task 模块负责） ============ */
    app_task_create_all();
```
configASSERT 宏本身不动（关中断死循环 → IWDG 复位；此时 IWDG 已起）。

### 4. bsw_ina226.c — ERR→OK 恢复沿重写 CAL+Config
read() 中 L148-153（读成功后的 recovered 分支）改为：
```c
    /* ERR→OK 恢复沿：器件可能已掉电复位（CAL=0 → 电流/功率恒 0）或 init 曾失败
     * （CAL 从未写入），必须重写 CAL+Config。本帧数据采于旧配置，作废；
     * 下帧在新配置下读取有效数据（避免忙等 35ms 均值窗）。 */
    if (s_state == BSW_INA226_STATE_ERR)
    {
        if (mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_CAL, INA226_CAL_VALUE) != 0
            || mcal_i2c_write_reg16(s_i2c_id, s_dev_addr, INA226_REG_CONFIG, INA226_CONFIG_VALUE) != 0)
        {
            return BSW_INA226_ERR_I2C;   /* 配置失败：保持 ERR，下帧重试恢复 */
        }
        s_consec_err = 0U;
        s_state = BSW_INA226_STATE_OK;
        bsw_log("[INA226] recovered: CAL/Config rewritten\r\n");
        return BSW_INA226_ERR_I2C;       /* 本帧作废，下帧取新配置数据 */
    }
    s_consec_err = 0U;
```
其余（raw 拼装/换算/缓存/置 OK）不变。注意：原 L153 `s_consec_err = 0U;` 保留在非恢复路径。

### 5. bsw_bmp280.c — ERR→OK 恢复沿重跑 init
read() 读成功后（L267 `s_consec_err = 0U;` 之后、拼装 ADC 之前）插入：
```c
    /* ERR→OK 恢复沿：器件可能已复位（sleep 态数据停更）或 init 曾失败
     * （s_calib 全 0 → 假 0°C/0Pa），重跑完整 init（软复位+config+ctrl+calib）。
     * 本帧数据采于旧状态，作废；init 后首转换需数 ms，下帧读取有效数据。 */
    if (s_state == BSW_BMP280_STATE_ERR)
    {
        if (bsw_bmp280_init(s_i2c_id, s_dev_addr) != BSW_BMP280_OK)
        {
            return BSW_BMP280_ERR_I2C;   /* init 失败已置 ERR，下帧重试 */
        }
        bsw_log("[BMP280] recovered: re-initialized\r\n");
        return BSW_BMP280_ERR_I2C;       /* 本帧作废，下帧取新数据 */
    }
```
原 L282-285 的 recovered 日志分支删除（被上方覆盖；正常 OK 态读成功不再打 recovered）。
init 内部 2ms 忙等 + ~6 次 I2C（≤100ms 超时）仅在罕见恢复沿发生，IWDG 裕量充足。

### 6. bsw_node_id.h — STEP 300→500ms（留检测相位余量）
L54-57 改：
```c
/** 槽间距（ms）= 5×能量窗（当前 500ms）：本节点槽起点 = my_id × BSW_NODE_REPLY_STEP_MS
 *  与比特周期解耦。原 3×（300ms）恰等于最坏退让检测延迟（填窗100+确认200），
 *  零余量：各节点锚点（本地首次命中+会话时长）存在检测相位差，相邻槽位即相撞。
 *  5× 留出 200ms 相位余量（覆盖检测节拍门控 200ms 相位差），配合槽点发前监听兜底。 */
#define BSW_NODE_REPLY_STEP_MS   (5U * MCAL_SYS_CFG_ENERGY_WINDOW_MS)
```
L14 文件头注释 "当前 300 ms" → "当前 500 ms"。
自动传播（无需改值，仅更新注释中的当前值）：
- [app_scan.h#L50](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.h#L50) 注释 "49×...=14700 → 15000" → "49×500=24500 → 25000"；L61 "53000ms" → "63000ms"（4000+25000+4000+4000+13000+13000）。
- [app_scan_listen.h#L54](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.h#L54) 注释 "14700ms，步长300ms...16700ms" → "24500ms，步长500ms...26500ms"。
- 执行时 grep `14700|16700|15000|53000` 确认无其它硬编码残留（历史文档不改）。

### 7. app_scan_listen.c — 槽点发前监听（#6）+ 决选失败清表（#10）
(a) `_run_quiet_observe` 步骤 4（L531-532）改为：
```c
    /* 步骤 4：槽点到期先做发前监听：锚点抖动可能使他节点已提前开答，
     * 单窗 RMS²（最近 100ms 已采样）即时判强能量，补周期确认 200ms 延迟之不足。
     * 强能量在 bus → 退让不发射；否则配置发射机进入回发。 */
    if (bsw_adc_ringbuf_calc_rms_sq() > BSW_ADC_RINGBUF_STRONG_SIGNAL_THRESHOLD)
    {
        _reset_to_sweep("bus busy at slot start");
        return;
    }
    _enter_reply_1010(now_tick);
```
(b) `_run_sweep` 决选失败分支（L273-276）改为：
```c
    if (app_sweep_ident_select(s_ctx.amp_table, &f0_dhz, &f1_dhz) != 0)
    {
        /* 决选失败同步清幅度表（与偷看到期清表一致）：
         * 防上轮陈旧 max-hold 污染下轮决选 */
        memset(s_ctx.amp_table, 0, sizeof(s_ctx.amp_table));
        return;  /* 留在 SWEEP 重新监听 */
    }
```

### 8. bsw_freq_analyzer.h — 门限按 N·σ² 推导（#7）
L44-45 改：
```c
/** 噪声方差上界（ADC LSB²）：典型噪声方差 <10000（bsw_adc_ringbuf.h 自述），
 *  取 5× 裕量 = 50000，与 ringbuf 敏感门槛同值语义（RMS² 归一化均方值） */
#define BSW_FREQ_ANALYZER_NOISE_VAR_MAX    (50000U)

/** 能量阈值：Goertzel 输出未归一化 |X_k|²，白噪声单 bin 期望 N·σ²。
 *  按最大窗（400 点）×噪声方差上界推导 = 2e7：噪声（含 9-bin max ~3×均值）拒收；
 *  真实信号 |X_k|=N·A/2，A>22LSB 即通过（远低于实际扫频/1010 幅度）。
 *  幅度输出标度不变，相对幅值决选/幅度裕度消费端不受影响。 */
#define BSW_FREQ_ANALYZER_ENERGY_THRESHOLD (BSW_FREQ_ANALYZER_WINDOW_LEN * BSW_FREQ_ANALYZER_NOISE_VAR_MAX)
```
L100-101 注释更正：
```
 *          - Goertzel 功率随 num_samples² 缩放（信号），噪声功率亦随 N 增长（N·σ²）；
 *            绝对门限按最大窗×噪声方差上界推导，长短窗均拒噪声；
 *            幅度估计随 num_samples 缩放，SCAN_LISTEN 幅度表用相对幅值决选（缩放抵消）
```

### 9. bsw_bfsk_demod.c — 长间隙复位 + overflow 清理（#8）
(a) L44 后新增宏：
```c
/* 边沿间隙上限（ms）：>此值视为长静默，强制复位管道。
 * 必须 < 327.68ms（65536 tick @200kHz 单次回绕补偿极限，超过则 t_full 混叠可落合法频带），
 * 且 ≫ 合法最大边沿间隙（20Hz 半周期 25ms，bit 边界混合周期 ≤~50ms）。取 300ms。 */
#define DEMOD_MAX_EDGE_GAP_MS     300U
```
(b) ctx 结构 t_rise2 字段（L119）后新增：
```c
    uint32_t last_edge_tick;     /* 最近一次处理边沿的 ms 时间戳（长间隙检测用） */
```
(c) `_reset_all`（L166-174）内 `s_ctx.edge_state = EDGE_WAIT_RISE1;` 后加 `s_ctx.last_edge_tick = now_tick;`。
(d) `_reset_pipe`（L149-160）末尾加：
```c
    /* 复位即全新开始：清陈旧 overflow，防复位后 drain 误报致上层误丢半帧 */
    pipe->overflow = false;
```
(e) ISR CH1 WAIT_RISE1 分支（L544-548）：`s_ctx.t_rise1 = ccr1;` 后加 `s_ctx.last_edge_tick = now_tick;`。
(f) ISR CH1 WAIT_RISE2 分支：`s_ctx.t_rise2 = ccr1;`（L551）后、计算 t_high 前插入：
```c
            /* 长间隙保护：静默 >300ms 后 16 位计数器单次回绕补偿会混叠
             * （>327.68ms 的间隙模 65536 可落合法频带 → 伪 bit）。
             * 用 ms 时间戳判间隙，超限则复位管道、以本上升沿全新起测。 */
            if ((uint32_t)(now_tick - s_ctx.last_edge_tick) > DEMOD_MAX_EDGE_GAP_MS)
            {
                _reset_all(now_tick);
                s_ctx.t_rise1 = ccr1;
                s_ctx.edge_state = EDGE_WAIT_FALL;
                s_ctx.last_edge_tick = now_tick;
                return;
            }
```
正常路径末尾（L602-603 `s_ctx.edge_state = EDGE_WAIT_FALL; s_ctx.t_rise1 = s_ctx.t_rise2;` 处）加 `s_ctx.last_edge_tick = now_tick;`。
(g) ISR CH2 分支（L607-615）：状态检查通过后、`s_ctx.t_fall = ccr2;` 前插入：
```c
        if ((uint32_t)(now_tick - s_ctx.last_edge_tick) > DEMOD_MAX_EDGE_GAP_MS)
        {
            _reset_all(now_tick);   /* 长静默：复位，等下一个上升沿全新起测 */
            return;
        }
```
`s_ctx.t_fall = ccr2;` 后加 `s_ctx.last_edge_tick = now_tick;`。

### 10. app_freq_detector.c — SCAN_LISTEN 每窗注入（#9）
L175-188 步骤 4 改：
```c
    // 步骤 4：注入 FSM 事件。
    // SCAN_LISTEN：每分析窗都注入——幅度表 max-hold 需要同频峰值更新，
    //              去重会吞掉驻留期内更高的满窗幅度（首中常为跨边界部分窗，偏低）；
    //              注入仅喂幅度表（无状态转换），每 200ms 一次安全。
    // SCAN：保持频率变化去重——1010 检测依赖 f0/f1 切换事件，同频无需重复注入。
    if (st == NODE_SCAN_LISTEN || result.freq_dhz != s_prev_freq)
    {
        bool freq_changed = (result.freq_dhz != s_prev_freq);
        s_prev_freq = result.freq_dhz;

        app_node_fsm_on_sweep_detected(result.freq_dhz, result.amplitude, now_tick);

        if (freq_changed)
        {
            bsw_log("[FreqDetector] freq changed: %u.%uHz (energy=%lu)\r\n",
                    (unsigned)(result.freq_dhz / 10U), (unsigned)(result.freq_dhz % 10U),
                    (unsigned long)result.energy);
        }
    }
```
（日志仅频率变化时打，避免 SCAN_LISTEN 每 200ms 刷屏。）

## Assumptions & Decisions（假设与已定决策）

1. **#4 选主动复位而非提前开狗**：保持 IWDG 末尾启动设计（慢初始化不误复位）；fault/Error_Handler 立即复位（比等 IWDG 2s 更快，且覆盖启动期）。持久硬件故障→周期复位重试，无人值守场景优于永久挂死。不在 fault 上下文打印（栈可能损坏）。configASSERT 宏不动，IWDG 前移到任务创建前覆盖其唯一 pre-IWDG 窗口。
2. **#5 恢复沿作废本帧**：无法区分"总线瞬断（器件配置完好）"与"器件复位（配置丢失）"，统一重配置+作废本帧最安全；下帧（5s 快重试或 5min 正常周期）取新数据。不忙等转换窗（INA226 35ms / BMP280 数 ms）。恢复沿 state 置 OK（器件确已在线且配置就绪），本帧返回 ERR_I2C 仅表示"本帧数据无效"。
3. **#6 STEP=500ms + 发前监听组合**：单纯增大 STEP 只平移相撞带 (S-D, S+D) 不消除；发前单窗监听把槽点时刻的有效检测延迟从 ~300ms 降到 ~0（窗已采满）。组合后残余相撞带仅 |δ|≈S±20ms（他节点恰在槽点前 <20ms 起发、部分窗能量未过阈）——远窄于原 (0,600)。δ≤200ms（门控相位差）与 δ=400ms（首中差一频点）均安全。时序宏全推导自动传播，上游 WAIT_1010 窗口 53→63s（恢复变慢但有界，可接受）。残余风险诚实记录：彻底消除需协议级锚点对齐（无共享时钟，改动大），本轮不做。
4. **#7 只改门限不改功率标度**：幅度输出 sqrt(energy)×0.5 不变 → 70% 相对表决、REPLY_MIN_AMPLITUDE_MARGIN=50 等消费端零影响。门限 2e7 对噪声（最坏 9-bin max ~1.5e7）有裕量，对真实信号（≥1e9 饱和）裕量巨大。噪声方差上界 50000 = 5×典型 10000，与 ringbuf 敏感门槛同值（现场可按信噪比调）。
5. **#8 间隙门槛 300ms**：< 327.68ms 混叠限、≫ 50ms 合法上界。ms 时间戳（ISR 已有）判间隙，16 位计数器无法自判多回绕。_reset_pipe 清 overflow：复位已丢 bit，陈旧上报只会误丢复位后的好数据；真实溢出通知丢失一次可接受（proto 滑搜帧头+CRC 自恢复）。
6. **#9 按状态分流注入**：SCAN_LISTEN 每窗注入（on_sweep_detected 仅喂幅度表，已读码确认无状态转换）；SCAN 保留去重（1010 切换检测语义）。日志仅变化时打。
7. **#10 失败清表与既有清表点一致**（enter/giveup/偷看到期），成功路径不清（握手期门禁已挡累积，giveup 时 enter 清）。
8. 本轮范围严格 #4–#10，不触碰低危 21 项及其余清单；历史文档不改。

## Verification（验证）

1. **Keil 编译**：
   ```powershell
   $log='C:\Users\hp\AppData\Local\Temp\bfsk_build_remaining.log'; $p=Start-Process -FilePath 'D:\Keil5\UV4\UV4.exe' -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o',$log -Wait -PassThru; "ExitCode=$($p.ExitCode)"
   ```
   期望 ExitCode=0，日志 0 Error/0 Warning（重点：demod ISR 新字段/宏无告警、analyzer 门限宏无重定义、INA226/BMP280 恢复分支无 unused）。
2. **grep 自检**：
   - main.c/it.c：Error_Handler 与 4 fault handler 含 NVIC_SystemReset，无 `while (1) { }` 残留（NMI 非 ECCD 兜底除外）。
   - app_main.c：mcal_iwdg_init 在 app_task_create_all 之前。
   - bsw_ina226.c/bsw_bmp280.c：恢复沿重配置分支存在；BMP280 旧 recovered 日志分支已移除。
   - bsw_node_id.h：STEP=5U×能量窗；全工程无 14700/16700/15000/53000 硬编码残留（注释已更新）。
   - app_scan_listen.c：发前监听 + 决选失败 memset 存在。
   - bsw_freq_analyzer.h：ENERGY_THRESHOLD = WINDOW_LEN×NOISE_VAR_MAX（=2e7），无 5000U 残留。
   - bsw_bfsk_demod.c：DEMOD_MAX_EDGE_GAP_MS/last_edge_tick/_reset_pipe overflow=false 存在；ISR 三处间隙检查/时间戳更新齐全。
   - app_freq_detector.c：`st == NODE_SCAN_LISTEN ||` 注入条件存在。
3. **数值核对**：STEP=500 → worst slot 25000、WAIT_1010=63000、QUIET_MAX=26500；门限 400×50000=20000000 < UINT32_MAX；300 < 327.68。
4. 本轮不做硬件在环。板级回归建议：启动故障注入（拔传感器上电）应复位重试而非挂死；多节点（相邻地址）同时恢复建链不相撞；静默 >350ms 后首帧不误码；LINKED 静默期不误回落。
