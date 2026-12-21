# ECC/NMI 修复：Flash 双比特 ECC 触发 NMI 死循环致设备永久挂死

## Summary（做什么 / 为什么）

**问题**：[stm32l4xx_it.c#L29-L32](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_it.c#L29-L32)
`NMI_Handler()` 为 `while (1) { }`。STM32L476 的 Flash 双比特 ECC 错误（ECCD）**硬连线到 NMI**，
一旦发生即进入死循环。而启动阶段首次直读 Flash 配置页发生在独立看门狗初始化**之前**：

- [app_main.c#L65](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_main/app_main.c#L65)
  `bsw_freq_storage_load_local_addr()`（app_init_all 内）直读配置页；
- [app_node_fsm.c#L303](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L303)
  `app_msg_freq_init()` → [app_msg_freq.c#L147](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_msg_freq/app_msg_freq.c#L147)
  `bsw_freq_storage_load_all()` 直读配置页；
- 二者均早于 [app_main.c#L94](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_main/app_main.c#L94)
  `mcal_iwdg_init()`（开狗在 app_main_init 末尾）。

后果链：配置页某 64-bit 双字出现双比特 ECC（读扰动/老化/宇宙射线等）→ 启动首次读即触发 NMI →
`while(1)` 挂死 → 此时 IWDG 尚未启动 → **无任何复位源，设备永久挂死、无法自动恢复**。
即便运行期发生，IWDG 也只能被动复位；若损坏是持久性的，复位后再读再 NMI → boot loop。

**修复（仅改 stm32l4xx_it.c 的 NMI_Handler 一处）**：检测 `FLASH_ECCR.ECCD`，按出错地址分类恢复：
- **配置数据页**（Bank2 末页 `0x080FF800~0x080FFFFF`）：清 ECCD 后 `return`。双比特 ECC 不阻断总线，
  该次数据读以垃圾值完成；上层 magic/合理性/版本校验拒收垃圾并回退默认配置，设备正常启动，
  避免 boot loop，且可经握手/串口重建（重写）配置页。
- **其他地址**（代码区取指等）：清 ECCD 后 `NVIC_SystemReset()`。return 会重新取指执行不可信指令
  或反复 NMI，必须复位；瞬时错误复位后即恢复。
- 非 ECCD 的 NMI（本工程未启用其他源）：保留原 `while(1)` 兜底。

## Current State Analysis（现状，本轮已重新读码确认）

### NMI 与故障出口现文（stm32l4xx_it.c L29-L52）
`NMI_Handler` / `HardFault_Handler` / `MemManage_Handler` / `BusFault_Handler` / `UsageFault_Handler`
全部 `while (1) { }`，无任何 ECCD 处理。

### Flash 配置页直读点（无 ECC 防护）
- [bsw_freq_storage.c#L302](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L302)
  `load_all`：`const freq_config_t *p_config = (const freq_config_t *)FREQ_STORAGE_ADDR;` 后 deref magic/频点/地址。
- [bsw_freq_storage.c#L424](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L424)
  `load_local_addr`：同样直读 deref magic/version/local_addr。
- 配置页地址宏（[L28-L38](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L28-L38)）：
  `FREQ_STORAGE_ADDR = 0x08000000 + 1024*1024 - 2048 = 0x080FF800`；编译期一致性检查
  `0x08080000 + 255*2048 == FREQ_STORAGE_ADDR` 通过（=0x080FF800）。
  **注意：L25 注释写的 `0x080FFE00` 是错的**，实际宏与编译期检查均为 `0x080FF800`，
  配置页范围 `0x080FF800~0x080FFFFF`（Bank2 末页 2KB）。本修复以实际宏值为准。

### 启动顺序（首读早于开狗）
[app_main_init#L79-L97](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_main/app_main.c#L79-L97)：
`mcal_init_all → bsw_init_all → app_init_all → bsw_log → app_task_create_all → mcal_iwdg_init`。
`bsw_init_all` 内 [bsw_init.c#L79](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_init/bsw_init.c#L79)
`bsw_freq_storage_init()` 仅创建互斥量、**不读 Flash**；首次真正读 Flash 在 app_init_all
（app_main.c:65 load_local_addr、app_node_fsm_init→app_msg_freq_init load_all），均早于 :94 开狗。

### ECCR 寄存器位（stm32l476xx.h L7656-L7673，本轮核实）
- `ADDR_ECC[18:0]`（bit0-18，掩码 0x7FFFF）：出错双字的 **Bank 内字节偏移**（19 位恰覆盖 512KB/Bank）。
- `BK_ECC`（bit19）：出错 Bank（0=Bank1@0x08000000，1=Bank2@0x08080000）。
- `SYSF_ECC`（bit20）：错误位于系统 Flash（非主 Flash）。
- `ECCIE`（bit24）：仅使能 **单比特纠正 ECCC** 中断（走 FLASH_IRQn，本工程未使能）。
- `ECCC`（bit30）：单比特已纠正（w1c）。
- `ECCD`（bit31）：双比特检测（w1c），**硬连线 NMI，不可屏蔽**。
- **L476 无 ECCD2/ECCC2**：HAL [stm32l4xx_hal_flash.h#L534-L541](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Drivers/STM32L4xx_HAL_Driver/Inc/stm32l4xx_hal_flash.h#L534-L541)
  仅 L4P5/Q5/R5/R7/R9/S5/S7/S9 用双标志；L476 走单标志分支 `FLASH_FLAG_ECCD = FLASH_ECCR_ECCD`，
  双 Bank 由 `BK_ECC` 区分。故本修复只需检 `FLASH_ECCR_ECCD` 一位。

### 唯一 NMI 源 = ECCD
全工程 grep `CSSON/EnableCSS`：命中均在 HAL 库/CMSIS 头（定义），**应用代码未启用 CSS**；
系统时钟用 HSI（非 HSE）。故 NMI 唯一来源即 Flash ECCD，无其他源需处理。

### 校验链已能拒收垃圾（return 降级的前提）
- `load_all`（[L304-L370](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L304-L370)）：
  magic≠FREQ_MAGIC → 输出已置 0/UNKNOWN/INVALID 并 return -1；即便 magic 侥幸匹配，
  频点合理性（非 0/非 0xFFFF/范围）+ 单位版本门禁 + `_validated_addr/_validated_local_addr` 仍拒收。
- `load_local_addr`（[L426-L434](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L426-L434)）：
  magic≠FREQ_MAGIC → INVALID → return -1 → app_main.c:65 回退编译期 LOCAL_ADDRESS。
- 运行期 `app_msg_freq_persist` / `save_local_addr` 先 load 再 save_all（整页擦写），
  会**重写配置页修复损坏**，后续读恢复正常。

### IWDG 现状（上一轮已实现）
[mcal_clock.c#L98-L118](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/MCAL/mcal_clock/mcal_clock.c#L98-L118)
`mcal_iwdg_init`（~2s，idle hook 喂狗），在 app_main_init 末尾启动。故障出口死循环靠 IWDG 被动复位
（task_iwdg_watchdog.md 决策3）——但**启动期首读早于开狗**，IWDG 救不了启动期 ECCD 挂死。

### 代码区与配置页不重叠
scatter（[BFSK.sct](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/MDK-ARM/BFSK/BFSK.sct)）
ER_IROM1 起 0x08000000；当前 Code≈61924（~60KB）全部落 Bank1 低地址，配置页 0x080FF800（Bank2 末页）
为纯数据区。精确范围判定保证：仅配置页 ECC 走 return，任何代码区 ECC 走 reset。

## Root Cause（机理）

1. NMI_Handler 无差别 `while(1)`，把"可恢复的 Flash 数据读 ECC 错误"当成致命故障挂死。
2. 启动期首次 Flash 读早于 IWDG 初始化，挂死后无复位源 → 永久挂死（比运行期更严重）。
3. 双比特 ECC 在 L4 上**不阻断 AHB 总线**：数据读以垃圾值完成并脉冲 NMI（Cortex-M4 在该 LDR
   完成后取 NMI，栈中 PC 为下一条指令，return 即续跑）；而**取指**双比特 ECC 若 return 会重新
   取指 → 反复 NMI（等效挂死），故代码区必须复位。原代码未区分这两类，一律挂死。

## Proposed Changes（逐文件 what/why/how）

### stm32l4xx_it.c — NMI_Handler 分类恢复（唯一改动文件、唯一改动点）

将 `void NMI_Handler(void) { while (1) { } }` 替换为：

```c
void NMI_Handler(void)
{
    /* Flash 双比特 ECC 错误（ECCD）硬连线到 NMI，是本工程唯一启用的 NMI 源
     * （系统时钟用 HSI、未启用 CSS）。原 while(1) 会使设备永久挂死：启动阶段
     * app_init_all 首次直读 Flash 配置页早于 mcal_iwdg_init，挂死时连看门狗
     * 复位都尚未就绪。改为按出错地址分类恢复：
     *  - 配置数据页（Bank2 末页 0x080FF800~0x080FFFFF）：双比特 ECC 不阻断总线，
     *    该次数据读以垃圾值完成并触发 NMI；清标志后 return 让上层继续，
     *    magic/合理性/版本校验拒收垃圾并回退默认配置，避免"复位→再读→再 NMI"
     *    的 boot loop，设备仍正常启动并可经握手/串口重建配置。
     *  - 其他地址（代码区取指等）：return 会重新取指执行不可信指令或反复 NMI，
     *    直接系统复位；瞬时错误复位后恢复，持久代码损坏属固件级故障须重刷。 */
    uint32_t eccr = FLASH->ECCR;

    if ((eccr & FLASH_ECCR_ECCD) != 0U)
    {
        /* 出错绝对地址 = Bank 基址 + Bank 内字节偏移 ADDR_ECC[18:0] */
        uint32_t bank_base = ((eccr & FLASH_ECCR_BK_ECC) != 0U)
                             ? 0x08080000U : 0x08000000U;
        uint32_t fail_addr = bank_base + (eccr & FLASH_ECCR_ADDR_ECC);

        /* 写 1 清 ECCD（w1c）；其余位写 0 无副作用（ECCC 同 w1c，ECCIE 本就关闭） */
        FLASH->ECCR = FLASH_ECCR_ECCD;

        /* 仅配置数据页（非系统 Flash）允许 return 降级，靠上层校验拒收垃圾 */
        if (((eccr & FLASH_ECCR_SYSF_ECC) == 0U)
            && (fail_addr >= 0x080FF800U) && (fail_addr <= 0x080FFFFFU))
        {
            return;
        }

        NVIC_SystemReset();
    }

    /* 其他 NMI 源（本工程未启用）：保留原死循环兜底，运行期由 IWDG 复位 */
    while (1) { }
}
```

说明：
- `FLASH` / `FLASH_ECCR_*` 来自 stm32l476xx.h，`NVIC_SystemReset` 来自 core_cm4.h，
  均经 [main.h#L30](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Inc/main.h#L30)
  `#include "stm32l4xx_hal.h"` 引入，it.c 已 include main.h，**无需新增头文件**。
- 配置页范围用实际宏值 `0x080FF800~0x080FFFFF`（非注释误写的 0x080FFE00）。
- 仅检 `FLASH_ECCR_ECCD`（L476 单标志），清标志只写 ECCD 位，不动 ECCC/ECCIE。

### 不动的部分
- HardFault/MemManage/BusFault/UsageFault：仍 `while(1)`，由 IWDG 运行期被动复位（本项只处理 ECC/NMI）。
- bsw_freq_storage.c / app_msg_freq.c / app_main.c / mcal_clock.c：全部不动
  （校验链与 IWDG 已就绪，return 降级直接复用）。
- bsw_freq_storage.c L25 注释误写 0x080FFE00：属既有文档瑕疵，不在本项范围，仅在此记录，不改码。

## Assumptions & Decisions（假设与已定决策）

1. **双比特 ECC 数据读完成语义（RM0351）**：L4 Flash 双比特 ECC 不产生总线错误/停顿，
   读以未纠正的垃圾值完成并脉冲 NMI；Cortex-M4 在触发读的 LDR 完成后取 NMI（栈 PC=下一指令），
   return 续跑、垃圾值进入上层校验被拒。取指双比特 ECC 若 return 会重新取指 → 反复 NMI，
   故代码区必须 reset。这是分类恢复的硬件依据。
2. **选"配置页 return + 代码区 reset"而非"一律 reset"**：一律 reset 虽更简，但持久配置页损坏会
   reset→再读→再 NMI→boot loop，设备仍无法启动；return 降级让设备带默认配置正常启动并经握手/串口
   重写修复，自动恢复能力最强，契合"无法自动恢复"的修复目标。配置页是唯一经指针直读的数据区且校验链
   完备，return 的垃圾值被完全 containment，安全。
3. **精确范围判定（0x080FF800~0x080FFFFF）而非整 Bank2**：即使将来代码扩入 Bank2，也只有配置页
   ECC 走 return，任何代码区 ECC 走 reset，严格安全。配置页内仅 2 个已编程双字（0x080FF800/0x080FF808），
   其余为擦除态（读不产生 ECC），故该页 ECCD 必为配置数据读。
4. **SYSF_ECC 守卫**：系统 Flash 错误（ADDR_ECC 指系统存储区）不属配置页，走 reset。
5. **非 ECCD NMI 保留 while(1)**：本工程无其他 NMI 源（CSS 未启用），保留原语义最小改动；
   运行期若有未知源由 IWDG 兜底复位。
6. **单比特 ECCC 不受扰**：ECCIE 未使能，单比特纠正无中断；本处理只检/清 ECCD，不触碰 ECCC。
7. **ADDR_ECC 为 Bank 内字节偏移**：19 位恰覆盖 512KB/Bank，绝对地址=Bank 基址+偏移；
   配置双字 0x080FF800/0x080FF808 均落在判定范围内。

## Verification（验证）

1. **Keil 编译**（Start-Process -Wait 取 ExitCode）：期望 0 Error / 0 Warning。
2. **静态自检（grep）**：it.c NMI_Handler 出现 `FLASH_ECCR_ECCD` 检测、`FLASH->ECCR = FLASH_ECCR_ECCD` 清标志、
   `0x080FF800`/`0x080FFFFF` 范围判定、`NVIC_SystemReset`；其余文件零改动。
3. **逐路径逻辑复核**：
   - 正常启动（配置页无 ECC）：NMI 不触发，行为零变化。✓
   - 配置页双字双比特 ECC（启动首读）：NMI→清 ECCD→fail_addr 落配置页→return→垃圾 magic 被拒→
     回退默认配置→正常启动（不挂死、不 boot loop）。✓
   - 配置页持久损坏：每次读各触发一次 NMI 并 return，校验持续拒收；设备带默认配置运行，
     经握手 persist / 串口 save_local_addr 整页重写修复。✓
   - 代码区取指双比特 ECC：fail_addr 不在配置页→NVIC_SystemReset；瞬时错误复位后恢复。✓
   - 系统 Flash ECC（SYSF_ECC=1）：守卫拦截→reset。✓
   - 单比特 ECCC：ECCIE 未使能、无中断；本处理不触碰 ECCC，零扰。✓
   - 非 ECCD NMI（未启用）：落 while(1) 兜底，运行期 IWDG 复位。✓
4. 本轮不做硬件在环；仅 stm32l4xx_it.c NMI_Handler 一处改动。

## 复确认结论（本轮重新读码）

ECC/NMI 问题**真实存在**：NMI_Handler=while(1)（it.c:29-32），Flash 配置页经指针直读
（bsw_freq_storage.c:302/424），启动首读（app_main.c:65 / app_msg_freq.c:147）早于 mcal_iwdg_init
（app_main.c:94），双比特 ECCD 硬连线 NMI → 启动期挂死且无复位源 → 永久挂死无法自动恢复。
本轮核实：L476 用单 ECCD 标志（无 ECCD2，BK_ECC 区分 Bank）；CSS 未启用，ECCD 是唯一 NMI 源；
配置页实际地址 0x080FF800（注释 0x080FFE00 有误）；校验链完备可拒收垃圾；代码区与配置页不重叠。
修复仅在 NMI_Handler 按出错地址分类恢复（配置页 return 降级 / 代码区 reset），最小改动、复用既有校验与 IWDG。

## 实施与验证结果（已闭环）

编辑已落地（仅 stm32l4xx_it.c NMI_Handler 一处，+33 行、0 删除；原 `while(1)` 保留为非 ECCD 兜底）：
- [stm32l4xx_it.c#L29-L65](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_it.c#L29-L65)：
  读 `FLASH->ECCR`（L41）→ 检 `FLASH_ECCR_ECCD`（L43）→ 算 fail_addr=Bank 基址+ADDR_ECC（L46-L48）
  → 写 1 清 ECCD（L51）→ 配置页范围+SYSF 守卫判定 return（L54-L58）/ 否则 NVIC_SystemReset（L60）
  → 非 ECCD 落 while(1) 兜底（L64）。
- 所需符号（FLASH/FLASH_ECCR_* 来自 stm32l476xx.h、NVIC_SystemReset 来自 core_cm4.h）经 main.h→stm32l4xx_hal.h
  引入，it.c 原已 include main.h，**无新增头文件**。配置页范围用实际宏值 0x080FF800~0x080FFFFF。

验证：
1. **Keil 编译 ExitCode=0，`0 Error(s), 0 Warning(s)`**（仅 stm32l4xx_it.c 增量重编+链接+hex，
   Code=62024 RO=2368 RW=348 ZI=23124；较 A-5 的 61924 增 100 字节，即本 NMI 分类恢复逻辑）。
   日志尾部"File permission denied"为沙箱元数据观测、非编译失败（hex 已生成、0/0）。
2. grep 核对：it.c NMI_Handler 内 `FLASH->ECCR` 读（L41）/清（L51）、`FLASH_ECCR_ECCD` 检（L43）、
   `FLASH_ECCR_BK_ECC`（L46）/`FLASH_ECCR_ADDR_ECC`（L48）/`FLASH_ECCR_SYSF_ECC`（L54）、
   范围 `0x080FF800`/`0x080FFFFF`（L55）、`NVIC_SystemReset`（L60）各就位。
   git diff --stat 确认本轮仅 it.c +33（其余 A 系列改动属已闭环项）。
3. 逐路径复核通过：
   - 正常启动（配置页无 ECC）：NMI 不触发，零行为变化。
   - 配置页双字双比特 ECC（启动首读 load_local_addr/load_all）：BK_ECC=1、ADDR_ECC=0x7F800/0x7F808
     → fail_addr=0x080FF800/0x080FF808 落范围 → 清 ECCD → return → 垃圾 magic 被拒
     → 回退默认配置（LOCAL_ADDRESS / NOT_LOCKED）正常启动，不挂死、不 boot loop。
   - 配置页持久损坏：每次读各触发一次 NMI 并 return，校验持续拒收；设备带默认配置运行，
     经握手 persist / 串口 save_local_addr 整页擦写修复损坏页。
   - 代码区取指双比特 ECC：fail_addr 落 Bank1 代码区（不在配置页）→ NVIC_SystemReset；
     瞬时错误复位后重新取指恢复；持久代码损坏属固件级故障须重刷（与 IWDG 被动复位同取舍）。
   - 系统 Flash ECC（SYSF_ECC=1）：守卫 `(eccr & SYSF_ECC)==0` 为假 → 跳过 return → reset。
   - 单比特 ECCC：ECCIE 未使能、无中断；清标志只写 ECCD 位（bit31），ECCC（bit30）写 0 不清、零扰。
   - 非 ECCD NMI（本工程未启用其他源）：跳过 if 块 → while(1) 兜底，运行期 IWDG 复位。
   - 清标志安全性：`FLASH->ECCR = FLASH_ECCR_ECCD` 仅 bit31 写 1（w1c 清 ECCD），
     ECCC/ECCIE/状态位写 0 无副作用（ECCIE 本就关闭）。

ECC/NMI 已修复闭环。本轮仅处理 ECC/NMI；B 类项未动，留待后续。

## 再确认（权威资料佐证 + 用户签核，应要求反复核实）

用户要求再次确认修改完全正确、不影响正常功能。本轮补充核实如下：

### 硬件语义经权威资料坐实（与实现一致）
- ST 官方社区《Handling ECCD error during flash read on stm32l4》
  (https://community.st.com/t5/stm32-mcus-products/handling-eccd-error-during-flash-read-on-stm32l4/td-p/457070)：
  RM0351 §3.3.2 ECCD→NMI；NMI 内清 ECCD 后 return "the program can move on"（数据读完成、续跑）；
  明确建议".text 代码区出错不要继续……应检查错误是否来自已知用户数据地址"——与本修复
  "配置数据页 return / 代码区 reset"分类完全一致；原 while(1) 会"essentially bricked"。
- CSDN《STM32L4xx FLASH 密钥安全存储实战》(https://blog.csdn.net/weixin_29194693/article/details/171370279)：
  双 bit 错误"硬件置位 ECCD 标志，但不阻止数据读出！读出的数据已是错误值"——坐实数据读完成语义。
  （该文寄存器名写作 FLASH->SR 系笔误，L476 实为 FLASH->ECCR，本修复已用正确寄存器。）

### 代码侧补充核实
- 唯一数据区：全工程 grep 指针直读 Flash，应用代码仅 bsw_freq_storage.c 配置页一处
  （其余 0x080 命中为注释/宏/DSP q31 常量 0x080B86C1 非地址）。范围判定正确归类所有数据读 ECC。
- 唯一 NMI 源：CSS 未启用（HSI），HAL_RCC_NMI_IRQHandler 未被调用；ECCD 是唯一 NMI 源。
- 正常功能零影响：正常运行无 ECC→NMI 从不触发→行为零变化；仅故障时由挂死改为恢复/复位。
  单比特 ECCC 自动纠正、ECCIE 未使能无中断，不受扰。
- 缓存：应用代码不直接操作 Flash 缓存（命中均在 HAL 库内部，HAL_Init/Erase/Program 自管理）；
  本 NMI 不编程 Flash，无缓存顾虑。
- 无 NMI 风暴：配置页仅启动 + 偶发 persist/save 读取（有限次、无紧循环），persist/save 整页重写修复损坏。
  社区 EEPROM"NMI 内重写 0"方案适用高频读数据日志，对本工程属过度设计，未采用。

### 用户签核
- 恢复策略：**认可分类恢复**（配置页损坏→带默认配置启动+重新建链/串口修复；代码区损坏→复位）。
- 生产约束（bootloader/其他 Flash 数据区）：**不确定**。当前精确范围判定对现有代码已完全正确；
  配置页之外的任何 ECC 错误均走 reset（安全复位、不挂死），非 ECCD NMI 走 while(1)+IWDG 兜底，
  最坏情况设备亦不永久挂死。若日后确认其他经指针直读的 Flash 数据区，再将其地址纳入"数据页 return"
  判定（不臆测扩展，避免把代码区误判为数据区）。

结论：修改完全正确，正常功能零影响，已闭环。