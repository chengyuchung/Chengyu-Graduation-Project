/**
 * @file    mcal_clock.h
 * @brief   系统时钟初始化 - MCAL 层
 * @note    替代 CubeMX 的 SystemClock_Config() + PeriphCommonClock_Config()
 *          配置 HSI+PLL → 80MHz SYSCLK，并启用 PLLSAI1 给 ADC
 */

#ifndef MCAL_CLOCK_H
#define MCAL_CLOCK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief   初始化系统时钟 + 外设时钟
 * @note    必须在所有 MCAL 模块初始化之前调用
 *          失败会调用 Error_Handler()（由 main.c 提供）
 */
void mcal_clock_init(void);

/* ========== IWDG 独立看门狗（LSI 驱动，系统安全网；共置时钟域模块） ==========
 * 超时 = 预分频 × 重装载 / LSI。标称 LSI=32kHz：64 × 1000 / 32000 = 2.0s。
 * LSI 有容差（保守按 ±10%）：最短 64×1000/35200 ≈ 1.82s，最长 ≈ 2.22s。
 * 远大于全工程最长合法忙等（保守 <500ms，典型 ~120ms），正常工况不误复位。 */
#define MCAL_IWDG_PRESCALER        IWDG_PRESCALER_64   /* /64 → tick=2ms@32kHz */
#define MCAL_IWDG_RELOAD           1000U               /* 重装载值（≤4095） */

/**
 * @brief   启动 IWDG（自动开 LSI）+ 调试冻结 + 立即喂狗
 * @note    须在全部 MCAL/BSW/APP 初始化与任务创建完成后调用（杜绝启动期误复位）；
 *          一旦启动不可软件停止（仅复位可停）；首喂之后由 idle hook 周期喂狗。
 *          失败调用 Error_Handler()。
 */
void mcal_iwdg_init(void);

/**
 * @brief   喂狗（快寄存器写 KR=0xAAAA，无阻塞）
 * @note    由 FreeRTOS idle hook 周期调用；idle 停跑即停止喂狗 → IWDG 超时复位。
 */
void mcal_iwdg_refresh(void);

#ifdef __cplusplus
}
#endif

#endif /* MCAL_CLOCK_H */
