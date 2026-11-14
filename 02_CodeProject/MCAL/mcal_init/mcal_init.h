/**
 * @file    mcal_init.h - MCAL 层初始化聚合入口
 * @brief   由顶层 boot 顺序调用，一次性完成全部 MCAL 外设初始化。
 *
 * 依赖方向：APP → BSW → MCAL。MCAL 是全系统共享底座，
 * 本层 init 只负责 MCAL 自身外设，不感知 BSW / APP 的存在。
 */
#ifndef MCAL_INIT_H
#define MCAL_INIT_H

#ifdef __cplusplus
extern "C" {
#endif

/* ========== MCAL 层初始化聚合 ========== */
/* 按依赖顺序依次调用各 mcal_xxx_init()，顺序见 mcal_init.c。
 * 由顶层 app_main_init() 于开机阶段调用。 */
void mcal_init_all(void);

#ifdef __cplusplus
}
#endif

#endif /* MCAL_INIT_H */

