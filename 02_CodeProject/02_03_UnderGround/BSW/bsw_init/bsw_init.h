/**
 * @file    bsw_init.h - BSW 层初始化聚合入口
 * @brief   由顶层 boot 顺序调用，一次性完成全部 BSW 模块初始化。
 *
 * 依赖方向：APP → BSW → MCAL。BSW 层初始化只负责本层模块，
 * 其依赖的 MCAL 外设须已由 mcal_init_all() 完成。
 */
#ifndef BSW_INIT_H
#define BSW_INIT_H

#ifdef __cplusplus
extern "C" {
#endif

/* ========== BSW 层初始化聚合 ========== */
/* 按依赖顺序依次调用各 bsw_xxx_init()，顺序见 bsw_init.c。
 * 由顶层 app_main_init() 于开机阶段调用（mcal_init_all 之后）。 */
void bsw_init_all(void);

#ifdef __cplusplus
}
#endif

#endif /* BSW_INIT_H */
