/**
 * @file    app_msg_freq.h
 * @brief   消息频率管理模块 - 频点定义和映射管理
 * 
 * @details
 * 功能：
 * - 定义通信频点（START ~ END，步进 STEP，当前 20~100Hz / 10Hz，0.1Hz 单位，全部宏推导）
 * - 频率到索引的映射与验证（容差 = STEP/2）
 * - 【唯一权威源】持有上行/下行运行时频对 + 当前活动链路方向
 * - 【唯一落盘口】封装 Flash 持久化（bsw_freq_storage）
 * 
 * 架构说明：
 * - 从 app_node_fsm 分离出频点表相关的通用工具，并收拢了原先散落在
 *   app_node_fsm（s_ctx.uplink_freq / downlink_freq / active_link_is_uplink）
 *   和本模块两处的频点状态，消除双份真相
 * - app_scan_listen、app_scan、app_link、app_frame_handler、app_msg_send
 *   一律通过本模块读写频点，不得自行保存副本
 * - 职责边界：只管"频点数据 + 持久化"，不管"何时切换状态"，
 *   状态跳转仍由 app_node_fsm 负责
 * 
 * 模块职责：
 * 1. 维护频点表（由宏生成），提供频率与索引的双向转换与验证
 * 2. 持有上行/下行频对与活动方向的运行时状态
 * 3. 封装 Flash 读写，提供 init() / persist() 单一出入口
 * 
 * 初始化：
 * - app_msg_freq_init() 必须在系统启动时调用一次（内部含 Flash 读回）
 * - 频点表工具函数（is_valid / to_index / from_index）无状态，可随时调用
 * 
 * 使用示例：
 * 1. 启动：app_msg_freq_init();
 * 2. 验证频率：app_msg_freq_is_valid(f_dhz)
 * 3. 读频对：const app_freq_pair_t *p = app_msg_freq_uplink();  // 或 downlink()/tx_pair()
 * 4. 建链成功后落盘：app_msg_freq_set_uplink(f0, f1); app_msg_freq_persist(now_tick);
 * 
 * @dependency bsw_freq_storage.h   (Flash 持久化)
 */

#ifndef APP_MSG_FREQ_H
#define APP_MSG_FREQ_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#include "mcal_syscfg.h"   /* 扫频范围与全部时间参数单一真相（内含 mcal_dac.h 的 0.1Hz 单位宏） */

/* ============================================================================ */
/* 公开常量定义                                                                  */
/* ============================================================================ */

/**
 * @brief 通信频点起始频率（0.1Hz 单位，对应 20Hz，源自 mcal_syscfg 单一真相）
 */
#define APP_MSG_FREQ_START              (MCAL_SYS_CFG_SWEEP_START_DHZ)

/**
 * @brief 通信频点终止频率（0.1Hz 单位，对应 100Hz，源自 mcal_syscfg 单一真相）
 */
#define APP_MSG_FREQ_END                (MCAL_SYS_CFG_SWEEP_END_DHZ)

/**
 * @brief 通信频点频率步进（0.1Hz 单位，对应 10Hz，源自 mcal_syscfg 单一真相）
 */
#define APP_MSG_FREQ_STEP               (MCAL_SYS_CFG_SWEEP_STEP_DHZ)

/**
 * @brief 通信频点数量（由起始/终止/步进宏推导）
 * @details 20, 30, ..., 100 Hz（0.1Hz 单位值 200~1000），共 9 个频点
 */
#define APP_MSG_FREQ_COUNT              (((APP_MSG_FREQ_END - APP_MSG_FREQ_START) / APP_MSG_FREQ_STEP) + 1U)

/**
 * @brief 通信频点频率容差（0.1Hz 单位，由步进推导）
 * @details 检测频率与标准频点的最大允许偏差；取半步进 = 50（即 5Hz）
 */
#define APP_MSG_FREQ_TOLERANCE          (APP_MSG_FREQ_STEP / 2U)

/**
 * @brief 无效索引标记
 */
#define APP_MSG_FREQ_INVALID_INDEX      (0xFFU)

/**
 * @brief BFSK 调制码元周期（毫秒）
 * @details 每个比特持续的时间 = 4 × 最小频率周期（mcal_syscfg 推导，当前 200ms）
 */
#define APP_MSG_FREQ_BIT_PERIOD_MS      (MCAL_SYS_CFG_BIT_PERIOD_MS)

/* ============================================================================ */
/* 公开 API 声明                                                                */
/* ============================================================================ */

/**
 * @brief 获取频点表中的所有频点数组
 * @param[out] p_freq_array 输出频点数组指针
 * @param[out] p_count 输出频点个数
 * @return 0 = 成功，-1 = 参数无效
 */
int32_t app_msg_freq_get_array(const uint16_t **p_freq_array, uint8_t *p_count);

/**
 * @brief 获取指定索引的频点
 * @param index 索引值（0~APP_MSG_FREQ_COUNT-1）
 * @return 频点值（0.1Hz 单位），若索引无效则返回 0
 */
uint16_t app_msg_freq_from_index(uint8_t index);

/**
 * @brief 频率转索引
 * @details 将检测到的频率转换为表内的索引值
 *          包含容差检查和四舍五入逻辑
 * @param f_dhz 输入频率（0.1Hz 单位）
 * @return 索引值（0~APP_MSG_FREQ_COUNT-1），若频率无效则返回 APP_MSG_FREQ_INVALID_INDEX
 * @rationale:
 *   1. 检查频率是否在容差范围内
 *   2. 计算与起始频点的偏移
 *   3. 根据步进进行四舍五入
 *   4. 验证最终索引是否有效
 */
uint8_t app_msg_freq_to_index(uint16_t f_dhz);

/**
 * @brief 校验频点是否在有效频点表内
 * @param f_dhz 待校验的频点（0.1Hz 单位）
 * @return true = 在表内且容差范围内，false = 不在表内
 * @details 内部调用 app_msg_freq_to_index() 进行验证
 */
bool app_msg_freq_is_valid(uint16_t f_dhz);

/* ============================================================================ */
/* 频对管理 —— 全工程唯一权威源                                                  */
/*   上行/下行频点 + 活动方向 + Flash 持久化 全部收敛在本模块                     */
/*   其他模块（app_node_fsm / app_link / app_frame_handler / app_msg_send）       */
/*   一律通过本模块读写，不得自行保存频点副本，也不得直接调用 bsw_freq_storage     */
/* ============================================================================ */

/**
 * @brief BFSK 频对
 * @note  命名契约（跨模块，勿改）：
 *        f0_dhz = 低频点 = bit0，f1_dhz = 高频点 = bit1（0.1Hz 单位）
 *        与 bsw_bfsk_mod_send() / bsw_bfsk_demod_start() 语义一致
 *        恒满足 f0_dhz < f1_dhz；无效值统一为 APP_FREQ_NOT_LOCKED
 */
typedef struct {
    uint16_t f0_dhz;   /*!< 低频点（0.1Hz 单位），bit = 0 */
    uint16_t f1_dhz;   /*!< 高频点（0.1Hz 单位），bit = 1 */
} app_freq_pair_t;

/**
 * @brief 活动链路方向
 * @details 中继节点同时持有上/下行频对，用本方向标记当前正在通信的是哪一侧
 */
typedef enum {
    APP_FREQ_DIR_UPLINK   = 0,   /*!< 与上级节点通信 */
    APP_FREQ_DIR_DOWNLINK = 1,   /*!< 与下级节点通信 */
} app_freq_dir_t;

/** @brief 频点未锁定（无效）标记 */
#define APP_FREQ_NOT_LOCKED   ((uint16_t)0U)

/* ---------- 生命周期与持久化 ---------- */

/**
 * @brief 初始化频点管理模块（含 Flash 读回）
 * @details 内部依次调用 bsw_freq_storage_init() 与 load_all()，
 *          把上电前保存的上/下行频对恢复到本模块。系统启动时调用一次。
 * @note    取代原先 app_node_fsm_init() 内的 Flash 恢复逻辑
 */
void app_msg_freq_init(void);

typedef enum
{
    APP_FREQ_PERSIST_IDLE = 0,       /* 尚未需要保存，或本次无完整配置可写 */
    APP_FREQ_PERSIST_SAVED,          /* 当前配置已提交并读回验证 */
    APP_FREQ_PERSIST_RETRY_PENDING,  /* RAM 可用，等待后台有界重试 */
    APP_FREQ_PERSIST_ERROR           /* 重试耗尽或超时，锁存 RAM_ONLY */
} app_freq_persist_state_t;

/**
 * @brief 把当前上/下行频对写入 Flash，并登记本次持久化状态
 * @param now_tick 当前 Fsm 毫秒节拍
 * @return 0 = 成功或无需保存，非 0 = 本次失败（已安排有界重试）
 * @note    全工程唯一落盘出口；失败不阻断 RAM 建链，调用方必须检查返回值。
 */
int32_t app_msg_freq_persist(uint32_t now_tick);

/** @brief 当前持久化状态；枚举与次数均为单字/字节原子读，可供诊断任务查询。 */
app_freq_persist_state_t app_msg_freq_persist_get_state(void);
uint8_t app_msg_freq_persist_get_attempts(void);
int32_t app_msg_freq_persist_get_last_error(void);

/** @brief 后台重试是否到期，以及是否已超过总重试窗口。 */
bool app_msg_freq_persist_retry_due(uint32_t now_tick);
bool app_msg_freq_persist_retry_expired(uint32_t now_tick);

/**
 * @brief 在 Fsm 的 LINKED 安全窗口执行至多一次重试，不阻塞等待、不循环擦写
 * @note 每代配置最多 3 次尝试，间隔 1 秒，总窗口 10 秒；耗尽后保持 RAM_ONLY。
 */
void app_msg_freq_persist_service(uint32_t now_tick);

/* ---------- 读接口（零拷贝，适合每 tick 调用） ---------- */

/** @brief 上行频对指针（恒非 NULL） */
const app_freq_pair_t* app_msg_freq_uplink(void);

/** @brief 下行频对指针（恒非 NULL） */
const app_freq_pair_t* app_msg_freq_downlink(void);

/** @brief 发送（调制/转发）方向的频对指针（恒非 NULL） */
const app_freq_pair_t* app_msg_freq_tx_pair(void);

/**
 * @brief 频对是否已锁定
 * @return true = 两个频点都有效（非 APP_FREQ_NOT_LOCKED）
 */
bool app_msg_freq_is_locked(const app_freq_pair_t *p_pair);

/* ---------- 写接口 ---------- */

/**
 * @brief 设置上行频对
 * @return 0 = 成功，-1 = 频点不在表内
 */
int32_t app_msg_freq_set_uplink(uint16_t f0_dhz, uint16_t f1_dhz);

/**
 * @brief 设置下行频对
 * @return 0 = 成功，-1 = 频点不在表内
 */
int32_t app_msg_freq_set_downlink(uint16_t f0_dhz, uint16_t f1_dhz);

/** @brief 作废上行频对（写 APP_FREQ_NOT_LOCKED，不做表内校验） */
void app_msg_freq_clear_uplink(void);

/** @brief 作废下行频对（写 APP_FREQ_NOT_LOCKED，不做表内校验） */
void app_msg_freq_clear_downlink(void);

/* ---------- 方向标志（发送，单侧） ---------- */

/**
 * @brief 设置发送（调制/转发）方向
 * @details 决定 bsw_bfsk_mod_set_freq() 用哪一侧频对发送
 *
 * @note    接收侧已双通道化（上/下行两套频对并行解调），不再需要「接收方向」，
 *          故已删除 set_rx_dir/get_rx_dir/rx_pair/active/set_dir/get_dir 等
 *          接收方向系列接口。
 */
void app_msg_freq_set_tx_dir(app_freq_dir_t dir);

/** @brief 获取发送（调制/转发）方向 */
app_freq_dir_t app_msg_freq_get_tx_dir(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MSG_FREQ_H */
