/**
 * @file    app_msg_freq.h
 * @brief   消息频率管理模块 - 频点定义和映射管理
 * 
 * @details
 * 功能：
 * - 定义 19 个通信频点（125Hz ~ 1025Hz，步进 50Hz）
 * - 频率到索引的映射与验证（±15Hz 容差）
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
 * 1. 维护 19 个频点的静态数据，提供频率 ↔ 索引转换与验证
 * 2. 持有上行/下行频对与活动方向的运行时状态
 * 3. 封装 Flash 读写，提供 init() / persist() 单一出入口
 * 
 * 初始化：
 * - app_msg_freq_init() 必须在系统启动时调用一次（内部含 Flash 读回）
 * - 频点表工具函数（is_valid / to_index / from_index）无状态，可随时调用
 * 
 * 使用示例：
 * 1. 启动：app_msg_freq_init();
 * 2. 验证频率：app_msg_freq_is_valid(f_hz)
 * 3. 读当前频对：const app_freq_pair_t *p = app_msg_freq_active();
 * 4. 建链成功后落盘：(void)app_msg_freq_set_uplink(f0, f1); app_msg_freq_persist();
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

/* ============================================================================ */
/* 公开常量定义                                                                  */
/* ============================================================================ */

/**
 * @brief 通信频点数量
 * @details 19 个频点：125, 175, 225, ..., 1025 Hz
 */
#define APP_MSG_FREQ_COUNT              (19U)

/**
 * @brief 通信频点起始频率（Hz）
 */
#define APP_MSG_FREQ_START              (125U)

/**
 * @brief 通信频点频率步进（Hz）
 */
#define APP_MSG_FREQ_STEP               (50U)

/**
 * @brief 通信频点频率容差（Hz）
 * @details 检测到的频率与标准频点的最大允许偏差
 */
#define APP_MSG_FREQ_TOLERANCE          (15U)

/**
 * @brief 无效索引标记
 */
#define APP_MSG_FREQ_INVALID_INDEX      (0xFFU)

/**
 * @brief BFSK 调制码元周期（毫秒）
 * @details 每个比特持续的时间，用于调制器设置
 */
#define APP_MSG_FREQ_BIT_PERIOD_MS      (40U)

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
 * @param index 索引值（0~18）
 * @return 频点值（Hz），若索引无效则返回 0
 */
uint16_t app_msg_freq_from_index(uint8_t index);

/**
 * @brief 频率转索引
 * @details 将检测到的频率转换为表内的索引值
 *          包含容差检查和四舍五入逻辑
 * @param f_hz 输入频率（Hz）
 * @return 索引值（0~18），若频率无效则返回 APP_MSG_FREQ_INVALID_INDEX
 * @rationale:
 *   1. 检查频率是否在容差范围内
 *   2. 计算与起始频点的偏移
 *   3. 根据步进进行四舍五入
 *   4. 验证最终索引是否有效
 */
uint8_t app_msg_freq_to_index(uint16_t f_hz);

/**
 * @brief 校验频点是否在有效频点表内
 * @param f_hz 待校验的频点（Hz）
 * @return true = 在表内且容差范围内，false = 不在表内
 * @details 内部调用 app_msg_freq_to_index() 进行验证
 */
bool app_msg_freq_is_valid(uint16_t f_hz);

/* ============================================================================ */
/* 频对管理 —— 全工程唯一权威源                                                  */
/*   上行/下行频点 + 活动方向 + Flash 持久化 全部收敛在本模块                     */
/*   其他模块（app_node_fsm / app_link / app_frame_handler / app_msg_send）       */
/*   一律通过本模块读写，不得自行保存频点副本，也不得直接调用 bsw_freq_storage     */
/* ============================================================================ */

/**
 * @brief BFSK 频对
 * @note  命名契约（跨模块，勿改）：
 *        f0_hz = 低频点 = bit0，f1_hz = 高频点 = bit1
 *        与 bsw_bfsk_mod_send() / bsw_bfsk_demod_start() 语义一致
 *        恒满足 f0_hz < f1_hz；无效值统一为 APP_FREQ_NOT_LOCKED
 */
typedef struct {
    uint16_t f0_hz;   /*!< 低频点（Hz），bit = 0 */
    uint16_t f1_hz;   /*!< 高频点（Hz），bit = 1 */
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

/**
 * @brief 把当前上/下行频对写入 Flash
 * @return 0 = 成功，非 0 = 失败
 * @note    全工程唯一落盘出口；调用时机由业务层决定（建链成功 / 断链作废）
 */
int32_t app_msg_freq_persist(void);

/* ---------- 读接口（零拷贝，适合每 tick 调用） ---------- */

/** @brief 上行频对指针（恒非 NULL） */
const app_freq_pair_t* app_msg_freq_uplink(void);

/** @brief 下行频对指针（恒非 NULL） */
const app_freq_pair_t* app_msg_freq_downlink(void);

/** @brief 接收（解调）方向的频对指针（恒非 NULL） */
const app_freq_pair_t* app_msg_freq_rx_pair(void);

/** @brief 发送（调制/转发）方向的频对指针（恒非 NULL） */
const app_freq_pair_t* app_msg_freq_tx_pair(void);

/**
 * @brief 当前活动方向的频对指针（恒非 NULL）
 * @deprecated 收/发方向已拆为独立标志，本接口等价于 app_msg_freq_rx_pair()。
 *             新代码请按用途显式调用 rx_pair() / tx_pair()，避免中继收发串频对。
 */
const app_freq_pair_t* app_msg_freq_active(void);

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
int32_t app_msg_freq_set_uplink(uint16_t f0_hz, uint16_t f1_hz);

/**
 * @brief 设置下行频对
 * @return 0 = 成功，-1 = 频点不在表内
 */
int32_t app_msg_freq_set_downlink(uint16_t f0_hz, uint16_t f1_hz);

/** @brief 作废上行频对（写 APP_FREQ_NOT_LOCKED，不做表内校验） */
void app_msg_freq_clear_uplink(void);

/** @brief 作废下行频对（写 APP_FREQ_NOT_LOCKED，不做表内校验） */
void app_msg_freq_clear_downlink(void);

/* ---------- 方向标志（收 / 发 独立） ---------- */

/**
 * @brief 设置接收（解调）方向
 * @details 决定 bsw_bfsk_demod_start() 用哪一侧频对解调
 */
void app_msg_freq_set_rx_dir(app_freq_dir_t dir);

/** @brief 获取接收（解调）方向 */
app_freq_dir_t app_msg_freq_get_rx_dir(void);

/**
 * @brief 设置发送（调制/转发）方向
 * @details 决定 bsw_bfsk_mod_set_freq() 用哪一侧频对发送
 */
void app_msg_freq_set_tx_dir(app_freq_dir_t dir);

/** @brief 获取发送（调制/转发）方向 */
app_freq_dir_t app_msg_freq_get_tx_dir(void);

/**
 * @brief 同时设置收/发方向
 * @details 握手建链时收发同侧，用本接口一次性设置；
 *          中继转发时收发异侧，须分别调用 set_rx_dir() / set_tx_dir()。
 */
void app_msg_freq_set_dir(app_freq_dir_t dir);

/**
 * @brief 获取当前活动链路方向
 * @deprecated 收/发已拆分，本接口返回接收方向。新代码请用 get_rx_dir() / get_tx_dir()。
 */
app_freq_dir_t app_msg_freq_get_dir(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MSG_FREQ_H */
