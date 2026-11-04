/**
 * @file    app_msg_freq.c
 * @brief   消息频率管理模块实现
 * 
 * @details
 * 负责管理 19 个通信频点的静态数据，并提供频率验证和转换工具。
 */

#include "app_msg_freq.h"
#include <string.h>
#include "bsw_freq_storage.h"
#include "bsw_node_id.h"   /* 邻居地址随频对一起落盘/恢复 */

/* ============================================================================ */
/* 静态数据 - 19 个频点表                                                        */
/* ============================================================================ */

/**
 * @brief 通信频点静态表
 * @details 19 个频点：125, 175, 225, ..., 1025 Hz
 * @rationale: 使用静态表避免运行时计算，提升查表性能
 */
static const uint16_t s_freq_table[APP_MSG_FREQ_COUNT] = {
    125,  175,  225,  275,  325,  375,  425,  475,  525,  575,
    625,  675,  725,  775,  825,  875,  925,  975,  1025
};

/* ============================================================================ */
/* 公开 API 实现                                                                 */
/* ============================================================================ */

int32_t app_msg_freq_get_array(const uint16_t **p_freq_array, uint8_t *p_count)
{
    /* 参数检查 */
    if (p_freq_array == NULL || p_count == NULL)
    {
        return -1;
    }
    
    /* 返回频点表指针和个数 */
    *p_freq_array = s_freq_table;
    *p_count = APP_MSG_FREQ_COUNT;
    
    return 0;
}

uint16_t app_msg_freq_from_index(uint8_t index)
{
    /* 索引范围检查 */
    if (index >= APP_MSG_FREQ_COUNT)
    {
        return 0;
    }
    
    return s_freq_table[index];
}

uint8_t app_msg_freq_to_index(uint16_t f_hz)
{
    /* 下界检查：频率不能低于 (起始频点 - 容差) */
    if (f_hz < (uint16_t)(APP_MSG_FREQ_START - APP_MSG_FREQ_TOLERANCE))
    {
        return APP_MSG_FREQ_INVALID_INDEX;
    }

    /* 计算相对起始频点的偏移 */
    int32_t delta = (int32_t)f_hz - (int32_t)APP_MSG_FREQ_START;
    if (delta < 0)
    {
        delta = 0;
    }

    /* 计算最近的表内频点索引 */
    int32_t idx    = delta / (int32_t)APP_MSG_FREQ_STEP;
    int32_t offset = delta % (int32_t)APP_MSG_FREQ_STEP;

    /* 四舍五入：如果余数 > 步进的一半，则进到下一个频点 */
    if (offset > (int32_t)(APP_MSG_FREQ_STEP / 2))
    {
        ++idx;
        offset = (int32_t)APP_MSG_FREQ_STEP - offset;
    }

    /* 索引范围检查 */
    if (idx < 0 || idx >= (int32_t)APP_MSG_FREQ_COUNT)
    {
        return APP_MSG_FREQ_INVALID_INDEX;
    }

    /* 容差范围检查：偏移必须在容差范围内 */
    if (offset > (int32_t)APP_MSG_FREQ_TOLERANCE)
    {
        return APP_MSG_FREQ_INVALID_INDEX;
    }

    return (uint8_t)idx;
}

bool app_msg_freq_is_valid(uint16_t f_hz)
{
    /* 校验频点是否在有效频点表内 */
    return (app_msg_freq_to_index(f_hz) != APP_MSG_FREQ_INVALID_INDEX);
}

/* ============================================================================ */
/* 频对管理 - 静态存储（全工程唯一权威源）                                        */
/* ============================================================================ */

/**
 * @brief 上行链路频对缓存
 * @details 初始化为无效状态（APP_FREQ_NOT_LOCKED）
 */
static app_freq_pair_t s_uplink_freq = {
    .f0_hz = APP_FREQ_NOT_LOCKED,
    .f1_hz = APP_FREQ_NOT_LOCKED,
};

/**
 * @brief 下行链路频对缓存
 * @details 初始化为无效状态（APP_FREQ_NOT_LOCKED）
 */
static app_freq_pair_t s_downlink_freq = {
    .f0_hz = APP_FREQ_NOT_LOCKED,
    .f1_hz = APP_FREQ_NOT_LOCKED,
};

/**
 * @brief 接收（解调）方向标志
 * @details 决定解调器用上行还是下行频对。
 *          中继转发时可与发送方向不同（例：收下行、发上行）。
 */
static app_freq_dir_t s_rx_dir = APP_FREQ_DIR_UPLINK;

/**
 * @brief 发送（调制/转发）方向标志
 * @details 决定调制器用上行还是下行频对。
 */
static app_freq_dir_t s_tx_dir = APP_FREQ_DIR_UPLINK;

/* ============================================================================ */
/* 生命周期与持久化                                                              */
/* ============================================================================ */

void app_msg_freq_init(void)
{
    bsw_freq_storage_init();

    uint16_t uf0 = APP_FREQ_NOT_LOCKED;
    uint16_t uf1 = APP_FREQ_NOT_LOCKED;
    uint16_t df0 = APP_FREQ_NOT_LOCKED;
    uint16_t df1 = APP_FREQ_NOT_LOCKED;
    uint8_t  up_addr = BSW_NODE_ADDR_UNKNOWN;
    uint8_t  dn_addr = BSW_NODE_ADDR_UNKNOWN;
    uint8_t  local_addr = BSW_NODE_ID_INVALID;   /* 本机地址不在此恢复，仅承接输出 */
    (void)bsw_freq_storage_load_all(&uf0, &uf1, &df0, &df1, &up_addr, &dn_addr, &local_addr);

    /* load_all 内部只做范围校验（100~2000Hz），这里再做精确表内校验，防 Flash 垃圾数据 */
    /* 频对的两个频点都必须在表内才认为有效，否则整对作废 */
    bool uplink_locked = (app_msg_freq_is_valid(uf0) && app_msg_freq_is_valid(uf1));
    if (uplink_locked)
    {
        s_uplink_freq.f0_hz = uf0;
        s_uplink_freq.f1_hz = uf1;
    }
    else
    {
        s_uplink_freq.f0_hz = APP_FREQ_NOT_LOCKED;
        s_uplink_freq.f1_hz = APP_FREQ_NOT_LOCKED;
    }

    bool downlink_locked = (app_msg_freq_is_valid(df0) && app_msg_freq_is_valid(df1));
    if (downlink_locked)
    {
        s_downlink_freq.f0_hz = df0;
        s_downlink_freq.f1_hz = df1;
    }
    else
    {
        s_downlink_freq.f0_hz = APP_FREQ_NOT_LOCKED;
        s_downlink_freq.f1_hz = APP_FREQ_NOT_LOCKED;
    }

    /* 邻居地址与频对成对恢复：只在对应频对有效时才认这个地址。
     *
     * 为什么不能无条件恢复：
     * 1. 频对无效意味着这一侧根本通不了，地址留着也用不上；
     * 2. 更关键的是，陈旧地址会让 bsw_node_id_can_accept_broadcast()
     *    返回 false，导致重新握手时拒收上级的广播 ASK_FREQ_PAIR，
     *    节点永远卡在 SCAN_LISTEN 建不了链。
     *
     * 不调 set 时地址保持 bsw_node_id_init() 刚置的 UNKNOWN，语义正确。 */
    if (uplink_locked)
    {
        bsw_node_id_set_upstream(up_addr);
    }
    if (downlink_locked)
    {
        bsw_node_id_set_downstream(dn_addr);
    }

    s_rx_dir = APP_FREQ_DIR_UPLINK;
    s_tx_dir = APP_FREQ_DIR_UPLINK;
}

int32_t app_msg_freq_persist(void)
{
    /* 频对与邻居地址一次写入：Flash 按页擦除，分两次写会互相抹掉。
     * 
     * 保存策略（关键概念）：
     * 1. 内存值与 Flash 值应始终一致（都来自握手过程）
     * 2. 只有当完整的配置对都有效时，才值得保存到 Flash
     * 3. 一侧完整（频点+地址都有效）就可以单独保存；
     *    两侧都完整最佳；两侧都不完整就不保存
     * 
     * 完整性定义：
     * - 上行完整：上行频点有效 && 上级地址有效
     * - 下行完整：下行频点有效 && 下级地址有效
     * 
     * 场景举例：
     * 1. 仅监听方完成上级握手：上行完整，下行不完整 → 保存
     * 2. 仅扫频方完成下级握手：下行完整，上行不完整 → 保存
     * 3. 双向都完成：上行和下行都完整 → 保存
     * 4. 都未完成：两侧都不完整 → 跳过保存
     */
    
    /* 检查上行完整性 */
    bool uplink_freq_valid = app_msg_freq_is_locked(&s_uplink_freq);
    bool uplink_addr_valid = (bsw_node_id_get_upstream() != BSW_NODE_ADDR_UNKNOWN);
    bool uplink_complete = uplink_freq_valid && uplink_addr_valid;
    
    /* 检查下行完整性 */
    bool downlink_freq_valid = app_msg_freq_is_locked(&s_downlink_freq);
    bool downlink_addr_valid = (bsw_node_id_get_downstream() != BSW_NODE_ADDR_UNKNOWN);
    bool downlink_complete = downlink_freq_valid && downlink_addr_valid;
    
    /* 两侧都不完整：不保存 */
    if (!uplink_complete && !downlink_complete)
    {
        return 0;  /* 不算错误，只是跳过保存（尚未得到完整配置） */
    }
    
    /* 至少一侧完整：保存
     * 对于不完整的一侧，保存为未知状态（Flash 中也会是未知）
     * 
     * 为什么这样做：
     * - 握手是渐进式的，先建上级再建下级（或相反）
     * - 每次握手完成一侧后，应该立即保存已有的配置
     * - 下次上电时，完整的一侧会恢复，不完整的一侧则等待重新建链
     * - 这样可以避免"一侧损坏导致整个配置丢失"的问题
     */
    uint16_t save_uf0 = uplink_complete ? s_uplink_freq.f0_hz : APP_FREQ_NOT_LOCKED;
    uint16_t save_uf1 = uplink_complete ? s_uplink_freq.f1_hz : APP_FREQ_NOT_LOCKED;
    uint16_t save_df0 = downlink_complete ? s_downlink_freq.f0_hz : APP_FREQ_NOT_LOCKED;
    uint16_t save_df1 = downlink_complete ? s_downlink_freq.f1_hz : APP_FREQ_NOT_LOCKED;
    uint8_t  save_up_addr = uplink_complete ? bsw_node_id_get_upstream() : BSW_NODE_ADDR_UNKNOWN;
    uint8_t  save_dn_addr = downlink_complete ? bsw_node_id_get_downstream() : BSW_NODE_ADDR_UNKNOWN;
    
    /* 频点/邻居落盘时保持 Flash 本机地址不变：
     * 本机地址是现场通过串口一次性配置的，与频点锁定无关；persist 若用
     * 运行时 bsw_node_id_get()（编译期默认值）回写，会覆盖用户串口设置。
     * 故先读回 Flash 里的本机地址原样写回。 */
    uint8_t persisted_local = BSW_NODE_ID_INVALID;
    (void)bsw_freq_storage_load_local_addr(&persisted_local);

    /* 执行保存 */
    return bsw_freq_storage_save_all(save_uf0, save_uf1,
                                     save_df0, save_df1,
                                     save_up_addr, save_dn_addr,
                                     persisted_local);
}

/* ============================================================================ */
/* 上行频对管理接口                                                              */
/* ============================================================================ */

int32_t app_msg_freq_set_uplink(uint16_t f0_hz, uint16_t f1_hz)
{
    /* 校验两个频率都在有效频点表内 */
    if (!app_msg_freq_is_valid(f0_hz) || !app_msg_freq_is_valid(f1_hz))
    {
        return -1;
    }

    s_uplink_freq.f0_hz = f0_hz;
    s_uplink_freq.f1_hz = f1_hz;

    return 0;
}

void app_msg_freq_clear_uplink(void)
{
    s_uplink_freq.f0_hz = APP_FREQ_NOT_LOCKED;
    s_uplink_freq.f1_hz = APP_FREQ_NOT_LOCKED;
}

/* ============================================================================ */
/* 下行频对管理接口                                                              */
/* ============================================================================ */

int32_t app_msg_freq_set_downlink(uint16_t f0_hz, uint16_t f1_hz)
{
    /* 校验两个频率都在有效范围内 */
    if (!app_msg_freq_is_valid(f0_hz) || !app_msg_freq_is_valid(f1_hz))
    {
        return -1;
    }

    s_downlink_freq.f0_hz = f0_hz;
    s_downlink_freq.f1_hz = f1_hz;

    return 0;
}

void app_msg_freq_clear_downlink(void)
{
    s_downlink_freq.f0_hz = APP_FREQ_NOT_LOCKED;
    s_downlink_freq.f1_hz = APP_FREQ_NOT_LOCKED;
}

/* ============================================================================ */
/* 读接口（零拷贝，适合每 tick 调用）                                            */
/* ============================================================================ */

const app_freq_pair_t* app_msg_freq_uplink(void)
{
    return &s_uplink_freq;
}

const app_freq_pair_t* app_msg_freq_downlink(void)
{
    return &s_downlink_freq;
}

const app_freq_pair_t* app_msg_freq_rx_pair(void)
{
    return (s_rx_dir == APP_FREQ_DIR_DOWNLINK) ? &s_downlink_freq
                                              : &s_uplink_freq;
}

const app_freq_pair_t* app_msg_freq_tx_pair(void)
{
    return (s_tx_dir == APP_FREQ_DIR_DOWNLINK) ? &s_downlink_freq
                                              : &s_uplink_freq;
}

const app_freq_pair_t* app_msg_freq_active(void)
{
    return app_msg_freq_rx_pair();
}

bool app_msg_freq_is_locked(const app_freq_pair_t *p_pair)
{
    if (p_pair == NULL)
    {
        return false;
    }

    return (p_pair->f0_hz != APP_FREQ_NOT_LOCKED)
           && (p_pair->f1_hz != APP_FREQ_NOT_LOCKED);
}

/* ============================================================================ */
/* 方向标志管理（收 / 发 独立）                                                  */
/* ============================================================================ */

void app_msg_freq_set_rx_dir(app_freq_dir_t dir)
{
    s_rx_dir = dir;
}

app_freq_dir_t app_msg_freq_get_rx_dir(void)
{
    return s_rx_dir;
}

void app_msg_freq_set_tx_dir(app_freq_dir_t dir)
{
    s_tx_dir = dir;
}

app_freq_dir_t app_msg_freq_get_tx_dir(void)
{
    return s_tx_dir;
}

void app_msg_freq_set_dir(app_freq_dir_t dir)
{
    s_rx_dir = dir;
    s_tx_dir = dir;
}

app_freq_dir_t app_msg_freq_get_dir(void)
{
    return s_rx_dir;
}
