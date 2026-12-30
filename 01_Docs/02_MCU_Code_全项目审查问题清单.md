# 02_MCU_Code 全项目审查问题清单

> 初次审查：2026-12-23；最近复审：2026-12-28
> 审查范围：`02_MCU_Code` 下 APP、BSW、MCAL、Keil Core、FreeRTOS 配置及 MDK 工程
> 交叉资料：`01_Docs` 的协议/时序文档与引脚表、`03_Hardware` 的当前网表和器件手册
> 文档用途：记录已经复核的问题，作为后续逐项修复、回归验证和销项的基线
> 当前状态：除特别注明外，本文所有问题均为 **待处理**
> 代码基线：以 2026-12-28 当前工作区源码为准；既有设计文档与代码不一致时，问题证据以实际调用链为准

---

# 0. 2026-12-28 复审摘要（当前有效，优先阅读）

本轮重新审查当前源码，不直接沿用旧清单状态。审查覆盖链路协议、扫频/信号检测、物理解调与运行时、传感器与硬件接口四条链，并对候选问题另做独立反证复核。LINKED 偷看问题使用独立主机数值计算复现；计算结果用于证明算法存在触发域，不替代目标板 HIL。

## 0.1 当前结论

- **没有发现新的 P0 冷启动阻断，也没有证据表明旧 AUD-001~020 的已修复项普遍回退。**
- 新增 9 项可定位的代码/配置问题（AUD-021~029，其中 AUD-021、AUD-022、AUD-023 已于 2026-12-28 修复；AUD-029 为 2026-12-30 VET6 换型引入、同日完成 512KB 迁移），另将原 RISK-007 升级为确定缺陷。
- 新增 RISK-010~017；它们分别依赖特殊相位、外设故障、首转换窗、非法编译配置或协议设计取舍，不能表述成正常运行必然失败。
- 原 RISK-001~006、RISK-008、RISK-009 的机制经当前代码复核仍存在，仍保留原有触发边界；AUD-003 继续为接受风险，AUD-005 继续为暂缓待 HIL。
- 当前 Keil 构建结果见 §1.2。编译、链接通过不代表下列时序和故障路径已经闭环。

## 0.2 本轮新增/升级问题总表

| 编号 | 级别 | 类型 | 问题 | 状态 |
|---|---|---|---|---|
| AUD-021 | P2 | 确定缺陷 | DS18B20（1-Wire）转换起点沿用任务入口旧时刻，同轮前置 BMP581/INA226 的 I2C 读取延迟会使实际转换等待不足 750ms | 已修复，待 HIL |
| AUD-022 | P2 | 确定缺陷 | DS18B20 持续读结果/CRC 错误被下轮 trigger 清零，无法累计到 ERR | 已修复，待 HIL |
| AUD-023 | P2 | 确定缺陷 | `t/b/f 0`（查井上自身）被错误下转发、无响应者，占用在途锁约 81s；应本地回显 | 已修复，待 HIL |
| AUD-024 | P2 | 畸形帧条件 | 协议接收把广播地址 `0x7F` 当作合法 SRC，业务帧语义校验不完整 | 待处理 |
| AUD-025 | P3 | 确定缺陷 | 井上本机扫频没有标准化 `LINK FAIL/RESTORE` 本地结果回显 | 待处理 |
| AUD-026 | P3 | 确定缺陷 | `h junk`、`hello` 等非精确命令也会启动心跳 | 待处理 |
| AUD-027 | P3 | 回绕边界 | 扫频监听和 LINKED 偷看仍以 tick 0 兼任“会话未开始” | 待处理 |
| AUD-028 | P3 | 配置契约 | 偷看周期 420ms、LBT 检查周期 100ms 未随扫频核心宏联动 | 待处理 |
| AUD-029 | P1 | 确定缺陷（换型引入） | VET6=512KB，但配置页/NMI 仍按 1MB（Bank2 页255/0x080FF800），运行越界；须迁 0x0807F800 | 已修复，待 HIL |
| RISK-007 | P1 影响 | 操作触发，升级确认 | 修改本机地址保留旧邻居和频对，重启可恢复方向矛盾的拓扑 | 待处理 |
| RISK-010 | P1 影响 | 相位/幅度条件 | LINKED ADC 偷看可在理想扫频下凑不满 4 个强频点，整轮漏检 | 待 HIL |
| RISK-011 | P2 | ADC 故障条件 | 成功决选后若采样失败，RMS 错误返 0 会被当成安静并发 1010 | 待故障注入 |
| RISK-012 | P2 | 发送故障条件 | ALIVE 首帧彻底发送失败后，下转 followup 仍会继续发送 | 待故障注入 |
| RISK-013 | P2 | 首转换条件 | BMP581/INA226 正常初始化后的首读无 DRDY/CVRF 数据就绪门禁 | 待 HIL |
| RISK-014 | P3 | 告警语义条件 | 透明 INA226 ALERT 配合 5 分钟轮询会漏掉短暂欠压事件 | 待明确需求 |
| RISK-015 | P2 | 硬件故障条件 | PC7/FAULTZ 仅配置输入，全工程没有运行期读取和处置闭环 | 待处理 |
| RISK-016 | P3 | 非法配置条件 | 非法编译期本机地址仍可通过串口 `s` 启动主动扫频发射 | 待处理 |
| RISK-017 | P2 | 协议设计限制 | 温压单侧无效填 0，真实 0℃ 与无效温度在线缆上不可区分 | 待设计决策 |
| DOC-001 | 文档 | 已确认不一致 | 引脚表多处 LQFP100 物理脚号与当前网表不一致 | 待修文档 |

详细证据、触发条件和反证见第 10 节；本轮排除的误报见第 11 节。第 4~9 节保留原始问题和修复历史，不能用其中的旧行号替代本轮当前行号。

---

## 1. 审查方法与结论边界

### 1.1 审查方法

本轮采用以下步骤交叉检查：

1. 梳理 MCAL → BSW → APP → FreeRTOS 任务的初始化与运行架构；
2. 并行审查四条功能链：
   - 主动扫频、被动监听、握手、频点恢复；
   - LINKED 查询、控制、中继转发、心跳、告警；
   - ADC/Goertzel、TIM1 解调、DAC 调制、DMA 与定时器；
   - 启动、任务、Flash、传感器、日志、看门狗和故障出口；
3. 对候选问题回到当前源码逐项复核，检查完整调用链、失败出口和现有防护；
4. 对 1010 检测相位盲区和 LINKED 偷看相位/幅度表进行独立主机数值复核；
5. 对候选问题另做一轮只读反证审查，明确驳回不成立的影响链；
6. 使用当前 `BFSK.uvprojx` 重新执行 Keil 全量构建。

### 1.2 构建结果

2026-12-30 使用当前 `BFSK.uvprojx`（VETx/512KB）执行 Keil 增量 Build（含 AUD-029 512KB 迁移 + PE0 TR_CTL 驱动 + TR 建立等待），结果为：

```text
Program Size: Code=66084 RO-data=2280 RW-data=372 ZI-data=23212
"BFSK\BFSK.axf" - 0 Error(s), 0 Warning(s).
Build Time Elapsed: 00:01:01
```

该结果只说明当前工程能够编译、链接，不代表通信功能闭环已经成立，也不消除本文需要故障注入或 HIL 的问题。

### 1.3 2026-12-23 初次审查结论（历史基线）

以下三条描述的是 2026-12-23 当时的代码，不是当前状态的重复判定；各项后续修复和当前复审结论以第 0、10、11 节为准。当时版本 **不能认定为可可靠部署**：

- 空白 Flash 下，井上首跳扫频没有可达入口，属于当时的确定性冷启动阻断；
- 即使通过预置配置绕过冷启动，当时仍存在中继回复错频、建链双方状态分裂、物理解调与协议层失步等问题；
- 部分问题只在丢帧、外设故障、特定相位、tick 回绕或任务创建失败时触发，本文会明确标注条件，不将其表述为每次运行必然发生。

### 1.4 尚未覆盖的验证

本轮没有进行硬件在环，因此以下事项不能仅凭静态审查下最终结论：

- 实际模拟前端幅度、直流偏置和噪声谱；
- 功放真实启动、关断和末频拖尾；
- 最坏中断延迟、任务阻塞时间和长时间调度压力；
- ADC/DAC DMA 故障、Flash 掉电和传感器总线故障的实物注入结果。

---

## 2. 问题分级与状态约定

| 级别 | 含义 |
|---|---|
| P0 | 阻断基本功能，必须最先处理 |
| P1 | 可导致建链失败、错误通信、双方状态分裂或核心功能失效 |
| P2 | 明显功能/健壮性缺陷，需要特定条件或故障触发，或影响局部数据正确性 |
| P3 | 低概率边界、配置接口或诊断一致性问题 |
| 条件风险 | 代码机制已确认，但实际发生概率或物理影响仍需测试；不与确定故障混算 |

状态建议按以下顺序流转：

```text
待处理 → 修复中 → 待静态复核 → 待回归/HIL → 已关闭
```

---

## 3. 总览清单

| 编号 | 级别 | 问题 | 状态 |
|---|---|---|---|
| AUD-001 | P0 | 井上没有本机扫频入口，空白部署和首跳自愈不可达 | 已修复，待HIL |
| AUD-002 | P1 | 中继向下转发后，本机查询回复可能错用下行频对 | 已修复，待HIL |
| AUD-003 | P1 | 最后一个 FREQ_PAIR 丢失后，建链双方状态分裂 | 接受风险，不改协议 |
| AUD-004 | P1 | 监听方在握手成功前落盘，失败后可恢复成假 LINKED | 已修复，待HIL |
| AUD-005 | P1 | 1010 检测在特定半窗相位下无法形成频率切换 | 暂缓，保持200ms待HIL |
| AUD-006 | P1 | 物理解调复位不同步复位协议层，旧半帧可吞新帧 | 已修复，待HIL |
| AUD-007 | P1 | FreeRTOS 任务创建失败只打印日志，没有系统级出口 | 已修复，待HIL |
| AUD-008 | P2 | 扫频/1010 直发路径缺统一 60ms 预热与冷却 | 已修复，待HIL |
| AUD-009 | P2 | ADC 快照无采满门禁，首窗可能形成高能量伪频点 | 已修复，待HIL |
| AUD-010 | P2 | 新下级地址未知时，扫频失败保证不会产生失败结果帧 | 已修复，待HIL |
| AUD-011 | P2 | Flash 配置记录无原子提交机制，可能接受半条记录 | 已修复，待HIL |
| AUD-012 | P2 | 频点持久化失败返回被业务调用方全部忽略 | 已修复，待HIL |
| AUD-013 | P2 | INA226 的 6 字节连续读不符合寄存器访问语义 | 已修复，待HIL |
| AUD-014 | P2 | 传感器快照跨任务读取无一致性保护，且温度 valid 可跨轮残留 | 已修复，待HIL |
| AUD-015 | P2 | 非法目标参数被当成未填写，可能对默认节点执行 SCAN | 已修复，待HIL |
| AUD-016 | P2 | 非 ECC 的 NMI 分支仍保留无出口死循环 | 已修复，待HIL |
| AUD-017 | P2 | UART 使用 HAL_MAX_DELAY，启动期硬件异常可永久卡住 | 已修复，待HIL |
| AUD-018 | P3 | ASK 发完 deadline 使用 0 哨兵，特定 tick 回绕点会重复暂存 | 已修复，待HIL |
| AUD-019 | P3 | 非法本机地址没有真正做到“永不回应”，仍可发送 1010 | 已修复，待HIL |
| AUD-020 | P3 | 串口帮助宣称支持 id 0，但 Flash 读写均拒绝井上地址 | 已修复，待HIL |

---

# 4. 已确认问题详细记录

## AUD-001：井上没有本机扫频入口

- **级别**：P0
- **类别**：冷启动 / 首跳自愈 / 状态机入口
- **状态**：已修复，待硬件在环

### 问题描述

井上串口 `s` 命令只会构造并尝试发送无线下行 `CONTROL_SCAN`，没有“由井上本机直接执行扫频”的分支。

空白 Flash 下，井上虽然进入 LINKED，但下级地址和下行频对均未知。此时：

1. 中继 1 没有上行配置，进入 SCAN_LISTEN，等待井上扫频；
2. 操作员执行 `s` 或 `s 0`；
3. `_send_control()` 先读取直接下级地址；
4. 下级地址为 UNKNOWN，直接打印 `ERR no downlink` 并返回；
5. 没有节点进入 NODE_SCAN，中继 1 永远等不到扫频。

即使 Flash 中残留了下级地址，`s 0` 也没有本机目标处理：帧仍被发往直接下级，并由中继继续向下转发，不会回到井上本机执行。

### 代码证据

- [app_remote_cmd.c:110-136](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L110-L136)：`_send_control()` 要求已有下级地址，没有本机目标分支；
- [app_remote_cmd.c:390-399](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L390-L399)：串口 `s` 只调用 `_send_control()`；
- [app_frame_handler.c:811-835](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L811-L835)：实际业务调用 `app_node_fsm_on_scan_order()` 的唯一入口；
- [app_frame_handler.c:471-488](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L471-L488)：井上角色拒绝收到的 QUERY/CONTROL；
- [app_node_fsm.c:415-438](../02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L415-L438)：NODE_SCAN 入口本身存在，但井上本地没有可达调用者；
- [app_link.c:1144-1152](../02_MCU_Code/APP/app_link/app_link.c#L1144-L1152)：井上下行无效时只提示“send SCAN to rebuild”，实际命令仍无法完成首跳重建。

### 影响

- 空白 Flash 的从零部署无法建立井上—中继 1 的第一段链路；
- 首跳损坏后，现有串口命令无法完成自愈；
- 给中继 1 下发 SCAN 只会让它扫描自己的下级，不能修复它与井上的上一跳。

### 修复方向

- 为井上增加明确的本地扫频命令语义，例如目标为本机或独立首跳建链命令；
- 本地入口仍应通过 `app_node_fsm_on_scan_order(1, now)` 进入，保持主状态迁移集中在 FSM；
- 本地首跳扫描不得依赖既有 `dst/downstream`，否则空白部署仍不可达；
- 同时明确 `t/b/f/s 0` 的本机目标语义，避免被误下送。

### 验收标准

1. 井上和中继 1 均清空配置页后可以完成首跳建链；
2. 首跳断开后，不借助预存下级地址也能重新发起扫描；
3. 远程节点 SCAN 的原有路径不回归；
4. 底节收到不支持的方向命令时有明确拒绝或可观测出口。

### 修复与排查记录（2026-12-23）

#### 1. 串口命令分流已实现

当前命令语义为：

| 命令 | 当前行为 |
|---|---|
| `s` | 任意非底节节点请求本机下行扫频，不读取已学习的下级地址 |
| `s <本机地址>` | 与裸 `s` 相同，例如井上执行 `s 0` |
| 井上执行 `s <其他地址>` | 保留无线远程 `CONTROL_SCAN` 路径 |
| 中继执行 `s <其他地址>` | 明确拒绝远程命令，并提示使用 `s` 进行本机扫频 |
| 底节请求本机下行扫频 | 明确拒绝并提示没有下行方向 |
| 非法参数/超长命令 | 整行拒绝，不触发扫频 |

实现位置：

- [app_remote_cmd.c:178-237](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L178-L237)：新增本机/远程分流；
- [app_remote_cmd.c:611-650](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L611-L650)：新增整行 overflow 作废，防止超长命令被截断成合法 `s`；
- [app_node_fsm.h:292-314](../02_MCU_Code/APP/app_node_fsm/app_node_fsm.h#L292-L314)：新增 `app_node_fsm_request_scan_order()` 跨任务请求接口。

注意：裸 `s` 的含义已由“井上向默认直接下级发送远程 SCAN”改为“串口所连接节点本机扫下行”。井上需要远程扫频时必须显式填写其他目标地址。

#### 2. 本机请求仍由 Fsm 任务统一执行

Cmd 任务只投递单槽事件，不直接切换状态或操作 DAC/PA。Fsm 任务消费请求后：

1. 停止当前解调；
2. 调用 `bsw_bfsk_mod_stop()` 关闭 PA、休眠 DAC，覆盖普通 BFSK 和扫频/1010 直发；
3. 清除遗留暂存帧，避免旧帧在新 SCAN 状态中误发；
4. 调用 `app_node_fsm_on_scan_order()` 进入目标状态。

实现见 [app_node_fsm.c:334-359](../02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L334-L359)。

已额外处理两个边界：

- 不等待暂存帧自然清空，避免握手异常遗留 pending 使串口请求永久挂起；
- 已处于 NODE_SCAN/NODE_SCAN_LISTEN 时重复命令不停止硬件，避免同态守卫返回后 PA/DAC 被关闭且入口函数未重新执行。

#### 3. 无线 CONTROL_SCAN 排查结论

无线目标节点的调用链为：

```text
app_frame_handler_dispatch()
  → _handle_control_scan()
  → app_node_fsm_on_scan_order()
  → NODE_SCAN / NODE_SCAN_LISTEN
```

确认结果：

- 井上/中继目标：非底节角色直接进入本机下行 NODE_SCAN；
- 底节目标：进入 SCAN_LISTEN，等待上级扫频；
- `_handle_control_scan()` 不调用 `bsw_node_id_get_downstream()`，也不要求 `bsw_node_id_has_downstream()`；
- `app_node_fsm_has_downlink()` 只表示“本机角色不是底节、拓扑上具备下行方向”，不表示已经学习到下级地址；
- 新下级地址仍由后续 `FREQ_PAIR.SRC` 学习。

同时修正了井上角色门禁：目标是本机的 `CONTROL_SCAN` 现在可以通过，其他 QUERY/CONTROL 仍拒绝，见 [app_frame_handler.c:471-488](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L471-L488)。

需要区分：**远程无线命令在到达目标前仍需要已有链路和逐跳路由地址；命令到达目标后，目标扫描自己的未知下级，不需要预先知道新下级地址。**

#### 4. 涉及文件与验证

本次涉及：

- `app_remote_cmd.c/.h`：命令语义、参数错误、整行超限和注释；
- `app_node_fsm.c/.h`：单槽跨任务请求、Fsm 消费和物理层接管；
- `app_frame_handler.c`：井上无线 SCAN 门禁与无线入口说明；
- `app_task.c`、`bsw_proto.h`：同步更新入口说明。

已完成两轮独立只读复核及边界复验，最终 Keil 构建：

```text
0 Error(s), 0 Warning(s)
```

尚未进行硬件在环。AUD-001 可以在完成“空白 Flash 首跳建链、首跳重建、各角色串口本机扫频、无线远程扫频、重复命令和超长命令”实机回归后关闭。

---

## AUD-002：中继本机回复可能沿用错误的 DOWNLINK 方向

- **级别**：P1
- **类别**：中继路由 / 收发频点 / 查询回复
- **状态**：已修复，待硬件在环

### 问题描述

中继向下转发帧时，会调用：

```c
app_msg_freq_set_tx_dir(APP_FREQ_DIR_DOWNLINK);
```

发送完成后，MOD 收尾只休眠 DAC、重启解调，不恢复默认发送方向。之后若收到目标是本机的查询：

1. `is_local_cmd=true`，绕过转发分支；
2. 回复帧的 `dst` 被正确填为直接上级；
3. `_send_frames()` 只暂存回复，不设置 `UPLINK`；
4. `route.to_uplink` 被写入，但没有任何消费者据此切换频点；
5. `app_msg_send_try_start()` 通过 `app_msg_freq_tx_pair()` 取到仍为 DOWNLINK 的频对。

### 代码证据

- [app_frame_handler.c:423-430](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L423-L430)：转发时设置发送方向；
- [app_frame_handler.c:539-548](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L539-L548)：只记录 `to_uplink`，未设置方向；
- [app_frame_handler.c:620-638](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L620-L638)：温压回复地址构造；
- [app_frame_handler.c:675-686](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L675-L686)：电池回复地址构造；
- [app_frame_handler.c:1313-1341](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L1313-L1341)：`_send_frames()` 只暂存；
- [app_link.c:699-705](../02_MCU_Code/APP/app_link/app_link.c#L699-L705)：MOD 收尾不恢复方向；
- [app_msg_freq.c:329-332](../02_MCU_Code/APP/app_msg_freq/app_msg_freq.c#L329-L332)：实际发送频对由 `s_tx_dir` 决定；
- [app_msg_send.c:76-90](../02_MCU_Code/APP/app_msg_send/app_msg_send.c#L76-L90)：物理发送前加载该方向频对。

### 影响

帧头地址正确，但波形使用错误频对，上级无法解调。温压、电池、频点和目标是中继本机的心跳回复均可能受影响。

显式设置 UPLINK 的逐跳 ALIVE 和链路告警不属于该缺陷路径，不能将本问题扩大为“所有上行帧都错频”。

### 修复方向

- 每帧暂存前根据实际路由方向设置发送方向，而不是依赖历史全局状态；
- 普通本地回复可依据 `route.to_uplink` 或来源方向统一设置；
- 更稳妥的方案是把方向作为发送请求的显式属性，避免隐式共享状态残留；
- 不建议只在 MOD 收尾“恢复默认值”，因为连续转发和跟随帧仍要求每次发送都明确方向。

### 验收标准

按以下顺序连续执行，不再错频：

1. 井上查询深层节点；
2. 查询途经中继本机；
3. 再查询深层节点；
4. 再查询该中继本机；
5. 对中继本机执行心跳查询。

### 修复与复核记录（2026-12-23）

#### 1. 保持双通道接收，只统一发送选频

LINKED 接收仍由 `app_link._restart_demod()` 同时注入上/下行两套频对，`app_msg_receive` 继续并行泵两个协议通道，不恢复任何接收方向切换。

发送方向在最终组帧完成后统一解析：

```text
接收 SRC + payload 端到端地址 → 决定本机处理/转发及如何组输出帧头
最终输出帧头 DST             → 决定当前物理跳使用哪套频对
```

单播规则：

- `DST < 本机` → UPLINK；
- `DST > 本机且 DST <= 49` → DOWNLINK；
- `DST == 本机`、DST 越界、local 非法或 `SRC != 本机` → 拒绝暂存；
- 广播仅允许 ASK_FREQ_PAIR，固定 DOWNLINK，对应扫频方向未知下级广播；
- 监听方单播 FREQ_PAIR 回复因 `DST<本机` 自动选择 UPLINK。

QUERY/CONTROL 的最终目标、RESPOND 的最终来源、ALARM 故障对和其他 payload 均不参与物理选频，避免深层 RESPOND、ALIVE 和 ALARM 被端到端载荷误导。

实现见 [app_msg_send.c:67-108](../02_MCU_Code/APP/app_msg_send/app_msg_send.c#L67-L108)。

#### 2. 方向随 pending 帧保存

`TxPendingBuffer_t` 新增 `tx_dir`，普通帧和 ACK 帧暂存时与字节流、长度一起保存。`app_msg_send_try_start()` 在每次物理发送前：

1. 用 `pending.tx_dir` 覆盖任何历史全局方向；
2. 加载该方向频对；
3. 频对未锁定时返回 false，pending 和方向保留，不退用另一侧；
4. 停解调并启动调制器。

因此即使暂存后 LBT、路由或其他状态逻辑修改全局 `s_tx_dir`，实际波形仍使用本帧方向。实现见 [app_msg_send.c:179-268](../02_MCU_Code/APP/app_msg_send/app_msg_send.c#L179-L268)。

现有业务路径中的 `set_tx_dir()` 暂时保留为预设，但最终权威是 pending 帧头方向；协议格式、CRC、转义和双通道接收均未改变。

#### 3. 握手失败 fail-closed

- `app_msg_send_ack()` 的未初始化、NULL、地址/帧类型非法和打包失败四类返回均清旧 pending；
- ACK 成功覆盖时，字节流、长度和方向一起替换；
- `app_scan._send_ask_freq_pair()` 只有 ACK 暂存成功才调用 `try_start()`，失败额外 flush 并记录日志，旧帧不会被误发；
- 监听方仍要求 dispatch 成功且存在新 pending 才进入回复发送状态。

见 [app_msg_send.c:298-342](../02_MCU_Code/APP/app_msg_send/app_msg_send.c#L298-L342) 和 [app_scan.c:337-364](../02_MCU_Code/APP/app_scan/app_scan.c#L337-L364)。

#### 4. 覆盖路径与验证结果

已逐一复核：

- 6 个 `app_msg_send_frame()` 实际调用点；
- 2 个 `app_msg_send_ack()` 实际调用点；
- 4 个 `app_msg_send_try_start()` 实际调用点；
- 普通本机回复、跨侧转发、井上主动请求、ALIVE、ALARM、followup、扫频方广播 ASK、监听方单播回复；
- 暂存后全局方向被反向修改、目标方向频对未锁定、异常地址和 ACK 各失败分支。

独立只读复审最终结论为 **PASS**，未发现剩余功能缺陷。地址方向决策矩阵 14 项全部通过，最终 Keil 构建：

```text
0 Error(s), 0 Warning(s)
```

同步更新了 `app_msg_send.h`、`app_frame_handler.h`、`app_link.c` 等接口/职责注释，明确发送核心按最终帧头裁决。

尚未进行硬件在环。AUD-002 可以在完成“双频对实机抓取 + 本机回复/深层转发交替 + ALIVE/QUERY 跟随帧 + 握手双方波形频点”回归后关闭。

---

## AUD-003：FREQ_PAIR 丢失导致建链双方状态分裂

- **级别**：P1（影响等级，不再作为必修缺陷）
- **类别**：握手可靠性 / 有损半双工协议残余风险
- **状态**：接受风险，不修改握手机制

### 问题描述

监听方仅凭本地 FREQ_PAIR 已发完，就上报 `SCAN_LISTEN_EVENT_LINKED`。若该帧空口丢失或 CRC 失败：

1. 监听方进入 LINKED；
2. 扫频方未收到 FREQ_PAIR，13 秒收包窗口超时；
3. 扫频方退回 WAIT_1010，期待监听方重发 1010；
4. 监听方已经离开 WAIT_ASK_FREQ_PAIR，不再运行 1010 重发逻辑；
5. 扫频方最终耗尽小循环并 GIVEUP；
6. 监听方仍保持 LINKED，且现有 LINKED 没有首帧确认超时或通用静默退出。

### 代码证据

- [app_scan_listen.c:657-715](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L657-L715)：1010 重发只存在于 WAIT_ASK_FREQ_PAIR；
- [app_scan_listen.c:734-755](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L734-L755)：本地发完即上报 LINKED；
- [app_scan.c:506-555](../02_MCU_Code/APP/app_scan/app_scan.c#L506-L555)：扫频方收包失败后回 WAIT_1010；
- [app_link.c:1102-1131](../02_MCU_Code/APP/app_link/app_link.c#L1102-L1131)：LINKED 只检查配置失效或再次检测到扫频。

### 影响

同一轮握手无法自行收敛，形成“监听方成功、扫频方失败”的长期状态分裂。只有再次外部发起完整扫频等额外动作才可能恢复。

### 修复方向

需要在协议层明确最终确认责任，可选方向包括：

- 增加最终确认帧，监听方收到确认后才提交 LINKED；
- 或保留当前帧型，但让监听方在 LINKED 前具有可重发的 FREQ_PAIR 状态，并让扫频方能够重新请求；
- 或增加严格的“建链后首帧确认”超时和回退机制。

无论选择哪种方案，都必须保证丢最后一个回复后双方最终回到一致状态。

### 验收标准

分别对 ASK、FREQ_PAIR 和最终确认（如新增）执行定向丢帧：

- 任一条帧丢失后，双方最终要么都 LINKED，要么都回到可重试状态；
- 不允许单侧长期 LINKED；
- 重试次数、超时和日志均有明确上限与出口。

### 处理结论（2026-12-23）：接受协议残余风险

本结论取代上方“修复方向/验收标准”，上方内容仅作为曾讨论的增强方案存档，不再作为本轮开发要求。

项目继续保持现有三次握手，不增加第四次确认帧，不新增 LINKED 首帧确认或通用静默回退。理由如下：

1. 监听方本地发完 FREQ_PAIR，只能证明本机已经完成波形发送，不能证明扫频方已经收到；
2. 即使增加第四次 ACK，也只会把“最后一次确认可能丢失”的窗口转移到另一条帧，有限次握手无法在有损半双工信道上做到绝对双方确认；
3. 在链路质量稳定、前两次握手已成功的前提下，项目接受最后一次 FREQ_PAIR 大概率也能成功的设计假设；
4. 前两次成功只能降低主观概率，不构成最后一次必然成功的数学保证；持续干扰、收发灵敏度差异等仍可能导致末帧丢失。

因此，末帧空口丢失后“监听方 LINKED、扫频方最终 GIVEUP”的现象被明确记录为 **已接受的低概率协议边界**，不再列为必须修复的功能缺陷。异常后的恢复依赖下一次外部/上位机扫频命令，不承诺本轮自动收敛。

代码中的相关注释应避免再绝对声称“下级之后一定会重发 1010”：若监听方仍在 WAIT_ASK_FREQ_PAIR，它可以重发；若监听方已因本地发完而进入 LINKED，则本轮扫频方只能按现有超时退出。该注释澄清可随 AUD-004 一并处理，不改变状态机行为。

若后续实机表明末帧丢失概率不可接受，再重新开启最终确认、可重发回复或首帧回退方案的协议设计评审。

---

## AUD-004：监听方在握手提交前持久化配置

- **级别**：P1
- **类别**：Flash 持久化 / 握手提交点 / 掉电恢复
- **状态**：已修复，待硬件在环验证

### 问题描述

当前顺序不是“回复成功后落盘”，而是：

1. 收到 ASK_FREQ_PAIR；
2. 学习上级地址和频点；
3. `app_node_fsm_on_freq_pair_received()` 立即 `persist()`；
4. dispatch 返回后才暂存 FREQ_PAIR；
5. 随后才调用 `try_start()` 进行物理发送；
6. 发送失败或超时只清 RAM 中的上行频点，不撤销 Flash。

因此，即使实际回复从未成功发出，Flash 也可能已经记录了一套完整上行配置。

### 代码证据

- [app_frame_handler.c:1039-1045](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L1039-L1045)：ASK 处理尾部通知 FSM；
- [app_node_fsm.c:473-481](../02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L473-L481)：SCAN_LISTEN 分支立即落盘；
- [app_frame_handler.c:539-543](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L539-L543)：随后才暂存回复；
- [app_scan_listen.c:672-684](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L672-L684)：之后才真正启动发送；
- [app_scan_listen.c:337-356](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L337-L356)：失败只清运行时配置；
- [app_msg_freq.c:285-289](../02_MCU_Code/APP/app_msg_freq/app_msg_freq.c#L285-L289)：`clear_uplink()` 不更新 Flash；
- [app_node_fsm.c:85-99](../02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L85-L99)：上行频点有效时，重启可直接选择 LINKED。

### 影响

一次未完成的握手可能被当成已提交配置持久化。若上级地址也同时恢复完整，现有 LINKED 检查不会仅因“上次握手实际失败”而自动回退。

### 修复方向

- 将持久化动作移动到明确的握手提交点；
- 发送失败、重试耗尽时不得留下“已提交”的新记录；
- 与 AUD-003 一起设计，避免只移动落盘语句却仍保留双方状态分裂；
- 若需要暂存未提交配置，应使用单独状态，而不是直接覆盖已生效记录。

### 验收标准

1. FREQ_PAIR 启动失败后断电重启，不得恢复为已成功 LINKED；
2. FREQ_PAIR 空口丢失后的恢复行为与 AUD-003 的设计一致；
3. 只有协议定义的提交点完成后，Flash 才更新；
4. 旧有效配置在新配置未提交前仍应可用，或明确按设计作废并记录原因。

### 处理结论（2026-12-23）：只修复本地提交顺序，不追求空口绝对确认

AUD-004 与 AUD-003 分开处理。AUD-004 要消除的是“连本地发送都没有完成就提前落盘”，它不需要第四次握手，也不试图证明对端已经收到。

确定的代码方案为：

```text
收到 ASK_FREQ_PAIR
  → 学习上级地址/频点，只更新 RAM
  → 暂存并启动 FREQ_PAIR 回复
  → 等待本地 mod IDLE 且无 pending，即 tx_done
  → 持久化上行配置
  → 进入 LINKED
```

拟修改点：

1. 删除 `app_node_fsm_on_freq_pair_received()` 在 NODE_SCAN_LISTEN 分支中的立即 `app_msg_freq_persist()`，保留方向设置；
2. `app_scan_listen` 仍按现有逻辑在本地真正发完后上报 `SCAN_LISTEN_EVENT_LINKED`；
3. `app_node_fsm._state_run_scan_listen()` 消费该事件时先执行持久化，再迁移 NODE_LINKED；
4. 本地启动失败、发送超时或重试耗尽继续走 `_reset_to_sweep()`，不得把本轮新配置写入 Flash；
5. 不新增帧类型，不改变现有三次握手。

边界归属：

- 本地 PA/DAC/调制器发送失败：属于 AUD-004，必须做到不落盘；
- 本地已经 tx_done、配置已经保存，但 FREQ_PAIR 空口丢失：属于 AUD-003 的接受风险，允许监听方按协议进入 LINKED；
- Flash 自身写入失败及其返回处理：仍由 AUD-011/AUD-012 单独闭环，不在本项扩展。

### 修复与复核记录：已完成代码修改

原“当前仅确定方案、代码尚未实施”的状态已结束，实际修改如下：

1. `app_node_fsm_on_freq_pair_received()` 的 NODE_SCAN_LISTEN 分支已删除立即 `app_msg_freq_persist()`，收到 ASK 后只更新 RAM 中的上行方向；
2. `_state_run_scan_listen()` 仅在收到 `SCAN_LISTEN_EVENT_LINKED` 后先 `persist()`，再迁移 NODE_LINKED；
3. `SCAN_LISTEN_EVENT_LINKED` 仍要求本地调制器 IDLE 且发送 pending 已清空，只有 FREQ_PAIR 真正完成物理发送才会产生；
4. 本地启动失败会保留 pending，发送兜底超时、握手超时和重试耗尽均退回 SWEEP，不会产生 LINKED 事件，因此不会执行本轮落盘；
5. 扫频方收到 FREQ_PAIR 后的提交，以及 NODE_LINKED 中显式刷新频点后的提交保持原逻辑，未扩大修改范围；
6. 本地发完但空口丢失仍按 AUD-003 接受风险处理；Flash 自身写入失败和返回处理仍归 AUD-011/AUD-012。

独立只读复核检查了全部业务持久化调用点、LINKED 事件发完门控和失败/超时出口，结论 PASS。Keil 全量构建结果为 0 Error(s)、0 Warning(s)。目标板仍需通过“本地发送失败后断电不恢复假 LINKED、tx_done 后才提交”的故障注入测试完成最终销项。

---

## AUD-005：1010 检测存在半窗相位盲区

- **级别**：P1
- **类别**：Goertzel / 窗口对齐 / 1010 检测
- **状态**：暂缓；当前保持 200ms 更新，待目标板 DWT 实测后决定
- **触发条件**：特定收发相位和幅度关系；不是所有相位必然失败

### 问题描述

当前参数：

- 1010 每个频点持续 200ms；
- SCAN 使用 200 点单比特窗，即 200ms；
- 每 200ms 才更新一次；
- 没有在对方 1010 起始边沿对齐窗口；
- SCAN 对同频结果去重，只有频率变化才注入事件。

当窗口与码元边界约错开半个窗口时，每个窗口都可能包含固定比例的 f0/f1。若两频接收幅度不同，主频可能始终由幅度更大的频率占据，不再随 1010 翻转。

### 代码证据

- [app_freq_detector.c:19-20](../02_MCU_Code/APP/app_freq_detector/app_freq_detector.c#L19-L20)：窗长和更新周期；
- [app_freq_detector.c:123-160](../02_MCU_Code/APP/app_freq_detector/app_freq_detector.c#L123-L160)：已细化到两个接收子阶段，但仍按 200ms 节拍取窗，没有与对方 1010 起始边沿对齐；
- [app_freq_detector.c:175-186](../02_MCU_Code/APP/app_freq_detector/app_freq_detector.c#L175-L186)：SCAN 同频去重；
- [bsw_freq_analyzer.c:136-151](../02_MCU_Code/BSW/bsw_freq_analyzer/bsw_freq_analyzer.c#L136-L151)：只选择最大能量频点；
- [app_scan.c:677-688](../02_MCU_Code/APP/app_scan/app_scan.c#L677-L688)：必须累计至少 6 次切换。

### 数值复核示例

主机仿真采用：

```text
fs = 1000Hz，N = 200
f0 = 20Hz，f1 = 40Hz
两频峰值分别为 100 和 101 ADC counts（只差 1%）
码元边界与分析窗口偏移 100ms
```

连续 8 个分析窗均选择 40Hz：

```text
40, 40, 40, 40, 40, 40, 40, 40Hz
```

独立反证复核同时表明，0/50/90/110ms 等部分偏移可以检测到切换。因此应表述为“特定相位盲区”，不能表述为“所有相位均无法检测”。

### 影响

真实 1010 已经发出，但扫频方无法形成 6 次切换，最终 WAIT_1010 超时并建链失败。重试时若节拍关系不变，可能重复落入同一盲区。

### 修复方向

- 使用短于 bit 的窗口并保留足够重叠，或显式跟踪边界相位；
- 不应只依赖“最大能量主频是否变化”，可增加双频能量比例和双频同时存在时的处理；
- 保证最差相位下仍有足够有效切换事件；
- 修改窗口后需同步检查 Goertzel 门限、幅度标度和扫频监听侧既有逻辑。

### 验收标准

对相位 0~190ms 按 10ms 步进扫描，并覆盖多组 f0/f1 幅度比：

- 每个合法 1010 会话均能确认；
- 不允许特定相位持续输出同一主频；
- 纯单频、噪声和非 1010 波形不得误确认。

### 阶段性处理结论：保持 200ms，等待目标板时序实测

当前硬件板尚未完成，无法取得 STM32L476 目标板上的真实 Goertzel/Fsm 执行时间。因此本项暂缓修改更新周期，不用 PC 仿真耗时或理论指令估算代替目标板结论。

现阶段保持不变：

```text
BFSK bit 时长：          200ms（20Hz 至少 4 个载波周期）
扫频单频点驻留：         400ms（20Hz 至少 8 个载波周期）
SCAN 1010 分析窗：       200 点 / 200ms
SCAN_LISTEN 扫频分析窗： 400 点 / 400ms
分析更新周期：           200ms
```

已完成的独立优化：`app_freq_detector_task()` 已从主状态门控细化为主状态 + 子阶段门控：

- 仅 `NODE_SCAN + SCAN_PHASE_WAIT_1010` 执行 200 点快照与 Goertzel；
- 仅 `NODE_SCAN_LISTEN + LISTEN_PHASE_SELECT_FREQ` 执行 400 点快照与 Goertzel；
- 主动扫频、监听方回发 1010、双方握手帧调制等其余子阶段均在快照前返回；
- 从非分析阶段进入或窗型切换时重置频率去重与首次分析节拍；
- 修改后 Keil 构建为 0 Error(s)、0 Warning(s)。

该门控只消除了无消费者阶段的计算和日志负担，**没有修复半窗相位盲区**，因此 AUD-005 不能标记为已解决。

板卡可用后的恢复处理步骤：

1. 保持 200ms 更新，用 DWT Cycle Counter 分别测量 200/400 点快照、Goertzel、事件与日志、完整 Fsm 迭代的最大值和平均值；
2. 测量期间只累积 RAM 统计，会话结束后一次性输出，避免测量日志自身扰动时序；
3. 同时记录 Fsm 相邻迭代间隔，并覆盖正常扫频、合法 1010、多相位、强信号、噪声及决选成功/失败路径；
4. 若分析型 Fsm 最大迭代接近或超过 10ms，则不加密更新，先优化三角函数、双精度运算或日志；
5. 若最大迭代和平均负载均有充足余量，再试 50ms；余量一般时优先 100ms；
6. 试改后重新进行全相位 1010、纯噪声、扫频幅度表与波形节拍回归，最终才能关闭本项。

在此之前先处理其他不依赖硬件实测的问题，不把“保持 200ms”误认为接受 AUD-005 的检测盲区。

---

## AUD-006：物理解调复位未同步协议接收状态

- **级别**：P1
- **类别**：解调器 / 协议状态机 / 会话同步
- **状态**：已修复，待硬件在环验证

### 问题描述

连续 UNKNOWN 或长边沿间隙会清空物理层的窗口、bit_count 和 consumed_bits，但不会通知协议层。若协议层此前已经收到半帧，其 `phase`、payload 进度和 CRC 进度仍保留。

下一帧到达后，新 bit 会继续被旧协议状态消费，而不是从 SEEK_HEAD 开始。

### 代码证据

- [bsw_bfsk_demod.c:154-168](../02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L154-L168)：`_reset_pipe()` 只复位移物流水线；
- [bsw_bfsk_demod.c:250-260](../02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L250-L260)：连续 UNKNOWN 触发；
- [bsw_bfsk_demod.c:563-571](../02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L563-L571)：上升沿长间隙触发；
- [bsw_bfsk_demod.c:629-636](../02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L629-L636)：下降沿长间隙触发；
- [app_msg_receive.c:52-63](../02_MCU_Code/APP/app_msg_receive/app_msg_receive.c#L52-L63)：只有 start 显式复位双协议通道；
- [app_msg_receive.c:76-93](../02_MCU_Code/APP/app_msg_receive/app_msg_receive.c#L76-L93)：overflow 有协议复位，UNKNOWN/长间隙没有等价事件；
- [bsw_proto.c:697-789](../02_MCU_Code/BSW/bsw_proto/bsw_proto.c#L697-L789)：新 bit 按旧 phase 继续消费。

### 影响

下一帧可能被吞掉或以 BAD_CRC 结束。通常可通过后续 ERROR 路径恢复，不应夸大为永久失步，但会扩大一次物理异常造成的丢帧范围。

### 修复方向

- 为解调器增加明确的“会话被物理层复位”事件；
- 上层收到后应对对应协议通道执行 `proto_rx_init()`；
- 双通道需要分别维护复位事件，避免一路异常清掉另一路已经完成的合法帧；
- 不建议简单假设下一次 CRC 错误能够覆盖所有场景。

### 验收标准

在 DST、SRC、PAYLOAD、CRC 各阶段分别注入：

- 连续 UNKNOWN；
- 超过 300ms 的边沿间隙；
- 噪声后紧接合法帧。

合法帧必须能够从 HEAD 重新开始解析，另一通道不得被误清。

### 修复与复核记录：已完成代码修改

实际实现采用逐通道事件，不让 ISR/HAL 回调直接访问协议层：

1. `demod_pipe_t` 新增 `volatile bool session_reset`；`_reset_pipe()` 在连续 UNKNOWN、长边沿间隙以及启停复位时只置位本通道事件；
2. `bsw_bfsk_demod_drain_bits()` 的输出参数语义扩展为 `out_session_reset`，同时覆盖物理复位和原 bit 缓冲溢出，未继续增加 API 参数；
3. drain 在同一临界区内取走并清除 session_reset、overflow，读取 bit 游标并复制新增 bit，保证 ISR 复位与任务 drain 原子；
4. 即使没有新增 bit，也能上报复位事件；溢出仍由 BSW 在任务上下文单独记录原日志；
5. `app_msg_receive_run()` 仅对发生事件的对应协议通道执行 `proto_rx_init()`，不会由一路 UNKNOWN 清掉另一路；
6. 协议通道已经处于 DONE 或 ERROR 时保留待取结果，不被本路或另一路后续物理复位吞掉；非终态半帧才重新从 SEEK_HEAD 开始；
7. 必要的协议复位完成后，本次 drain 已取得的新 bit 仍继续 `proto_rx_feed_bits()`，不会把复位后新会话的首批 bit 一并丢弃。

同步更新了 `bsw_bfsk_demod.h` 和 `app_msg_receive.h` 的接口契约。全工程 drain 唯一业务调用点已使用新语义，无遗漏旧参数。

独立只读复核覆盖 ISR/任务竞态、启动/停止复位、溢出、双通道终态保留及复位后新 bit 交付，结论 PASS。Keil 全量构建结果为 0 Error(s)、0 Warning(s)。仍需在目标板按 DST/SRC/PAYLOAD/CRC 阶段注入 UNKNOWN 和超过 300ms 的间隙，验证真实中断序列后完成最终销项。

---

## AUD-007：任务创建失败没有系统级失败出口

- **级别**：P1
- **类别**：FreeRTOS / 启动可靠性 / 看门狗
- **状态**：已修复，待硬件在环验证

### 问题描述

`osThreadCreate()` 返回 NULL 后，当前代码只打印日志并继续创建其他任务，随后正常返回并启动调度器。

如果 Fsm 创建失败，通信状态机永远不运行；如果 Sensor 或 Cmd 失败，也会形成永久功能残缺。只要 idle 任务仍能运行，idle hook 就会持续喂狗，因此 IWDG 不会把这种状态识别为需要复位的故障。

### 代码证据

- [app_task.c:158-171](../02_MCU_Code/APP/app_task/app_task.c#L158-L171)：失败只打印，最后还打印表项总数而非实际成功数；
- [app_main.c:88-96](../02_MCU_Code/APP/app_main/app_main.c#L88-L96)：任务创建后正常返回；
- [main.c:32-44](../02_MCU_Code/Keil_Project/Core/Src/main.c#L32-L44)：无条件启动调度器；
- [freertos.c:79-85](../02_MCU_Code/Keil_Project/Core/Src/freertos.c#L79-L85)：idle 持续喂狗。

### 修复方向

- 将核心任务创建失败定义为启动失败，不允许带病运行；
- 记录实际失败任务并进入明确复位出口；
- 如果未来确实允许某个非核心任务降级运行，应逐项定义降级能力和恢复机制，不能统一忽略。

### 验收标准

分别强制 Sensor、Cmd、Fsm 创建失败：

- 核心任务失败必须有明确复位或安全出口；
- 不得出现功能永久缺失但看门狗持续正常喂狗的状态；
- 日志应反映真实成功/失败数量。

### 修复与复核记录：已完成代码修改

`app_task_create_all()` 现在逐项检查 Sensor、Cmd、Fsm 的 `osThreadCreate()` 返回值。任一项失败都会打印具体失败任务名并调用 `NVIC_SystemReset()`，不再继续创建其余任务或带病启动调度器；全部创建成功日志只在完整成功后到达。IWDG 仍在任务创建前启动，复位出口不依赖 idle 任务是否运行。

独立只读复核已覆盖三个任务分别失败及全部成功路径，结论 PASS。Keil 全量构建结果为 0 Error(s)、0 Warning(s)。仍需在目标板分别注入任务分配失败，确认实际复位和日志后完成最终销项。

---

## AUD-008：扫频和 1010 直发路径缺预热与冷却

- **级别**：P2
- **类别**：功放时序 / DAC / 建链物理层
- **状态**：已修复，待硬件在环验证

### 问题描述

普通 BFSK 协议帧通过 `bsw_bfsk_mod` 发送，已有 60ms WARMUP 和 60ms COOLDOWN。但扫频和 1010 直接操作 DAC/PA，绕过该状态机：

- 扫频在 PA 打开的同一调用序列中立即输出第一个频点；
- 扫频结束后直接 DAC sleep 和 PA off；
- 1010 在 PA 打开后立即输出 f0；
- 1010 到期后立即 DAC sleep、PA off 并启动解调，没有保持末位载波 60ms。

### 代码证据

- [app_scan.c:142-155](../02_MCU_Code/APP/app_scan/app_scan.c#L142-L155)：扫频无预热；
- [app_scan.c:202-217](../02_MCU_Code/APP/app_scan/app_scan.c#L202-L217)：末频后直接 DAC sleep；
- [app_scan.c:232-236](../02_MCU_Code/APP/app_scan/app_scan.c#L232-L236)：转 WAIT_1010 时立即关 PA；
- [app_scan_listen.c:560-579](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L560-L579)：1010 无预热；
- [app_scan_listen.c:612-627](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L612-L627)：1010 无末频冷却；
- [bsw_bfsk_mod.c:236-268](../02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L236-L268)：普通帧预热已存在；
- [bsw_bfsk_mod.c:301-339](../02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L301-L339)：普通帧冷却已存在。

### 影响

- 首个扫频频点的稳定输出时间可能不足完整 400ms；
- 1010 首 bit 的相当部分可能处于 PA 建立期；
- 末频/末 bit 可能缺完整载波尾部；
- 与项目“所有上总线波形统一 60ms 预热、冷却”的约束不一致。

### 修复方向

为两条直发路径增加明确的预热和冷却子阶段，而不是依赖注释声称“持续时间较长所以可以忽略”。收发切换和超时要同步把新增时间纳入预算。

### 验收标准

示波器或 HIL 确认：

- PA 使能到首个有效码元之间满足 60ms；
- 末位载波保持满足 60ms；
- 接收侧首、尾码元均完整；
- 所有新增时间仍落在现有建联超时预算内。

### 修复与复核记录：已完成代码修改

1. 在 `mcal_syscfg.h` 新增统一 `MCAL_SYS_CFG_PA_WARMUP_MS`，普通 BFSK、扫频和 1010 均使用同一 60ms 预热配置；冷却继续由 `MCAL_SYS_CFG_PA_COOLDOWN_MS` 统一推导，当前同为 60ms。
2. 扫频进入时先让 DAC 休眠，再开 PA 并只装载首频点；预热届满后才选择 REG0 并唤醒 DAC。有效会话从实际起发时刻锚定，9 个频点仍各发送 400ms。末频点有效 400ms 结束后 DAC 休眠，PA 保持到原有 200ms 会话尾窗结束再关闭，编译期断言保证该尾窗不短于 60ms 冷却要求。
3. 1010 首发和超时重发都重新执行完整预热；预热期间 DAC 始终休眠，不会应用旧活动槽。实际起发后有效 1010 保持 4000ms，再保持最后载波 60ms，随后才关闭 DAC/PA 并启动接收。
4. 扫频方 `SCAN_1010_TAIL_MS` 同步改为 `SCAN_1010_WAVE_MS + MCAL_SYS_CFG_PA_COOLDOWN_MS`，当前为 4060ms，避免对端尚未完成冷却和接收切换时提前发 ASK。相关握手总预算由宏自动跟随。

预热时间暂不改为 20ms：TPA3116D2 的 15ms 是标称启动时间，20ms 仅约 1.33 倍余量；在目标板尚未完成、无法实测温度/电压/批次差异时，继续采用约 4 倍余量的 60ms。相比秒级握手，多出的 40ms 代价很小，且预热、冷却均不压缩 200ms bit、400ms 扫频驻留和 4000ms 有效 1010。

独立只读复核覆盖 DAC `sleep/select/set_freq` 真实副作用、首发/重发、重复进入、PA 失败、停止路径和 tick 回绕，结论 PASS。Keil 全量构建结果为 0 Error(s)、0 Warning(s)。仍需示波器/HIL 实测 PA 使能、DAC 输出和收发切换时序后完成最终销项。

---

## AUD-009：ADC 快照没有采满/运行状态门禁

- **级别**：P2
- **类别**：ADC DMA / Goertzel / 首窗有效性
- **状态**：已修复，待硬件在环验证

### 问题描述

`bsw_adc_ringbuf_enable()` 会先清空 512 点缓冲并清 `s_data_ready`，但 `snapshot_n()` 只检查初始化、指针和长度，不检查：

- ADC 是否正在运行；
- 缓冲是否曾完成有效采集；
- 当前请求窗口是否已由真实样本填满。

因此调用方可能把“部分清零值 + 部分真实 ADC 直流偏置”当作有效波形分析。

### 代码证据

- [bsw_adc_ringbuf.c:163-187](../02_MCU_Code/BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.c#L163-L187)：enable 清缓冲、清 ready；
- [bsw_adc_ringbuf.c:208-255](../02_MCU_Code/BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.c#L208-L255)：snapshot 无运行/采满检查；
- [app_freq_detector.c:150-186](../02_MCU_Code/APP/app_freq_detector/app_freq_detector.c#L150-L186)：SCAN/SCAN_LISTEN 直接消费返回 OK 的快照；
- [bsw_freq_analyzer.c:62-105](../02_MCU_Code/BSW/bsw_freq_analyzer/bsw_freq_analyzer.c#L62-L105)：直接对原始样本做 Goertzel，没有首窗有效性判断。

### 数值示例

在完全无交流信号、真实 ADC 直流偏置为 2048 的模型下，400 点窗口中只有 10 点为 2048、其余为清零值时，部分频 bin 的功率可达到约 `3.68×10^8`，明显高于当前 `2×10^7` 门限。

该示例证明“可以产生伪频点”，不表示每次 enable 都必然发生。

### 影响

- 提前启动扫频监听会话；
- 污染 max-hold 幅度表；
- 向 1010 检测注入虚假候选频率；
- 读取停止状态下的陈旧缓冲仍被当成成功。

LINKED 偷看和 LBT 已显式等待窗口采满，这两条路径不受同一首窗问题影响。

### 修复方向

- 记录单调有效样本数或窗口代际；
- `snapshot_n()` 对未运行或窗口未采满返回明确错误；
- 上层收到未就绪结果时只等待，不得沿用旧结果或注入频点事件；
- 不要只依赖首次完整 DMA 回调，因为 400 点窗口在 512 点首次回卷前也可能已经有效。

### 验收标准

1. enable 后立即请求 200/400 点窗口，必须返回未就绪；
2. 采满足够真实点数后才允许返回 OK；
3. 纯 DC 从零到偏置的建立过程不得产生频点事件；
4. LINKED 偷看、LBT 和噪声监测不能回归。

### 修复与复核记录：已完成代码修改

`bsw_adc_ringbuf_snapshot_n()` 新增运行状态和首轮真实采满门禁：未运行返回 `BSW_ADC_RINGBUF_ERR_STATE`；首次整圈前，在与写位置读取相同的关中断临界区内读取 DMA CNDTR，以 `CAPACITY - CNDTR` 计算本轮真实已写点数，不足请求 `len` 时返回新增的 `BSW_ADC_RINGBUF_ERR_NOT_READY`，且不拷贝输出。达到请求长度后即可快照，不再错误等待完整 512 点；首次全传输完成后继续沿用整圈有效标志。

全工程 Goertzel、LINKED 偷看及 RMS/LBT 消费点均已核查，只在返回 `BSW_ADC_RINGBUF_OK` 时消费样本；RMS 辅助函数在非 OK 时返回 0，不会把 `enable()` 清零区送入分析。首轮门禁因此同时覆盖 100/200/400 点请求，512ms 整圈后的历史窗口行为保持不变。

独立只读复核覆盖 `len-1/len` 边界、启停/重启、PRIMASK 恢复及所有快照消费点，结论 PASS。Keil 全量构建结果为 0 Error(s)、0 Warning(s)。仍需在目标板验证真实 DMA 计数、纯 DC 建立过程和首窗频点事件后完成最终销项。

---

## AUD-010：新下级地址未知时，扫频失败无结果帧

- **级别**：P2
- **类别**：扫频结果上报 / 故障可见性 / ADC 偷看恢复
- **状态**：已修复，待硬件在环验证

### 问题描述

以 A—B—C 已建链，C 受命扫描尚未建链的 D 为例：

1. B 向下转发 CONTROL_SCAN，并抑制自身 ADC 偷看；
2. C 扫描 D，D 不存在或始终无回应；
3. C 从未学到 D 的地址，`has_downstream()` 为 false；
4. C 回到 LINKED 后，失败告警分支要求 `has_downstream()`；
5. 因而必然跳过失败上报；
6. B 收不到结果帧，只能等 30 分钟兜底恢复 ADC 偷看。

### 代码证据

- [app_link.c:920-929](../02_MCU_Code/APP/app_link/app_link.c#L920-L929)：失败上报以下级地址已知为前提；
- [app_frame_handler.c:441-449](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L441-L449)：转发 SCAN 后立即抑制偷看；
- [app_link.c:127-136](../02_MCU_Code/APP/app_link/app_link.c#L127-L136)：结果帧丢失时兜底为 30 分钟；
- [bsw_proto.h:236-241](../02_MCU_Code/BSW/bsw_proto/bsw_proto.h#L236-L241)：当前复用 LINK_FAIL/LINK_RESTORE，没有独立扫频结果帧类型。

### 影响

- 上位机不能得到本次扩展扫描的失败通知；
- 上游节点的 ADC 偷看被无意义抑制 30 分钟；
- 这不是“结果帧空口丢失”，而是当前分支保证不会生成结果帧。

### 修复方向

- 扫频事务结果不应依赖新下级地址已经学习成功；
- 结果载荷需要能表达 UNKNOWN/未建立的下级；
- 如恢复独立扫频成功/失败帧，应同步更新协议表、上位机显示和中继恢复偷看逻辑；
- 结果帧本身丢失仍需保留有限兜底，但不能用兜底代替正常失败上报。

### 验收标准

- 扫描不存在的新下级时，上位机能在有限业务超时内收到失败；
- 沿途中继收到结果后立即恢复偷看；
- 结果帧人为丢失时，兜底仍能恢复，但不需等待正常场景也走兜底。

### 修复与复核记录：已完成代码修改

1. 继续复用 `PROTO_ALARM_LINK_FAIL`，不新增线缆帧类型。扫描执行者仍向直接上级逐跳发送，载荷保持 `[扫描节点][下级]`；新下级从未学习成功时第二字节使用已有 `BSW_NODE_ADDR_UNKNOWN=0xFF`，已知下级失败仍填写真实地址。
2. `app_link_enter()` 删除失败上报对 `has_downstream()` 的依赖，并检查告警暂存结果。`_abandon_scan()` 在通知 LINKED 前清理本轮已作废旧 pending，避免单槽 BUSY 再次吞掉结果帧。
3. 沿途中继收到 LINK_FAIL/LINK_RESTORE 仍立即恢复 ADC 偷看；但 `downstream=0xFF` 时不再把 `[node,0xFF]` 学习为普通故障缓存，真实节点失败的缓存和 RESTORE 清缓存语义不变。
4. 固件串口文本保持原格式，避免破坏既有解析。Qt 对 `linkNodeB==0xFF` 显示“扫频未发现或未能建立新下级”，不再把 255 映射为井下底节，也不把扫描执行者误标为物理断链；心跳凭据结算路径同步增加 UNKNOWN 特判，不清除在途心跳。

结果帧仍是 fire-and-forget，暂存/发送/空口失败时不增加无限重传，30 分钟偷看恢复兜底保留。本项不新增扫描事务号，也不宣称解决迟到结果与新一代扫描的代际区分。

独立只读复核覆盖 UNKNOWN/已知下级、旧 pending、逐跳 SRC/DST 与选频、故障缓存、成功路径及 Qt 前置结算，结论 PASS。Keil 全量构建为 0 Error(s)、0 Warning(s)，Qt CMake 构建成功。仍需按 A—B—C 扫描不存在 D 的真实链路验证逐跳告警、偷看恢复和上位机显示后完成最终销项。

---

## AUD-011：Flash 配置记录没有原子提交机制

- **级别**：P2
- **类别**：Flash 持久化 / 掉电一致性 / 故障恢复
- **状态**：已修复，待硬件在环验证

### 问题描述

16 字节配置被拆成两个 DOUBLEWORD 写入：

- data0：magic + uplink_f0 + uplink_f1；
- data1：下行频点 + 版本 + 邻居地址 + 本机地址。

如果 data0 写入成功、data1 写入失败，或两次写入之间掉电：

- magic 已存在；
- 上行频点可能通过校验；
- data1 仍为擦除态；
- 擦除态版本 `0xFF` 满足当前 `>= FREQ_UNIT_VERSION` 判断；
- 没有整记录 CRC、最后提交字或冗余副本阻止加载。

### 代码证据

- [bsw_freq_storage.c:242-280](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L242-L280)：擦除后分两次写，第二次失败只返回；
- [bsw_freq_storage.c:312-380](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L312-L380)：加载只按 magic、版本和各字段合理性分别处理；
- [stm32l4xx_it.c:41-60](../02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_it.c#L41-L60)：配置页 ECC 错误允许清标志返回，更要求上层能可靠拒收不完整记录。

### 影响

- 旧完整配置在擦除后已经丢失；
- 新记录可能被部分采信，而不是整条回退；
- 可能恢复上行新频点但地址/下行配置无效；
- 不保证重启后得到“完整旧配置”或“完整新配置”中的任意一种。

### 修复方向

可选方案：

- magic/commit 最后写，加载先验证提交标记和整记录 CRC；
- 双记录 A/B + 序号 + CRC，读取最新完整记录；
- 任何擦写失败均保留可识别的无效状态，并提供旧记录回滚。

### 验收标准

在擦除后、data0 后、data1 中、提交标记前分别模拟掉电：

- 加载只能得到完整旧记录、完整新记录或明确无配置；
- 不得接受半条记录；
- 配置页 ECC 错误不能造成 boot loop，也不能被当成有效提交。

### 修复与复核记录：已完成代码修改

采用单页 V5 32 字节记录，不在本轮扩展双页 A/B：

1. 前 24 字节包含 V5 magic、频点、版本、地址、记录长度和 CRC-16/CCITT-FALSE；后 8 字节为独立 `commit_tag`。结构大小和 commit 偏移均有编译期断言。
2. 保存时先擦除并写前 24 字节，读回逐字节比较且确认 commit 区仍为擦除态，再最后写 commit；提交后再次加载并逐字节核对完整 32 字节。unlock、erase、payload、commit、verify 任一失败均上锁并返回错误。
3. `load_all()` 与 `load_local_addr()` 共用同一整记录加载函数，只有 magic、版本、长度、commit 和 CRC 全部通过才恢复业务字段；不再从损坏记录中抢救部分频点或本机地址。Flash 内容先复制到 RAM 再校验，配置页 ECC 返回的垃圾数据不能作为有效提交。
4. 旧 16 字节格式没有 CRC/commit，无法追溯证明是否完整，因此严格拒绝直接采信，升级后需重新扫频/配置。单页方案在擦除尚未开始时旧记录仍可用；擦除开始后的写失败/掉电按“明确无配置”恢复，不承诺旧记录回滚。若未来要求任何阶段都保留旧配置，需另做双页 A/B，而不是同页双槽。

独立只读复核覆盖 CRC 布局、DOUBLEWORD 写入顺序、各掉电阶段、锁配对、首次本机地址配置和 ECC/NMI，结论 PASS。Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需逐阶段断电和擦写故障注入验证最终销项。

---

## AUD-012：持久化失败返回被业务层忽略

- **级别**：P2
- **类别**：错误处理 / Flash / 状态可观测性
- **状态**：已修复，待硬件在环验证

### 问题描述

`app_msg_freq_persist()` 明确返回 `save_all()` 的结果，但三个业务调用点均使用 `(void)` 丢弃返回值。底层虽然打印错误，业务仍继续按内存配置建链或运行，没有：

- 持久化失败标志；
- 有界重试；
- 延迟处理；
- 对上位机的降级状态；
- 防止重启后配置丢失的进一步动作。

### 代码证据

- [app_msg_freq.c:196-264](../02_MCU_Code/APP/app_msg_freq/app_msg_freq.c#L196-L264)：返回底层保存结果；
- [app_frame_handler.c:1030-1036](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L1030-L1036)：忽略返回；
- [app_node_fsm.c:473-498](../02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L473-L498)：两个调用点均忽略返回；
- 对比 [app_remote_cmd.c:228-233](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L228-L233)：串口 `id` 路径能够检查保存失败。

### 影响

当前运行可暂时继续使用 RAM 配置，但掉电后配置可能丢失；系统无法从业务状态区分“已持久化”和“仅内存有效”。

### 修复方向

- 明确建链成功是否要求持久化成功；
- 若允许降级运行，应设置可观测的 `persist_pending/error` 状态并做有界重试；
- 日志必须限频，不能每次任务周期重复打印；
- 与 AUD-004、AUD-011 一起设计提交和失败语义。

### 验收标准

强制擦除、data0、data1 写失败：

- 返回值被上层接收并进入确定分支；
- 状态可查询或有明确告警；
- 重试有次数/时间上限；
- 不出现空壳错误或无限重试。

### 修复与复核记录：已完成代码修改

1. `app_msg_freq` 新增 IDLE、SAVED、RETRY_PENDING、ERROR 状态，以及尝试次数和最后错误查询接口。三个业务调用点全部检查 `app_msg_freq_persist(now_tick)` 返回值并记录一次性上下文日志，不再丢弃结果。
2. 保持 AUD-004 顺序：监听方仍在本地 FREQ_PAIR 发完后才持久化再进 LINKED；扫频方和 LINKED 刷新路径即使 Flash 失败也继续 RAM 建链，避免存储故障造成两侧状态分裂。
3. 每代配置首次同步尝试一次，失败后仅在 NODE_LINKED 的 DEMOD 安全窗口后台重试，最多再试 2 次，即总计至多 3 次擦写；重试间隔 1 秒，总窗口 10 秒。次数耗尽或一直无安全窗口而超时后锁存 ERROR/RAM_ONLY，新的显式持久化请求才开启新的一代。
4. 后台尝试要求双协议通道均为 `PROTO_RX_IDLE`，随后停止接收、执行至多一次 Flash 尝试并重启双通道解调；不在 10ms Fsm 周期中循环擦写，也不使用阻塞延时。日志只在失败、恢复、耗尽或超时状态沿输出，无周期刷屏。无完整配置可写时按 SKIPPED/IDLE 处理，不伪装成已保存，也不触发重试。

独立只读复核覆盖三个调用点、重试次数与 tick 回绕、10 秒无窗口超时、新请求重置、接收恢复和日志限频，结论 PASS。Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需注入首次失败、第 2/3 次恢复、持续失败、RX 长期占用及串口改地址并发后完成最终销项。

---

## AUD-013：INA226 连续突发读假设错误

- **级别**：P2
- **类别**：I2C 驱动 / 传感器数据正确性
- **状态**：已修复，待硬件在环验证

### 问题描述

代码从寄存器 `0x02` 发起一次 6 字节 `HAL_I2C_Mem_Read()`，并把数据依次解释为：

```text
raw[0:1] = Bus Voltage
raw[2:3] = Power
raw[4:5] = Current
```

INA226 使用寄存器指针访问，不具有这里假设的 `0x02→0x03→0x04` 自动递增多寄存器突发读语义。前两个 BusV 字节仍可有效，后四字节不能作为 Power 和 Current 的合法来源。

### 代码证据

- [bsw_ina226.c:118-176](../02_MCU_Code/BSW/bsw_ina226/bsw_ina226.c#L118-L176)：一次读 6 字节并拆分；
- [mcal_i2c.c:189-202](../02_MCU_Code/MCAL/mcal_i2c/mcal_i2c.c#L189-L202)：底层直接执行一次 Mem Read，没有拆成独立寄存器读取；
- [app_sensor.c:129-138](../02_MCU_Code/APP/app_sensor/app_sensor.c#L129-L138)：当前电量百分比只使用 BusV；
- [app_frame_handler.c:656-686](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L656-L686)：无线电池查询只上报 batt_pct。

### 影响

- `current_ma` 和 `power_mw` 数据错误；
- I2C 事务返回成功，不会因此进入错误计数和恢复；
- 当前 batt_pct 由 BusV 计算，不受该项直接污染，不能误报为“电量百分比也因此必错”。

### 修复方向

分别对 BusV、Power、Current 执行独立的寄存器读，或严格按数据手册确认可用的事务序列。保持每次读取失败计数和 ERR→OK 重配置逻辑。

### 验收标准

- 与已知分流电阻、负载电流和功率参考表对比；
- 三个寄存器值分别与独立读取一致；
- 总线故障时仍能进入 ERR，恢复时仍重写 CAL/Config。

### 修复与复核记录：已完成代码修改

`bsw_ina226_read()` 删除从 `0x02` 一次读取 6 字节的错误假设，新增独立 16 位寄存器读取原语，分别对 BusV `0x02`、Power `0x03`、Current `0x04` 执行三次两字节事务。Current 先按原始 16 位保留位型，再按二进制补码解释符号，电压、电流、功率换算公式不变。

任一寄存器读取失败都会终止本轮，失败计数每轮最多增加一次；只有三个值全部读取成功才更新缓存和 `batt_valid`。连续失败进入 ERR、ERR 探测成功后重写 CAL/Config、恢复沿本帧作废下帧再取新配置数据的语义均保持不变。驱动和接口注释同步删除“寄存器指针自动递增/突发读”的错误描述。

独立只读复核覆盖三个读取位置分别失败、部分成功不发布、负电流、ERR 恢复和电量百分比路径，结论 PASS。Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需总线分析仪确认三次独立事务，并用参考负载和独立寄存器读数完成 HIL 销项。

---

## AUD-014：传感器快照缺少跨任务一致性

- **级别**：P2
- **类别**：任务并发 / 传感器快照 / 数据有效性
- **状态**：已修复，待硬件在环验证

### 问题描述

Sensor 任务分多次写入 `s_data` 的时间戳、温压、电池和 valid 标志；Fsm 任务处理查询时直接执行 `*out = s_data`。没有互斥、序列号或临界区保护聚合快照。

此外，新一轮采样开始时更新 `last_update`、气压和电池，但 DS18B20 转换期间没有先清旧 `temp_valid`。在至少 750ms 的转换窗口内，查询可能得到“新时间戳/新气压 + 旧温度且 temp_valid=1”的混合结果。

### 代码证据

- [app_sensor.c:90-148](../02_MCU_Code/APP/app_sensor/app_sensor.c#L90-L148)：多阶段写入及温度等待；
- [app_sensor.c:155-161](../02_MCU_Code/APP/app_sensor/app_sensor.c#L155-L161)：直接整结构复制；
- [app_task.c:51-59](../02_MCU_Code/APP/app_task/app_task.c#L51-L59)：Sensor 写任务；
- [app_task.c:78-97](../02_MCU_Code/APP/app_task/app_task.c#L78-L97)：Fsm 消费任务；
- [app_sensor.h:63-83](../02_MCU_Code/APP/app_sensor/app_sensor.h#L63-L83)：接口契约声称 valid 对应本次 last_update。

### 影响

主要风险是聚合字段跨轮次混用，不是必然发生单个对齐字段的半写撕裂。无线回复可能上报新旧混合数据，且时间戳不能准确代表所有字段。

### 修复方向

- 在新一轮采样开始时使本轮温度 valid 失效；
- 使用短临界区发布完整快照，或双缓冲/序列号一致性读；
- 不应在整个 I2C/1-Wire 操作期间持锁，只保护最终发布和读取拷贝。

### 验收标准

在采样更新各阶段高频并发查询：

- 任一快照的字段和 valid 均来自定义明确的一代数据；
- 转换中的温度不得被标为本轮有效；
- 不引入长时间关中断或 Sensor/Fsm 互相阻塞。

### 修复与复核记录：已完成代码修改

1. 新增 Sensor 任务私有的 `s_work` 工作副本，时间戳、温压、电池和全部 valid 均只写入工作副本；`s_data` 仅保存已发布完整快照。
2. 每代开始先清 `temp_valid/press_valid/batt_valid`，避免 DS18B20 转换期残留上一代有效位。转换期间外部继续读取上一完整代际；本代温度完成或触发失败后，才在 `finalize_frame()` 中通过短临界区一次性发布新快照。
3. `app_sensor_get_data()` 在短临界区内整结构复制，`app_sensor_get_str()` 也先取得本地一致快照再格式化，不再逐字段直接读取发布区。临界区只覆盖结构赋值，不覆盖 I2C、1-Wire、750ms 转换等待或 snprintf。
4. 任一字段失败仍只清对应 valid，字段值保留供诊断；三者全失败 5 秒快重试、任一有效 5 分钟周期的既定策略不变，头文件快重试注释已同步。

独立只读复核覆盖启动首帧、转换中查询、部分失败、整帧发布、读取复制和格式化路径，结论 PASS。Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需 Sensor/Fsm 高频并发查询和临界区实测后完成最终销项。

---

## AUD-015：非法目标参数被默认为直接下级

- **级别**：P2
- **类别**：串口命令 / 参数校验 / 非预期控制
- **状态**：已修复，待硬件在环验证

### 问题描述

`_parse_target_arg()` 对“无参数”和“解析失败”统一返回 `BSW_NODE_ADDR_UNKNOWN`。上层又把 UNKNOWN 替换成直接下级地址，因此以下输入不会报错：

```text
s abc
s 50
s 1x
```

它们会按默认直接下级生成一条合法 SCAN 命令。

### 代码证据

- [app_remote_cmd.c:143-174](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L143-L174)：无参数和解析失败使用同一哨兵；
- [app_remote_cmd.c:72-98](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L72-L98)：查询将 UNKNOWN 替换为直接下级；
- [app_remote_cmd.c:110-136](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L110-L136)：控制命令同样处理；
- [app_remote_cmd.c:390-399](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L390-L399)：SCAN 直接使用该结果。

### 影响

手工输入错误或串口数据异常会触发非预期查询；SCAN 更可能让错误节点重建链路、占用总线并中断正常通信。

### 修复方向

解析接口需要区分：

- 合法省略参数；
- 合法目标地址；
- 非法参数。

非法参数必须在串口层直接拒绝，不能转换成合法默认目标。

### 验收标准

- 空参数仍按设计使用默认目标；
- `abc/50/1x/-1/999` 均明确报错且不组帧；
- `0..49` 的合法目标不被误拒，其中本机目标行为与 AUD-001 统一。

### 修复与复核记录：已完成代码修改

`_parse_target_arg()` 改为 `bool + 输出参数`：返回 true 仅表示合法地址或合法省略，省略时输出 UNKNOWN；任何非数字、越界、尾随垃圾或负数均返回 false，不再把解析失败编码成合法默认目标。目标输出变量在所有调用点均先初始化。

t/b/f 查询统一经 `_send_query_arg()` 在组帧前检查解析结果；SCAN 在地址分流前拒绝非法输入；depth 同步改用新接口并继续限定 1..49。合法空查询仍使用直接下级默认目标，`s` 和 `s <本机地址>` 仍走 AUD-001 本机扫频，远程 SCAN 仍仅井上可发，0..49 的合法地址及角色门禁不变。

独立只读复核覆盖全部新签名调用点、空参数、空白、越界、混合字符、长数字、本机/远程扫频和 depth，结论 PASS。Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需串口遍历合法地址并确认所有非法示例均零组帧后完成最终销项。

---

## AUD-016：非 ECC 的 NMI 分支仍无出口

- **级别**：P2
- **类别**：异常处理 / 启动可靠性
- **状态**：已修复，待硬件在环验证

### 问题描述

NMI 中 Flash ECCD 的分类处理已经存在，但 ECCD 未置位时仍执行：

```c
while (1) { }
```

当前设计认为其他 NMI 源未启用，因此正常路径不会进入；但这是一条没有出口的异常兜底。若它在 IWDG 启动前被触发，系统会永久挂死，连看门狗复位也没有。

### 代码证据

- [stm32l4xx_it.c:29-64](../02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_it.c#L29-L64)：ECCD 分类正确，但末尾保留死循环；
- [app_main.c:88-94](../02_MCU_Code/APP/app_main/app_main.c#L88-L94)：IWDG 到初始化末尾才启动。

### 修复方向

- 非预期 NMI 统一进入 `NVIC_SystemReset()`；
- 不在 NMI 上下文增加阻塞日志或复杂外设操作；
- 保留配置页 ECCD 清标志返回和其他地址复位的现有分类。

### 验收标准

- 配置页 ECCD 不 boot loop；
- 代码区/系统 Flash ECCD 复位；
- 无 ECCD 的异常 NMI 也有确定复位出口；
- 全工程 fault handler 不再存在无看门狗覆盖的永久死循环。

### 修复与复核记录：已完成代码修改

`NMI_Handler()` 的非 ECCD 分支已由 `while (1)` 改为 `NVIC_SystemReset()`，不再依赖 IWDG 是否已启动，也不在异常上下文增加日志或外设操作。配置页 ECCD 清标志返回、代码区/系统 Flash ECCD 复位，以及 HardFault/MemManage/BusFault/UsageFault 直接复位的既有分类均保持不变。

独立只读复核确认异常出口和配置页 V5 完整性校验衔接无回归，Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需分别注入配置页 ECCD、代码区 ECCD 和非 ECCD NMI 后完成最终销项。

---

## AUD-017：UART 无限超时可能卡住启动或任务

- **级别**：P2
- **类别**：UART / 实时性 / 启动失败出口
- **状态**：已修复，待硬件在环验证

### 问题描述

UART 轮询发送使用 `HAL_MAX_DELAY`。若硬件异常导致 TXE/TC 永远不置位，该循环没有有限超时。

启动阶段在 IWDG 初始化之前已经存在日志输出，因此该异常可能永久卡住启动。运行期若普通任务长期忙等，还可能饿死 idle 并影响其他任务的实时性；栈溢出钩子也使用同一底层轮询 UART，但此时至少有 IWDG 作为最后兜底。

### 代码证据

- [mcal_uart.c:106-127](../02_MCU_Code/MCAL/mcal_uart/mcal_uart.c#L106-L127)：putc/write 均为 HAL_MAX_DELAY；
- [app_main.c:81-94](../02_MCU_Code/APP/app_main/app_main.c#L81-L94)：开狗前有启动日志；
- [bsw_log.c:58-91](../02_MCU_Code/BSW/bsw_log/bsw_log.c#L58-L91)：日志最终进入该 UART 写入；
- [freertos.c:63-76](../02_MCU_Code/Keil_Project/Core/Src/freertos.c#L63-L76)：栈溢出钩子也使用轮询串口，然后复位。

### 修复方向

- 为 UART 发送定义有限超时并传播失败；
- 启动期关键日志不能成为无看门狗覆盖的永久阻塞点；
- 运行期 Fsm 路径的日志还需考虑对 bit 时序的影响；
- fatal 路径应“尽力输出，随后必须复位”，日志失败不得阻断复位。

### 验收标准

- 强制 UART 状态永不就绪时，启动和运行均有有限出口；
- fatal 路径最终一定执行复位；
- 正常日志仍保持跨任务互斥和限频策略。

### 修复与复核记录：已完成代码修改

1. `mcal_uart_putc/puts/write` 统一返回 `mcal_uart_ret_t`，参数错误、发送失败和超时不再静默。普通 `mcal_uart_write()` 使用 20ms HAL 超时，115200bps 下可覆盖 128 字节约 11.2ms 的正常发送。
2. `putc/puts` 改用对 USART TXE/TC 的递减式有界寄存器轮询，不依赖 `HAL_GetTick()`。这是必要的：独立复核发现栈溢出钩子会先 `taskDISABLE_INTERRUPTS()`，若仍使用 HAL 超时，TXE/TC 卡死时 tick 停止，20ms 永远到不了。修正后 fatal 三次尽力输出均有界返回，随后必定执行 `NVIC_SystemReset()`。
3. `bsw_log` 在发送失败/超时时丢弃本条日志，但始终释放互斥并返回业务；Timer 和 FreeRTOS fatal 调用显式忽略发送结果，继续既有 `Error_Handler()` 或系统复位，不让诊断旁路阻断故障出口。

最终独立只读复核覆盖启动 tick、普通任务、关中断 fatal、HAL_BUSY/TIMEOUT、互斥释放和全部 UART 调用点，结论 PASS。Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需强制 TXE/TC 永不置位，分别验证启动、普通日志和栈溢出路径后完成最终销项。

---

## AUD-018：ASK 发完 deadline 的 0 哨兵与 tick 回绕冲突

- **级别**：P3
- **类别**：tick 回绕 / 状态哨兵 / 握手边界
- **状态**：已修复，待硬件在环验证

### 问题描述

`tx_done_deadline == 0` 同时表示“ASK 尚未发送”。若在：

```text
now_tick = 2^32 - 13000 = 0xFFFFCD38
```

调用 `_send_ask_freq_pair()`，计算出的 deadline 恰好为 0。下一节拍会把它再次解释为尚未发送：

1. 再次暂存一份 ASK；
2. 因调制器忙，`try_start()` 失败，重复 pending 保留；
3. 第一份 ASK 实际发完后，`tx_done` 因重复 pending 仍不成立；
4. 只能等待新的 13 秒兜底并 flush，再启动接收。

### 代码证据

- [app_scan.c:337-355](../02_MCU_Code/APP/app_scan/app_scan.c#L337-L355)：直接保存可能为 0 的 deadline；
- [app_scan.c:442-489](../02_MCU_Code/APP/app_scan/app_scan.c#L442-L489)：0 同时作为未发送状态；
- [app_msg_send.c:243-285](../02_MCU_Code/APP/app_msg_send/app_msg_send.c#L243-L285)：握手 ack 为覆盖式暂存。

### 影响

在特定 tick 上，正常握手会人为延迟启动接收，可能错过对端 FREQ_PAIR，并进一步进入 AUD-003 的异常路径。

### 修复方向

使用独立布尔状态表示“是否已启动 ASK”，不要用时间值本身兼任状态标志。时间比较继续采用有符号差值处理回绕。

### 验收标准

- 在 `0xFFFFCD38` 及其前后各一个 tick 注入发送；
- 只暂存/发送一次 ASK；
- 发完后立即进入接收，不多等一个兜底周期；
- 其他 0 哨兵 deadline 也应做同类检查。

### 修复与复核记录：已完成代码修改

`app_scan` 新增独立 `ask_tx_started` 子阶段标志：进入新等待/发送会话时清零，`_send_ask_freq_pair()` 执行一次暂存/启动尝试后无论成败均置位。`_run_send_ask_freq_pair()` 不再通过 `tx_done_deadline==0` 判断是否尚未发送，因此 deadline 在 `now=0xFFFFCD38` 恰好回绕为 0 时也不会重复暂存 ASK。

正常发完仍以“调制器 IDLE 且无 pending”为准并立即启动接收；暂存失败、`try_start()` 失败和调制器忙不会误报发完，13 秒兜底仍执行 stop+flush 后开 RX。全 APP 其他 deadline 已同步检查，剩余 0 值清零不再兼任运行状态，均由独立阶段或 armed 标志门控。

独立只读复核覆盖 `0xFFFFCD37/38/39`、deadline 前/到期/跨回绕、失败收敛和新会话复位，结论 PASS。Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需 tick 注入和双节点空口验证后完成最终销项。

---

## AUD-019：非法本机地址仍可能发送 1010

- **级别**：P3
- **类别**：地址异常 / 握手仲裁 / 总线干扰
- **状态**：已修复，待硬件在环验证

### 问题描述

`bsw_node_id_init()` 对非法地址记录“node will never reply”，`get_reply_delay_ms()` 也返回无效时隙。但监听方没有把该哨兵当成禁止回应，而是替换为最大观察时间，随后仍可进入 `_enter_reply_1010()`。

### 代码证据

- [bsw_node_id.c:13-39](../02_MCU_Code/BSW/bsw_node_id/bsw_node_id.c#L13-L39)：非法地址与无效时隙语义；
- [app_scan_listen.c:519-542](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L519-L542)：无效时隙被替换为最大等待，随后照常发 1010。

### 影响

未配置或地址损坏的节点会在总线上发出 1010，可能抢占合法节点应答；后续还会因 SRC 非法而进入更多失败/重试路径。

### 修复方向

- SCAN_LISTEN 在进入握手或发送 1010 前检查本机地址合法性；
- 无效地址只监听/记录诊断，不得发射任何波形；
- 状态应有明确提示，避免看似在工作但实际上无法建链。

### 验收标准

- hard_id 为 50、0x7F、0xFF 等非法值时，PA/DAC 不因监听握手而启动；
- 合法地址节点应答不受干扰；
- 非法配置可通过日志或查询明确识别。

### 修复与复核记录：已完成代码修改

1. `bsw_node_id` 新增 `bsw_node_id_is_valid()`，只有 0..49 为合法本机单播地址；0 仍是合法井上地址，不被误判。
2. `_run_sweep()` 在决选成功、写入上行频对和进入握手之前增加地址门禁。非法地址只清本轮结果并继续监听，不进入 QUIET_OBSERVE/1010/FREQ_PAIR；首次触发记录一条 `[LISTEN] invalid local address`，避免每轮扫频刷屏，启动日志仍保留原始 hard_id。
3. `_enter_reply_1010()` 在关 ADC、装频点和开 PA 之前增加第二道硬门禁，覆盖未来可能新增的调用旁路；非法时走统一复位监听路径，PA/DAC 不会启动。

独立只读复核覆盖 50、0x7F、0xFF、合法 0/1/49、首发、重发和反复复位，结论 PASS。Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需非法地址实测 PA/DAC 静默和合法节点应答回归后完成最终销项。

---

## AUD-020：id 0 的公开接口与存储实现不一致

- **级别**：P3
- **类别**：地址配置 / Flash / 命令帮助
- **状态**：已修复，待硬件在环验证

### 问题描述

串口帮助声明 `id=<0..49>`，解析器也允许数值 0 进入保存函数；但存储层明确拒绝地址 0，加载时同样将 0 判为无效。

因此不能通过该公开命令把节点配置为井上。当前只能依赖编译期默认地址或其他方式形成井上角色。

### 代码证据

- [app_remote_cmd.c:178-236](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L178-L236)：解析允许 0，但部分错误提示又写 1..49；
- [app_remote_cmd.c:467-469](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L467-L469)：帮助写 0..49；
- [bsw_freq_storage.c:182-190](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L182-L190)：加载拒绝 0；
- [bsw_freq_storage.c:398-407](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L398-L407)：保存拒绝 0；
- [app_main.c:62-74](../02_MCU_Code/APP/app_main/app_main.c#L62-L74)：加载失败回退编译期默认地址。

### 修复方向

需要明确产品配置策略：

- 若井上允许现场配置，则存储和加载应支持 0，并完善角色切换后的拓扑失效处理；
- 若井上只允许专用固件/编译期配置，则串口帮助、参数范围和设计文档统一改成 1..49，并明确说明。

### 验收标准

- 命令帮助、解析器、存储实现和现场配置流程一致；
- 不再出现解析成功但保存必然失败的合法帮助输入；
- 地址变化后的旧拓扑处理见 RISK-007。

### 修复与复核记录：已完成代码修改

采用“地址 0 为井上专用配置，不通过串口开放现场角色切换”的策略，与 `app_remote_cmd.h` 和 Flash 存储现有 1..49 限制保持一致。`_parse_set_id()` 现在明确拒绝 `id 0`，所有范围提示统一为 1..49；1 和 49 仍保存成功并提示重启生效，空参数、负数、越界和垃圾输入均在任何 Flash 操作前拒绝。查询/控制目标地址 0 不受影响，仍按协议作为合法井上地址使用。

该方案不引入运行中角色切换，也不扩大 RISK-007；地址变化仍只在重启后生效，旧邻居和频对处理继续由 RISK-007 单独评估。

独立只读复核确认帮助、解析、存储和启动回退语义一致，Keil 全量构建为 0 Error(s)、0 Warning(s)。仍需串口验证 `id 0/1/49` 及非法输入零写盘后完成最终销项。

**编号说明**：当前“已确认问题详细记录”编号到 AUD-020 为止，没有 AUD-021 条目；下一节直接从 RISK-001 开始。

---

# 5. 条件性风险与后续验证项

## RISK-001：bit 缓冲只累计不回收，但不能误报为正常周期性丢帧

### 已确认机制

`drain_bits()` 只增加 `consumed_bits`，不压缩 `bit_buf`，也不从 `bit_count` 扣除已消费部分。连续累积到 256 bit 后会 overflow 并复位协议通道。

证据：[bsw_bfsk_demod.c:318-330](../02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L318-L330)、[bsw_bfsk_demod.c:471-519](../02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L471-L519)。

### 必须保留的反证

- 正常最大线缆帧为 28 字节，即 224 bit，小于 256；
- 完整本机帧收齐后会停解调，处理结束后重新 start，清空计数；
- CRC 等 PROTO_RX_ERROR 也会重启。

因此，**“正常业务帧在长期 LINKED 中每 256 bit 必然周期性丢失”属于误报，不应按该描述修复。**

### 真正需要验证的场景

非本机 DST、非法 SRC、未知 TYPE 等帧会被协议层静默过滤，不一定触发上层重启。若总线上长期连续存在这些流量或噪声，bit_count 仍可能累计，在本机帧途中产生 overflow。

建议验证连续他机流量、噪声后接合法帧，以及是否需要“全部消费后归零”或环形缓冲。

---

## RISK-002：首次有效载波的最小稳定时间判据实际失效

当 `window_current_freq == FREQ_UNKNOWN` 时，只设置频率和 stable_count，不把 `window_start_tick` 重锚到当前时刻。外层已满足 `window_elapsed >= bit_period_ms`，内层的 `>=125ms` 因而恒真；`window_stable_count` 也没有参与输出条件。

证据：[bsw_bfsk_demod.c:250-310](../02_MCU_Code/BSW/bsw_bfsk_demod/bsw_bfsk_demod.c#L250-L310)。

这意味着新起测后单个完整周期就可能产生 bit。对持续合法载波不一定多产生一个业务 bit，但会削弱噪声和干扰恢复时的稳定性判据。需用单周期毛刺、起测边沿和帧中恢复测试确定实际影响。

---

## RISK-003：Goertzel 在 UINT32 处提前饱和

`_goertzel_power()` 返回类型虽然是 uint64_t，但内部先将 power 钳到 UINT32_MAX。对峰值幅度 A 的正弦，理论功率约为：

```text
|X|² = (N × A / 2)²
```

因此开始饱和的峰值大致为：

| 窗口 | 饱和起点 |
|---|---:|
| 400 点 | 约 327.68 ADC counts |
| 200 点 | 约 655.36 ADC counts |

证据：[bsw_freq_analyzer.c:91-105](../02_MCU_Code/BSW/bsw_freq_analyzer/bsw_freq_analyzer.c#L91-L105)、[app_sweep_ident.c:63-147](../02_MCU_Code/APP/app_sweep_ident/app_sweep_ident.c#L63-L147)。

多个强频点都饱和后，max-hold 幅度相同，严格 `<` 的决选会保留第一组等幅频对，可能退化为固定顺序。实际输入是否越过饱和点需要 HIL 测量，不能直接宣称现场必然选错。

---

## RISK-004：迟到旧响应可能解除新命令的在途锁

查询 Q1 超时后，井上解除 `ax_query_wait`；发起 Q2 后，如果 Q1 的迟到响应到达，当前井上路径只检查是不是非 ALIVE 的 RESPOND/ALARM，不核对消息类型或来源是否属于 Q2，就会解除 Q2 的锁。

证据：[app_link.c:522-533](../02_MCU_Code/APP/app_link/app_link.c#L522-L533)、[app_link.c:1134-1142](../02_MCU_Code/APP/app_link/app_link.c#L1134-L1142)。

该风险依赖“超时后仍存在迟到帧”。需要在无 SEQ 的既定协议约束下决定是否增加响应类型/来源匹配、代际标记或保守串行策略。

---

## RISK-005：CONTROL_SCAN 在途锁不覆盖整个扫频事务

CONTROL 的应答预算只覆盖命令逐跳传播，不包含后续扫频、最坏时隙、1010 和握手帧。锁到期后，上位机可以再次发起查询或 SCAN；LINKED LBT 持续忙最长约 2.6 秒后还会强制发送，可能插入正在进行的扫频事务。

证据：[app_link.c:802-850](../02_MCU_Code/APP/app_link/app_link.c#L802-L850)、[app_scan.h:47-145](../02_MCU_Code/APP/app_scan/app_scan.h#L47-L145)。

需要明确扫频期间的上位机命令门禁，以及扫频结果帧与解锁之间的关联。

---

## RISK-006：Fsm 阻塞达到 400ms 时，一个物理 bit 可能延长到至少 600ms

发送状态在 `elapsed >= 2×bit_period` 时先将 `bit_start_ms` 重锚为 now，随后因为新的 elapsed 为 0，再等待一个完整 bit 周期才推进。

若当前 bit 已发送至少 400ms，则总持续时间至少 600ms。接收端在同一合法频率下可能输出多个 bit，而不只是“帧被拉长”。

证据：[bsw_bfsk_mod.c:271-315](../02_MCU_Code/BSW/bsw_bfsk_mod/bsw_bfsk_mod.c#L271-L315)。

正常 10ms 调度不会触发，但 UART 无限等待、Flash 操作或其他异常阻塞可能放大调度延迟。需要长时间压力测试和最大任务阻塞时间测量。

---

## RISK-007：修改本机地址会保留旧拓扑邻居和频对

`save_local_addr()` 原样保留上下级地址和频点。重启后以新地址确定角色，却恢复旧邻居和频点；没有校验：

```text
upstream < new_local < downstream
```

证据：[bsw_freq_storage.c:410-423](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L410-L423)、[app_msg_freq.c:130-191](../02_MCU_Code/APP/app_msg_freq/app_msg_freq.c#L130-L191)。

现场改地址后可能形成错误路由、角色变化或持续假 LINKED。建议地址变化时作废旧邻居/频点，或强制完整重新建链。

---

## RISK-008：Flash 互斥量创建失败会无锁继续

初始化失败时只打印 WARN，随后 lock/unlock 退化为空操作。Cmd 的 `id` 写回和 Fsm 的频点 persist 可能重新出现读回—擦除—写回竞态。

证据：[bsw_freq_storage.c:195-224](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L195-L224)。

正常堆余量下未必触发，但属于明确失败分支。需要决定创建失败是启动致命错误，还是禁用所有 Flash 写入并保持只读降级，不能无锁继续擦写。

---

## RISK-009：ADC/DAC 停止失败和 DMA 故障缺少完整恢复

- `mcal_adc_stop_dma()` 忽略 `HAL_ADC_Stop_DMA()` 返回并强制清软件运行态；
- `mcal_dac_sine_stop()` 忽略 TIM/DAC 停止返回；
- `bsw_dac_wave_sleep()` 先清 `s_awake`，失败后软件状态也可能与硬件不一致；
- ADC/DAC DMA fault、overrun、underrun 没有完整恢复闭环。

证据：[mcal_adc.c:204-214](../02_MCU_Code/MCAL/mcal_adc/mcal_adc.c#L204-L214)、[mcal_dac.c:191-204](../02_MCU_Code/MCAL/mcal_dac/mcal_dac.c#L191-L204)、[bsw_dac_wave.c:98-113](../02_MCU_Code/BSW/bsw_dac_wave/bsw_dac_wave.c#L98-L113)。

正常硬件运行时不能由静态代码推出必然故障，建议通过 DMA fault、ADC overrun 和 DAC underrun 故障注入决定是否升级为确认缺陷。

---

# 6. 本轮已排除的误报与已核实正常项

为避免后续重复处理，以下结论已经回到当前代码核实：

1. **正常业务帧不会仅因 256 bit 缓冲而必然周期性丢失**，见 RISK-001 的反证条件；
2. `app_link _run_process()` 已接收并检查 dispatch 返回值，不是旧清单中的 `(void)` 忽略；
3. `app_link_enter()` 双侧/上行频点无效已有 WARN、井上周期提示及中继/井下回落逻辑，不再重复报为遗留缺陷；
4. 300ms 边沿长间隙复位已经存在，overflow 残留清理也已存在；AUD-006 指的是这些复位没有同步协议层，不是旧问题重复；
5. 扫频监听阶段每窗注入峰值，已不再吞同频第二次满窗峰值；决选失败后也会清空幅度表；
6. 普通协议帧已有 60ms 预热和冷却；AUD-008 仅针对扫频和 1010 直发路径；
7. 所有物理发送仍收敛在 Fsm 任务，主状态迁移仍集中在 `app_node_fsm`；
8. ADC DMA CNDTR 写位置推算、环形快照索引和 TIM1 PA8 双沿捕获配置未发现当前功能错误；
9. 当前 20~100Hz、10Hz 步进、400ms 扫频驻留与《扫频启动协议》当前参数一致，不将 10Hz 步进误报为缺陷；
10. HSI 16MHz PLL 到 80MHz、TIM6 1kHz ADC 触发、TIM1 200kHz 捕获和 DAC 频点合成参数静态核算一致；
11. IWDG 已在任务创建前启动，HardFault/MemManage/BusFault/UsageFault 和 Error_Handler 已有复位出口；AUD-016 只针对 NMI 非 ECC 分支；
12. 配置页 Bank2/Page255、地址 `0x080FF800` 和正常读回—写回复合操作的同锁保护已落实（**仅对 1MB VGT3 成立**；2026-12-30 换型 VET6=512KB 后该地址越界，2026-12-30 已迁移到 512KB 末页 0x0807F800，见 AUD-029/§13）；AUD-011/012 和 RISK-008 是原子提交、返回处理和创建失败降级问题；
13. DS18B20 非阻塞两相采集、BMP280 Pa 换算、BMP280/INA226 ERR→OK 重初始化逻辑已落实；
14. 当前 battery_pct 只使用 INA226 BusV，AUD-013 不应扩大为电量百分比必然错误。

---

# 7. 推荐修复批次

## 第一批：恢复基本功能闭环

本批代码修改已全部完成：AUD-001、AUD-002、AUD-004、AUD-006 均为“已修复，待 HIL”。AUD-003 为接受风险，AUD-005 保持 200ms 暂缓并等待目标板 DWT 实测。

当前无其他不依赖硬件实测的第一批遗留项，后续按第二批继续处理建链物理层和结果可见性问题；第一批最终销项仍依赖对应故障注入和硬件在环验收。

## 第二批：建链物理层和结果可见性

```text
AUD-008
AUD-009
AUD-010
RISK-001
RISK-002
RISK-003
```

需要结合主机仿真、示波器和 HIL 相位/幅度扫描。

## 第三批：持久化与平台失败分支

```text
AUD-007
AUD-011
AUD-012
AUD-016
AUD-017
RISK-008
RISK-009
```

重点覆盖任务创建失败、Flash 中途掉电、UART 挂死和 DMA 故障注入。

## 第四批：局部数据与配置边界

```text
AUD-013
AUD-014
AUD-015
AUD-018
AUD-019
AUD-020
RISK-004
RISK-005
RISK-006
RISK-007
```

---

# 8. 最小回归测试矩阵

| 类别 | 必测场景 | 对应编号 |
|---|---|---|
| 冷启动 | 井上、中继均空白 Flash，从串口发起首跳建链 | AUD-001 |
| 首跳自愈 | 井上—中继 1 配置失效后重新建链 | AUD-001 |
| 中继方向 | 深层查询与中继本机查询交替执行 | AUD-002 |
| 末帧接受风险 | 本地发完后定向丢 FREQ_PAIR，确认风险表现已记录且外部重扫可恢复 | AUD-003 |
| 握手本地失败 | 注入本地发送失败，确认 Flash 不提前提交；tx_done 后才落盘 | AUD-004 |
| 1010 相位 | 0~190ms 相位扫描，多组幅度比 | AUD-005 |
| 解调恢复 | 半帧各阶段插入 UNKNOWN、长间隙、噪声 | AUD-006/RISK-001/002 |
| ADC 首窗 | enable 后立即快照、纯 DC、零到 DC 阶跃 | AUD-009 |
| PA 时序 | 首频/首 bit 预热、末频/末 bit 冷却 | AUD-008 |
| 扫频失败 | 新下级不存在、地址未知、结果帧丢失 | AUD-010 |
| Flash 掉电 | 擦除后、data0 后、data1 中、提交前掉电 | AUD-011/012 |
| 任务失败 | Sensor/Cmd/Fsm 分别创建失败 | AUD-007 |
| 传感器 | 采样更新期间高频并发查询 | AUD-014 |
| 参数解析 | 空参数、合法边界、非数字、越界、尾随垃圾 | AUD-015 |
| tick 回绕 | 0xFFFFCD38 附近启动 ASK | AUD-018 |
| 地址异常 | 非法地址不得发 1010；改地址后的旧拓扑处理 | AUD-019/020/RISK-007 |
| 故障注入 | UART 不置位、Flash 锁创建失败、ADC/DAC DMA fault | AUD-016/017/RISK-008/009 |

---

# 9. 销项记录模板

后续每完成一项，建议在对应问题下追加以下信息，而不是删除原始问题描述：

```text
处理状态：
修复提交/日期：
实际修改文件：
根因确认：
修复方案：
静态复核结果：
构建结果：
主机仿真/单元测试：
HIL/实物测试：
回归覆盖：
遗留限制：
```

原始触发条件和代码证据应保留，以便后续判断修复是否真正覆盖根因，而不是只改变表面行为。

---

# 10. 2026-12-28 复审新增问题详细记录

> 本节行号对应当前工作区。每项都保留触发条件和反证，不能把“代码机制存在”扩大为“正常运行必然发生”。

## AUD-021：DS18B20（1-Wire）转换计时沿用任务入口旧时刻

- **级别**：P2
- **类别**：传感器时序 / 故障延迟 / 首帧数据正确性
- **状态**：已修复，待 HIL

> 以下证据为修复前代码形态，行号已随修复变化；修复后实现见文末“修复记录”。

> **总线澄清**：DS18B20 温度传感器本身走 **1-Wire**（PA2，`mcal_ow`），与 I2C 无关。本项所说的“I2C 延迟”指**同一轮采样中排在 DS18B20 之前的 BMP581（气压）和 INA226（电量）两个 I2C1 器件**（PB8/PB9）的读取耗时，不是温度传感器的通信总线。缺陷本质是计时锚点用了旧时间戳，I2C 只是前置耗时来源。

### 证据与触发链

1. Sensor 任务入口只取一次 `now`，[app_sensor.c:99-105](../02_MCU_Code/APP/app_sensor/app_sensor.c#L99-L105) 用它与 `s_temp_start` 比较是否满 750ms。
2. 新一轮先读 BMP581，再读 INA226，最后才调用 `bsw_ds18b20_trigger()`；但成功后仍执行 `s_temp_start = now`，见 [app_sensor.c:133-153](../02_MCU_Code/APP/app_sensor/app_sensor.c#L133-L153)。
3. 前置 BMP581/INA226 的每次 I2C 事务允许等待至 100ms，见 [mcal_i2c.c:14-17](../02_MCU_Code/MCAL/mcal_i2c/mcal_i2c.c#L14-L17)。

若入口为 `T0`，前置 BMP581/INA226 读取消耗 100ms，则 DS18B20 实际在约 `T0+100ms` 才开始转换，但计时起点仍写 `T0`。到 `T0+800ms` 读取时，实际转换时间只有约 700ms。

### 影响与反证

可能读到上一次转换结果；冷启动时可能是 DS18B20 上电默认值 +85℃。旧 scratchpad 仍可有合法 CRC，因此 CRC 不能识别这种“旧但合法”的数据。若该帧被认为有效，下一次正常慢采可在 5 分钟后。

正常快速 I2C 路径在 100ms 调度量化下通常能等待约 800ms，所以本项不是每次采样必然少等。修复应在 `trigger()` 成功后重新获取当前 tick，而不是继续使用函数入口时间。

### 修复记录（2026-12-28）

- `bsw_ds18b20_trigger()` 成功返回后，转换起点改用 `xTaskGetTickCount()` 实时重取，不再沿用任务入口 `now`，见 [app_sensor.c:150-158](../02_MCU_Code/APP/app_sensor/app_sensor.c#L150-L158)。
- `xTaskGetTickCount()` 与任务入口 `now` 同源同单位（ms，1000Hz），WAIT_TEMP 相 `(now - s_temp_start) < 750ms` 的相减基准保持一致；750ms 从真实转换起点算起，前置 BMP581/INA226 的 I2C 耗时不再被计入等待。
- 文件已含 `FreeRTOS.h`/`task.h`，无需新增 include；未采用精简版 `cmsis_os.h` 未声明的 `osKernelSysTick()`，避免隐式声明告警。

修复后即使前置 I2C 超时延迟上百 ms，DS18B20 实际转换等待仍 ≥750ms（100ms 调度量化下约 800ms），不会因计时锚点偏早读到上一次结果。当前 Keil 全量 Rebuild 为 0 Error / 0 Warning；前置 I2C 延迟下的转换等待仍需 HIL 注入总线超时验证。

---

## AUD-022：持续 DS18B20 读结果错误无法进入 ERR

- **级别**：P2
- **类别**：错误计数 / 离线诊断 / 状态机恢复
- **状态**：已修复，待 HIL

> 以下证据为修复前代码形态，行号已随修复变化；修复后实现见文末“修复记录”。

### 证据与触发链

- `on_error()` 需要连续 3 次错误才进入 ERR，见 [bsw_ds18b20.c:109-119](../02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c#L109-L119)。
- 每次转换启动成功都会先清 `s_consec_err` 并置 OK，见 [bsw_ds18b20.c:147-164](../02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c#L147-L164)。
- 随后的 `get_result()` 若持续 CRC、全零或读取失败，只能把计数重新加到 1，见 [bsw_ds18b20.c:167-185](../02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c#L167-L185)。

因此“presence/Convert T 成功，但 scratchpad 持续失败”的设备会反复执行 `清0 → 计1`，永远不会达到离线阈值。

### 影响与反证

`bsw_ds18b20_is_online()` 和诊断日志不能反映持续读失败。上层每轮仍会清 `temp_valid`，见 [app_sensor.c:109-116](../02_MCU_Code/APP/app_sensor/app_sensor.c#L109-L116)，所以本项**不是把坏温度直接发布为有效值**，而是离线统计和状态机契约失效。修复时应只在“启动＋读结果”完整成功后清计数，并保留完整成功一轮后的恢复语义。

### 修复记录（2026-12-28）

- `bsw_ds18b20_trigger()` 转换启动成功后不再清 `s_consec_err`、不再置 OK、不再打恢复日志，仅启动转换；ERR 态仍放行作恢复探测，见 [bsw_ds18b20.c:147-161](../02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c#L147-L161)。
- 错误计数清零与 ERR→OK 恢复统一移到 `bsw_ds18b20_get_result()` 完整读成功后，读成功沿才打印 `recovered: read OK`，见 [bsw_ds18b20.c:180-190](../02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c#L180-L190)。
- `get_result()` 门禁由“仅 OK 可读”放宽为“UNINIT 拒绝、OK/ERR 均可读”，使 ERR 态恢复探测能读到结果，见 [bsw_ds18b20.c:168-170](../02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.c#L168-L170)。
- 头文件 trigger/get_result 契约注释同步更新，见 [bsw_ds18b20.h:82-101](../02_MCU_Code/BSW/bsw_ds18b20/bsw_ds18b20.h#L82-L101)。

修复后持续读结果/CRC 失败可跨轮累计：第 3 次失败进入 ERR 并打印 offline；恢复只在完整读成功时确认，避免持续读失败期间误报“已恢复”。trigger 失败累计路径与上层 `temp_valid` 清零语义不变；`s_consec_err` 即便回绕也不改变 `s_state`（状态仅由 init/on_error/get_result 改写），无副作用。当前 Keil 全量 Rebuild 为 0 Error / 0 Warning；离线累计与 ERR→OK 恢复仍需 HIL 注入持续 CRC/读失败验证。

---

## AUD-023：`t/b/f 0` 没有可响应者

- **级别**：P2
- **类别**：串口命令 / 本机目标语义 / 在途锁
- **状态**：已修复，待 HIL

> **方向纠正（用户确认）**：井上节点与其他节点一样有自己的温压/电量/频点数据，目标0（井上自身）查询应当**本地处理并回显**——既不是拒绝命令，也不应往下转发。下方"拒绝目标0"仅为修复前的候选之一，最终采用本地回显方案，见文末"修复记录"。

### 证据与触发链

1. 参数解析接受 0，[app_remote_cmd.c:145-195](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L145-L195) 不区分本机目标。
2. `_send_query()` 始终把帧头发往直接下级，载荷目标保持 0，见 [app_remote_cmd.c:73-99](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L73-L99)。
3. 中继看到目标非本机就继续下转；底节对非本机目标丢弃，见 [app_frame_handler.c:351-382](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L351-L382) 和 [app_frame_handler.c:462-491](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L462-L491)。井上角色也拒绝 QUERY，不存在回环响应路径。
4. 井上把深度 0 钳为 1，数据查询预算为 `21.8s + 44.2s + 15s = 81s`，见 [app_link.c:826-868](../02_MCU_Code/APP/app_link/app_link.c#L826-L868)。

### 影响与反证

公开串口命令产生无意义流量，并占用主动命令在途锁约 81 秒。没有已学习下级时会在组帧前提前拒绝；超时也只会解锁，不是 Fsm 永久卡死。Qt 标准目标列表通常不选择井上自身，但其他串口客户端仍可触发。已明确采用"本机查询本地回显"语义（见修复记录），文档与固件一致。

### 修复记录（2026-12-28）

- 新增公开接口 [app_frame_handler_local_query()](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L296-L318)：构造一条"发往本机"的查询帧，复用既有查询处理表（`_handle_query_temp_press/battery/freq`）从本机传感器/频对组 RESPOND，**仅组帧不发送**；数据有效性门禁与远端查询完全一致（无效返回 0 帧）。
- [_send_query_arg()](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L191-L223)：解析目标后，若 `target == bsw_node_id_get()`（井上即 0），调用本地查询并经 `_print_query_response()` 回显后直接返回，**不下总线、不占用在途锁**；其余目标仍走 `_send_query()` 正常下发。
- 效果：`t/b/f 0` 即时回显井上自身数据（如 `TEMPPRESS src=0 ...`），不再产生无意义下行流量、不再占用约 81s 在途锁；传感器无效时与远端一致打印 WARN、不报假数据。
- 边界：`s 0` 本机扫频此前已正确走本地入口（`_handle_scan_command`），不受影响；`h` 固定查底节、无目标参数，不受影响。

当前 Keil 增量 Build 为 0 Error / 0 Warning（Code=66000）。本地回显与远端回复格式一致，仍需 HIL 实测井上自身传感器回显。

---

## AUD-024：协议接收接受广播 SRC

- **级别**：P2（需要 CRC 正确的畸形/异常节点帧）
- **类别**：协议边界 / 地址语义 / 畸形输入
- **状态**：待处理

### 证据与影响

`proto_addr_t.src` 明确注释为单播 0..49，见 [bsw_proto.h:411-415](../02_MCU_Code/BSW/bsw_proto/bsw_proto.h#L411-L415)；但通用 `PROTO_ADDR_IS_VALID()` 同时允许单播和广播，见 [bsw_proto.h:546-547](../02_MCU_Code/BSW/bsw_proto/bsw_proto.h#L546-L547)，位级接收在 SRC 阶段直接使用该宏，见 [bsw_proto.c:752-763](../02_MCU_Code/BSW/bsw_proto/bsw_proto.c#L752-L763)。

`DST=本机、SRC=0x7F` 且类型、长度、CRC 均合法的业务帧因此可以越过协议层。井上消费 RESPOND/ALARM 时又只排除逐跳 ALIVE，见 [app_link.c:540-551](../02_MCU_Code/APP/app_link/app_link.c#L540-L551)，异常响应可能参与串口显示或在途锁结算。

### 反证与修复边界

- 正常固件发送核心会拒绝非法 SRC，握手处理也有额外单播门禁；本项不是正常握手漏洞。
- 随机噪声还需同时通过定长类型和 CRC，不能描述成任意噪声都可利用。
- 修复应拆分“合法 DST”和“合法 SRC”判定，并同步核对 RESPOND/QUERY 的端到端 payload 地址语义。

---

## AUD-025：井上本机扫频缺少标准化结果回显

- **级别**：P3
- **类别**：本地扫频 / 结果可观测性 / 上位机状态闭环
- **状态**：待处理

扫频成功和失败分别设置 `downstream_relinked`、`scan_gave_up`，见 [app_scan.c:315-343](../02_MCU_Code/APP/app_scan/app_scan.c#L315-L343) 和 [app_scan.c:599-613](../02_MCU_Code/APP/app_scan/app_scan.c#L599-L613)。但 `app_link_enter()` 消费标志后只为中继生成标准 ALARM，井上分支没有本地结果输出，见 [app_link.c:918-953](../02_MCU_Code/APP/app_link/app_link.c#L918-L953)。

因此井上执行裸 `s` 或 `s 0` 后，Qt 收不到其识别的 `LINK FAIL/RESTORE between node ...`，首跳故障卡片不能凭本次结果即时闭环。失败并非完全无日志：`[SCAN] scan abandoned...` 仍存在；本项也不是扫频状态机失效，只是标准化本地结果和 UI 状态同步缺失。

---

## AUD-026：`h` 命令未校验整行

- **级别**：P3
- **类别**：命令解析 / 非预期总线事务
- **状态**：待处理

`_parse_line()` 只按首字符分派，`h` 分支直接调用 `_send_query()`，见 [app_remote_cmd.c:422-426](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L422-L426) 和 [app_remote_cmd.c:511-522](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L511-L522)。所以 `h junk`、`hello` 与精确 `h` 等价。

实际发射仍受井上角色、已有下级和在途锁门禁限制，不能扩大为任何输入都必定上总线。建议对所有无参数命令采用统一的精确行校验，至少先覆盖会启动长心跳事务的 `h`。

---

## AUD-027：tick 0 仍兼任扫频会话未开始标志

- **级别**：P3
- **类别**：tick 回绕 / 时间锚点 / 状态哨兵
- **状态**：待处理

监听方以 `start_tick == 0` 判断未开始，见 [app_scan_listen.c:202-224](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L202-L224) 和 [app_scan_listen.c:264-277](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L264-L277)；LINKED 偷看采用同一模式，见 [app_link.c:380-405](../02_MCU_Code/APP/app_link/app_link.c#L380-L405)。

首次有效命中若恰在 `now_tick == 0`，写入后仍表现为未开始，下一非零 tick 命中会重新锚定。影响分别是推迟约一个 200ms 分析周期或 420ms 偷看周期，不会永久卡死。启动早期还有 200ms 分析门控，主要剩余风险在 32 位 tick 回绕瞬间。应使用独立 `session_started` 布尔量。

---

## AUD-028：扫频核心宏未完全联动到 LINKED/LBT

- **级别**：P3（当前默认参数无数值错误）
- **类别**：配置契约 / 硬编码时序 / 参数派生
- **状态**：待处理

项目约定只改 START/END/STEP 即可自动推导关联时序，见 [mcal_syscfg.h:5-20](../02_MCU_Code/MCAL/mcal_syscfg/mcal_syscfg.h#L5-L20)。但：

- `APP_LINK_PEEK_PERIOD_MS` 固定为 420ms，见 [app_link.c:46-60](../02_MCU_Code/APP/app_link/app_link.c#L46-L60)；
- LBT 重复测量仍使用字面量 100ms，见 [app_link.c:588-603](../02_MCU_Code/APP/app_link/app_link.c#L588-L603)。

例如合法地把 START 改为 40Hz，其余不变时，BIT=100ms、驻留=200ms、偷看窗=100ms；固定 420ms 周期使非采样间隔达到 320ms，已大于驻留，原注释“盲区间小于驻留”的前提不再成立。修改 STEP 后，LBT 的 100ms 检查节奏也会与能量窗定义分离。

当前 START=20Hz、STEP=10Hz 时各值恰好匹配，不能报成当前默认配置必然误判。修复应推导周期、增加编译期约束，并对多种合法核心参数做宏展开和调度测试。

---

## RISK-007（升级）：改地址保留旧拓扑已从条件风险升级为确定缺陷

- **级别**：P1 影响，需现场改地址并重启触发
- **状态**：待处理

`save_local_addr()` 读回旧频点和旧邻居后只替换 `local_addr`，见 [bsw_freq_storage.c:493-519](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L493-L519)。重启恢复只检查频点是否在表内、地址粗范围是否合法，没有校验 `upstream < new_local < downstream`，见 [app_msg_freq.c:162-204](../02_MCU_Code/APP/app_msg_freq/app_msg_freq.c#L162-L204)。

例如原节点 1 的配置为 `up=0/down=2`，改为节点 3 后仍保留 `down=2`。此后向下转发会构造 `DST=2`，发送核心又因 `2 < 本机3` 把它判成 UPLINK，可同时形成邻居方向和物理频对方向矛盾。

V5 CRC/commit 只能证明记录完整，不能证明拓扑与新地址相容；禁止 `id 0` 也不能防止 1~49 之间改地址。建议地址变化时作废旧邻居和频对并强制重新建链，或至少做严格方向校验后拒绝恢复。

---

## RISK-010：LINKED 偷看存在可复现的整轮漏检相位

- **级别**：P1 影响；算法触发域已确认，现场概率待 HIL
- **类别**：扫频偷看 / max-hold / 全局相对门限
- **状态**：待 HIL

偷看每 420ms 开一个 200ms 窗，每窗只注入主导频点，并复用“全表最大值 70%、至少 4 个强频点”的决选，见 [app_link.c:309-405](../02_MCU_Code/APP/app_link/app_link.c#L309-L405) 和 [app_sweep_ident.c:63-97](../02_MCU_Code/APP/app_sweep_ident/app_sweep_ident.c#L63-L97)。错拍只能保证相位遍历，不能保证各频点都获得过可超过最终全局门限的满窗峰值。

### 独立数值复核

采用当前参数：9 个频点、每点 400ms、峰值 100 ADC counts、直流偏置 2048、200 点窗、420ms 开窗周期，不屏蔽任何本机频点。首个开窗相位为 200ms 时，最终 max-hold 幅度为：

| 频点 Hz | 20 | 30 | 40 | 50 | 60 | 70 | 80 | 90 | 100 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 幅度 | 4999 | 4913 | 4383 | 3381 | 2608 | 2500 | 0 | 2651 | 3323 |

最大值 4999，70% 门限 3499，只有 20/30/40Hz 三个强频点，整轮没有 `sweep_confirmed`。0~399ms 理想相位扫描还复现了 197~203ms、218~221ms 的失败区间。该反例不依赖本机频点屏蔽，因此已经足以否定“错拍即可保证每轮识别”的推断。

### 影响、反证与验证

上级确实完成扫频，本机仍可能保持 LINKED，不进入 SCAN_LISTEN。现有 3800ms 清表、420ms 错拍和结果帧/30 分钟抑制恢复逻辑均不能消除这一触发域。

另需记录：200/400 点窗共用未按 N 归一化的 2000 万功率门限，见 [bsw_freq_analyzer.c:122-161](../02_MCU_Code/BSW/bsw_freq_analyzer/bsw_freq_analyzer.c#L122-L161)。对纯正弦，检测峰值门限分别约为 44.7 和 22.4 ADC counts，弱信号下偷看比监听更迟钝。实际前端幅度和 Fsm 真实开窗相位仍需 HIL；建议扫描 0~399ms 相位、多组幅度/衰减及本机频对组合，逐窗记录 max-hold、门限和强频点数。

---

## RISK-011：成功决选后的 ADC 测量失败会被当成安静

- **级别**：P2，需运行中 ADC/DMA 故障
- **类别**：能量检测 / fail-open / 握手碰撞
- **状态**：待故障注入

`bsw_adc_ringbuf_calc_rms_sq()` 在快照失败时返回 0，见 [bsw_adc_ringbuf.c:309-323](../02_MCU_Code/BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.c#L309-L323)。QUIET_OBSERVE 只把这个数值与强信号门限比较，0 会清 busy streak，槽点复查也会通过并进入 1010，见 [app_scan_listen.c:517-567](../02_MCU_Code/APP/app_scan_listen/app_scan_listen.c#L517-L567)。

此外 TIM6 启动返回值被丢弃，ringbuf 随后仍置 `s_running=1`，见 [mcal_timer.c:217-228](../02_MCU_Code/MCAL/mcal_timer/mcal_timer.c#L217-L228) 和 [bsw_adc_ringbuf.c:177-187](../02_MCU_Code/BSW/bsw_adc_ringbuf/bsw_adc_ringbuf.c#L177-L187)，使驱动状态也不能独立证明真实采样正在推进。

**反证边界**：若 ADC 在进入监听时就完全启动失败，频率检测无法形成扫频证据，节点不会进入 QUIET_OBSERVE；不能笼统表述为“ADC 一失败就发 1010”。本项特指已经成功决选后，采样在静默观察阶段变为不可用或长期 NOT_READY。建议让 RMS 接口返回状态，测量无效时禁止发 1010并进入有界恢复/报错路径。

---

## RISK-012：ALIVE 首帧失败后仍会发送下转 followup

- **级别**：P2，需首帧长期无法物理启动
- **类别**：心跳顺序 / 跟随帧 / 失败分支
- **状态**：待故障注入

中继先暂存 ALIVE，再把下转心跳设为 followup，见 [app_frame_handler.c:1240-1300](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L1240-L1300)。若 ALIVE 已暂存但长期无法启动，MOD 兜底只 flush 当前 pending 并清存活武装；随后不检查首帧是否真正发完，仍继续暂存 followup、重新启动发送并武装下游定时器，见 [app_link.c:648-716](../02_MCU_Code/APP/app_link/app_link.c#L648-L716)。

结果可能是上级未收到 ALIVE、即将判本节点故障，而本节点却继续向下发心跳，违背“先 ALIVE、后下转”。正常发送完成路径和 ALIVE 最初暂存失败路径均无此问题。修复应显式区分首帧 `tx_done` 与 `tx_aborted`，失败时丢弃或安全重排 followup。

---

## RISK-013：正常初始化后的首次传感器读取无数据就绪门禁

- **级别**：P2，首转换窗条件风险
- **类别**：BMP581 / INA226 / 首帧有效性
- **状态**：待 HIL

BMP581 写入 NORMAL 模式后立即返回成功，读取时不检查 DRDY，见 [bsw_bmp581.c:135-177](../02_MCU_Code/BSW/bsw_bmp581/bsw_bmp581.c#L135-L177)。INA226 写 Config 后也不检查 CVRF；当前 16 次均值、两通道各 1.1ms 的完整窗口约 35.2ms，见 [bsw_ina226.c:47-60](../02_MCU_Code/BSW/bsw_ina226/bsw_ina226.c#L47-L60) 和 [bsw_ina226.c:124-177](../02_MCU_Code/BSW/bsw_ina226/bsw_ina226.c#L124-L177)。

Sensor 首次任务调用立即采样。若首次转换尚未完成，复位值或旧值可能被标为有效，并保持到下一次采样。正常连续转换后的周期读取不依赖这些标志，ERR→OK 恢复路径也已作废恢复当帧；因此本项不是持续采样故障。应通过 DRDY/CVRF、明确首帧延迟或首帧作废策略闭环，并用总线分析仪确认实际启动时序。

---

## RISK-014：透明 ALERT 与低频轮询会漏掉短告警

- **级别**：P3，取决于产品是否要求捕获瞬态
- **类别**：INA226 ALERT / 可观测性边界
- **状态**：待明确需求

正常采样周期为 300000ms，见 [app_sensor.h:45-50](../02_MCU_Code/APP/app_sensor/app_sensor.h#L45-L50)；ALERT 只在 INA226 成功读取时轮询 PB2，见 [app_sensor.c:140-148](../02_MCU_Code/APP/app_sensor/app_sensor.c#L140-L148) 和 [bsw_ina226.c:211-230](../02_MCU_Code/BSW/bsw_ina226/bsw_ina226.c#L211-L230)。当前 INA226 配置为透明模式，短于采样间隔的“产生—恢复”事件可完全不留记录。

持续欠压仍会被后续采样捕获。如果产品只关心持续低电量，可接受并明确“仅采样点状态”；如果要求捕获发射期瞬态，应改锁存、EXTI 或独立有界高频轮询，不能把现有日志称为硬件真实边沿的完备记录。

---

## RISK-015：TPA3116D2 FAULTZ 没有软件消费者

- **级别**：P2，硬件故障时影响诊断和处置
- **类别**：功放故障 / GPIO / 可观测性
- **状态**：待处理

PC7 已映射并配置为 FAULTZ 输入，见 [mcal_gpio.c:26-28](../02_MCU_Code/MCAL/mcal_gpio/mcal_gpio.c#L26-L28) 和 [mcal_gpio.c:63-68](../02_MCU_Code/MCAL/mcal_gpio/mcal_gpio.c#L63-L68)；当前网表也把 PC7/PC8 接到 FAULTZ/SDZ，见 [Netlist.tel:185-186](../03_Hardware/Netlist.tel#L185-L186)。但全工程没有 `mcal_gpio_read(GPIO_PIN_AP_ERRO)` 调用，`bsw_power_ctrl_on()` 的成功只表示软件状态和 PC8 写操作完成，见 [bsw_power_ctrl.c:105-133](../02_MCU_Code/BSW/bsw_power_ctrl/bsw_power_ctrl.c#L105-L133)。

功放故障时，固件不能据此记录、停止发送或区分“时序走完”和“实际正常输出”。TPA3116D2 自身硬件保护仍存在，正常 FAULTZ 为高时也不影响当前发送；确定缺失的是软件监测闭环，不是推断功放必然损坏。

---

## RISK-016：非法编译期地址可经主动扫频旁路发射门禁

- **级别**：P3，非法配置条件
- **类别**：地址异常 / 主动扫频 / 配置防御
- **状态**：待处理

监听侧已有两道非法地址门禁，但主动侧串口本机 `s` 只检查角色是否有下行，见 [app_remote_cmd.c:198-213](../02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L198-L213)。非法 `hard_id` 会被角色函数归为中继且具备下行，见 [app_node_fsm.c:593-639](../02_MCU_Code/APP/app_node_fsm/app_node_fsm.c#L593-L639)，随后主动扫频可开启 PA/DAC，见 [app_scan.c:136-156](../02_MCU_Code/APP/app_scan/app_scan.c#L136-L156)。

Flash 非法地址会回退编译默认值，正常合法配置不会触发；本项主要针对非法编译配置或直接初始化。后续组帧拒绝非法 SRC 也无法撤回已经开始的模拟扫频。建议在 FSM 扫频命令入口和 `app_scan` 物理发射入口增加与监听侧一致的硬门禁。

---

## RISK-017：温压部分无效时填 0 的协议歧义

- **级别**：P2，协议设计限制而非实现偏离
- **类别**：传感器有效性 / 线缆表示 / 上位机解释
- **状态**：待设计决策

当温度、气压只有一个有效时，另一个字段直接填 0，见 [app_frame_handler.c:614-640](../02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L614-L640)。这与当前《统一帧协议》文字一致，但协议没有 per-field valid 位，因此真实 0℃ 与无效温度在线缆上完全相同，上位机无法区分。

两个字段都无效时已经不回复；本项只针对部分有效路径。若井下业务不允许把无效值显示成真实测量，应版本化增加有效位或定义无歧义哨兵并同步 Qt；若决定保留现状，应将其列为明确接受的数据语义限制，而不是后续再误报为快照并发缺陷。

---

## DOC-001：引脚使用表物理脚号与当前网表不一致

- **级别**：文档错误，不影响当前固件运行
- **状态**：待修文档

当前引脚表 [STM32L476VET6_引脚使用情况表.xlsx](STM32L476VET6_引脚使用情况表.xlsx)（2026-12-30 由 VGT3 换型重命名）与 [Netlist.tel:147-186](../03_Hardware/Netlist.tel#L147-L186) 存在系统性 1~2 脚偏差，代表性例子：

| 信号 | 引脚表物理脚号 | 当前网表物理脚号 |
|---|---:|---:|
| PA2 / DS18B20 | 24 | 25 |
| PB2 / INA226 ALERT | 36 | 37 |
| PB8 / I2C1 SCL | 93 | 95 |
| PB9 / I2C1 SDA | 94 | 96 |
| PC7 / FAULTZ | 63 | 64 |
| PC8 / SDZ | 64 | 65 |
| PA8 / TIM1 | 66 | 67 |
| PA12 | 70 | 71 |

代码使用 GPIO 端口/引脚符号，当前网表与代码信号映射一致；**不要据此修改固件或网表**。应依据 ST 官方 LQFP100 封装表重新核对并修正 xlsx，避免误导 PCB 审查、飞线和测试点定位。

---

# 11. 2026-12-28 本轮排除的误报与边界澄清

1. **“Flash 50 秒等待期间 idle 仍持续喂狗”已驳回。** HAL Flash 是在 Fsm 任务内轮询忙等，不让出 CPU；Fsm 持续运行时 idle 不能执行，IWDG 会按既有机制兜底。不能把 50 秒 HAL 上限直接解释成“50 秒通信暂停且看门狗不复位”。
2. **“ADC 初始 enable 失败就必然发 1010”已驳回。** 初始完全失败时无法形成扫频证据并进入握手；RISK-011 只保留成功决选后的运行中故障路径。
3. **“广播 SRC 会破坏正常握手”不成立。** 握手业务另有单播门禁，正常发送核心也不会生成广播 SRC；AUD-024 仅针对 CRC 正确的异常业务帧。
4. **“DS18B20 错误计数缺陷会直接发布坏温度”不成立。** 上层逐轮清 `temp_valid`；AUD-022 的确定影响是离线统计和诊断失效。AUD-021 的“旧但 CRC 合法数据”是另一条独立时序路径。
5. **“420/100ms 字面量导致当前默认配置错误”不成立。** 当前它们分别与 400ms 驻留、200ms 偷看窗、100ms 能量窗匹配；AUD-028 是修改核心宏后的配置联动契约问题。
6. **正常业务帧不会因 256 bit 缓冲而必然周期性丢失。** 原 RISK-001 的反证仍有效，只有连续他机流量、噪声或历史 bit 未回收时才需关注溢出落入本机帧。
7. **旧 AUD-006/007/016/017 的核心修复仍在。** 双通道会话复位、任务创建失败复位、非 ECC NMI 复位和 UART 有界退出均未发现回退，不重新开项。
8. **BMP581/INA226 的寄存器、补偿、单位和 ERR 恢复未发现新的确定性错误。** RISK-013 只针对正常初始化后的首转换就绪门禁，不否定后续周期读取。
9. **PC7/FAULTZ 未读取不能扩大为正常发送必然故障。** RISK-015 只记录硬件故障条件下的软件监测和处置缺口。
10. **引脚表脚号错误不等于代码或网表错误。** 当前证据指向 xlsx 文档需要修正，禁止反向“修复”正确的 GPIO/网表实现。

---

# 12. 本轮建议处理顺序

1. **先处理确定且修改局部的问题**：AUD-024、RISK-007（AUD-021/022/023/029 已修复，待 HIL）。
2. **再做影响建链/自愈/发送的算法与故障闭环**：RISK-010、RISK-011、RISK-012，并保留 AUD-005 的全相位回归（PE0 TR_CTL 已实现，见§13.4）。
3. **随后处理配置和命令边界**：AUD-025~028、RISK-016。
4. **最后完成传感器首帧、告警语义和硬件诊断决策**：RISK-013~015、RISK-017、DOC-001。
5. 每项修复仍需按第 8 节矩阵补充对应故障注入、tick 回绕、全相位或 HIL 证据，不能仅凭再次编译通过直接销项。

---

# 13. 2026-12-30 硬件换型（VGT3→VET6）与新增 TR_CTL（PE0）

## 13.1 换型事实

- MCU 由 STM32L476VGT3（1MB Flash）改为 **STM32L476VET6（512KB Flash）**；同 LQFP100 封装，**引脚号不变**。
- Keil 工程已切换：`Device=STM32L476VETx`、`IROM(0x08000000,0x80000)`=512KB、Flash 算法 `STM32L4xx_512`。
- 新增收发控制脚 **PE0，网络名 TR_CTL**（新原理图 U19.14）：高电平=调制/发射通路（**须在功放使能 PC8/SDZ 置高之前先置高**）；低电平（上电默认）=解调/接收通路（接收电路接通）。经 NMOS Q3 驱动 T/R 继电器 K1 线圈，R46 下拉保证复位/高阻期低电平。

## 13.2 512KB 是否足够

- **代码容量足够**：当前固件 Code≈66000B + RO-data≈2272B ≈ 68KB，远小于 512KB；SRAM 不变，余量充足。
- 但"够装代码"≠"可直接运行"：配置页/NMI 原按 1MB 地址（AUD-029），**已于 2026-12-30 迁移到 512KB**（见 §13.3 修复记录），迁移后方可在 VET6 上正常启动与保存配置。

## 13.3 AUD-029（P1，确定缺陷，换型引入）：配置页/NMI 仍按 1MB

- 现状：[bsw_freq_storage.c:31-41](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L31-L41) `TOTAL_SIZE=1MB`、`BANK_PAGE_NUM=255`、`ADDR=0x080FF800`、编译期断言基址 `0x08080000`、擦除 `FLASH_BANK_2`+页255；[stm32l4xx_it.c:55](../02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_it.c#L55) NMI ECC 降级范围 `0x080FF800~0x080FFFFF`。
- 512KB（DBANK=1，双 Bank 各 256KB）下 `0x080FF800` **越界**：启动直读配置页会访问不存在地址 → HardFault/ECC，设备无法正常启动/存配置。
- 迁移目标（DBANK=1）：`TOTAL_SIZE=512KB`；`BANK_PAGE_NUM=127`；`ADDR=0x0807F800`；断言基址=`0x08040000`（Bank2 基址=512KB/2）；擦除 `FLASH_BANK_2`+页127；NMI 范围 `0x0807F800~0x0807FFFF`。
- 若选项字节 DBANK=0（单 Bank 512KB、256 页）：末页为 Bank1 页255=`0x0807F800`，擦除改 `FLASH_BANK_1`+页255；地址同为 `0x0807F800`。须按实际 DBANK 选定 Bank/页号。
- 状态：**已修复，待 HIL**（2026-12-30）。

### 修复记录（2026-12-30）

- [bsw_freq_storage.c:24-41](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L24-L41)：`TOTAL_SIZE=512KB`、`BANK_PAGE_NUM=127`、`ADDR=0x0807F800`、编译期断言基址 `0x08040000`；擦除仍 `FLASH_BANK_2` 但页号随宏变为 127（[L179](../02_MCU_Code/BSW/bsw_freq_storage/bsw_freq_storage.c#L179) 注释同步）。
- [stm32l4xx_it.c:47/55](../02_MCU_Code/Keil_Project/Core/Src/stm32l4xx_it.c#L47-L55)：NMI bank2 基址 `0x08080000→0x08040000`；ECC 降级范围 `0x080FF800~0x080FFFFF→0x0807F800~0x0807FFFF`。
- 编译期断言通过（`0x08040000+127×2048==0x0807F800`）；Keil 增量 Build **0 Error / 0 Warning**（Code=66004）。
- 前提：DBANK=1（出厂默认，512KB=双 Bank 各 256KB）。若实际选项字节 DBANK=0（单 Bank），需改 `FLASH_BANK_1`+页255（地址同 `0x0807F800`）；本次按 DBANK=1 实施。
- bsw_batt_storage 为退役模块（不在 Keil 编译），其 1MB 地址未改；将来若复用需同步迁移。
- 仍需 HIL：VET6 实机启动读配置、擦写配置页、ECC 注入验证 NMI 降级范围。

## 13.4 PE0 TR_CTL 固件驱动（已实现，待 HIL）

- 语义：PE0 高=调制/发射通路（**先于功放使能**），低（上电默认）=解调/接收通路（接收电路接通）。
- 实现（2026-12-30）：集中在 [bsw_power_ctrl.c](../02_MCU_Code/BSW/bsw_power_ctrl/bsw_power_ctrl.c) 功放通道联动——`on(POWER_CH_PA)` **先置 TR_CTL 高再使能功放**；`off(POWER_CH_PA)` **先关功放再置 TR_CTL 低**；`init()` 置 TR_CTL 低（默认接收）。全部发送路径（调制 FSM/扫频/1010 共 9 处功放开/关）均经 bsw_power_ctrl，故自动获得正确时序。
- [mcal_gpio.c](../02_MCU_Code/MCAL/mcal_gpio/mcal_gpio.c)/.h：新增 `GPIO_PIN_TR_CTL=11`→PE0，推挽输出、初始低，使能 GPIOE 时钟。
- 时序（2026-12-30 按用户要求补 TR 建立等待）：**TR 高→等待继电器建立 `MCAL_SYS_CFG_TR_SETTLE_MS`(10ms)→功放使能→WARMUP(60ms)→发送**；波形结束→COOLDOWN/扫频尾窗(≥60ms)→**先关功放→再 TR 低**回接收；LBT/接收期功放 off→TR 低，接收电路接通。即"先切调制电路→等待→再开功放"与"波形结束→等待→再切回接收"两条均满足。
- 状态：**已实现，待 HIL**。Keil 增量 Build 0 Error/0 Warning（Code=66084）。仍需 HIL 实测 T/R 切换与发射/接收通路。

## 13.5 文档同步

- 引脚表已重命名 [STM32L476VET6_引脚使用情况表.xlsx](STM32L476VET6_引脚使用情况表.xlsx)：型号/Flash 改 VET6/512KB，PE0 行网络名 TR_CTL 与语义更新，新增"Flash容量与配置页(VET6换型)"要点行。
- DOC-001 链接已指向新文件名；物理脚号核对仍按 DOC-001 单独处理（本次不改引脚号）。
