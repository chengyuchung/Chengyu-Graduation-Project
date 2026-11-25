# 节点地址扩位：4 位 → 8 位，支持整链 50 节点

## Context（为什么改）

当前 `bsw_node_id.h` 仍是 4 位地址表（16 格：井上 0、中继 1~13、底节 0xE、广播 0xF），
但线缆协议 DST/SRC 早已是各 1 字节（8 位），内存/Flash 里地址也都是 `uint8_t`。
用户要把可用节点扩到 **整链 50 个**，并修正仍按 4 位写的常量/校验/广播。

等 1010 的窗口随节点数线性增长（槽偏移 = 地址 × 槽间距），扩到 50 节点后必须同步放大
监听侧静默观察上限与扫频侧 WAIT_1010 窗口，否则高地址节点会抢发/超时。

**已确认的两个硬约束（决定广播取值）：**
1. 接收帧头位同步把"8 连 1 后的终止 0"当作 DST 最高位（恒 0）喂入
   （`bsw_proto.c:708-728`，尤其 725）。任何地址 ≥0x80 会让该帧错位 1 bit 被静默丢弃。
   → 所有可用地址（单播 + 广播）必须落在 `0x00~0x7F`。
2. `0xFF` 已被 `UNKNOWN`/`INVALID` 哨兵 + Flash 擦除态占用，广播不能撞。

**用户已拍板：** 整链 50 节点；广播 = `0x7F`；按 50 节点放大时序窗口（保持槽机制，不重设计）。

## 范围边界（本次不做，另开后续任务）
握手提速（缩短能量检测窗 / 压缩时隙）**不在本次范围**。已论证：时隙间隔 STEP=5×BIT=1000ms
的下限受总线避让感知粒度约束——`calc_rms_sq` 用 200ms 单比特窗，回应频点最低 20Hz（周期 50ms），
窗需覆盖约 1 个完整周期才能稳定测能量，故 20ms 时隙不可行。后续可把 RMS 窗缩到 ~50ms、
重标强信号门槛、时隙压到 ~150-200ms（底节等待 49s→~9.8s），属能量检测层改造，需独立验证。
本次仅按现参数（STEP=1000ms）放大窗口以支持 50 节点。

## 目标地址方案

| 角色 | 地址 | 说明 |
|---|---|---|
| 井上主机 GROUND | `0x00` (0) | 不变 |
| 中继 RELAY_1..48 | `0x01..0x30` (1..48) | 仅 `RELAY_1` 是命名常量（首跳），其余按范围理解 |
| 井下底节 UNDERGROUND | `0x31` (49) | = 最大单播地址 |
| 广播 BROADCAST | `0x7F` (127) | 固定值，与节点数解耦，<0x80 且避开 0xFF |
| UNKNOWN / INVALID | `0xFF` | 哨兵，不变 |

- 最大合法单播地址 = `UNDERGROUND` = 49。
- 方向约定"地址越小越靠井上"保持不变（`src < local` 等比较遍布 frame_handler/link/fsm，
  只要编号单调即继续成立，无需改这些比较）。
- 角色判定（`==GROUND`/`==UNDERGROUND`/其余中继）结构不变，只随宏值联动。

## 改动分组

### 1. 地址常量与位宽 — `BSW/bsw_node_id/bsw_node_id.h` / `.c`
- 地址表：`UNDERGROUND 0xE→0x31`；`BROADCAST 0xF→0x7F`；删除未使用的 `RELAY_2..13`
  （全工程仅 `app_link.c:848` 用 `RELAY_1`，首跳仍为地址 1，保留）；注释改为"中继 0x01~0x30"。
- `BSW_NODE_ID_BITS 4u→8u`（线缆字段位宽，仅文档意义）。
- **`BSW_NODE_ID_ADDR_MAX` 从 `(1<<BITS)-1` 改为 `(BSW_NODE_ADDR_UNDERGROUND)`=49**，
  与 BITS 解耦。这样 `.c:19/33` 的 `> ADDR_MAX` 范围守卫自动得到正确上界 49。
  （若仍按 `(1<<8)-1`=255，uint8_t 恒 ≤255，守卫失效。）
- `LOCAL_ADDRESS` 保持 `= UNDERGROUND`（随宏联动）。
- `BSW_NODE_REPLY_STEP_MS = 5×BIT = 1000ms` 数值不变；**修正过时注释"当前 2000ms"→1000ms**
  （h:12、h:64；BIT=200ms，见 `mcal_syscfg.h:44`）。
- 头部"4 位/16 格/协议§4.3"注释更新为 8 位 50 节点方案。
- `.c` 无需改逻辑（守卫/槽偏移都走宏）。

### 2. 协议地址校验与广播 — `BSW/bsw_proto/bsw_proto.h` / `.c`
- **`PROTO_ADDR_IS_VALID(a)`（h:547）改为 `((a) <= BSW_NODE_ID_ADDR_MAX) || ((a) == BSW_NODE_ADDR_BROADCAST)`**。
  ADDR_MAX=49 后原 `<=ADDR_MAX` 会拒广播，必须显式并入 0x7F（pack/unpack 的 DST 需放行广播）。
  该宏被 `bsw_proto.c:223-225`(pack)、`324-325`(unpack)、`751`(RX SRC) 使用，自动生效。
- 帧头位同步逻辑（c:708-728）**不改**（所有合法地址 <0x80，MSB 恒 0 仍成立）；
  仅把不变量注释"DST 值域 0..0xF"更新为"0..0x7F"。
- 广播早期过滤（c:735-736）用宏比较，自动跟随。
- 陈旧注释更新：h:17-18/258/413-414/581/593-594、c:646-648 的"0..15 / 0xF / 截断到4位"等。

### 3. Flash 校验与版本迁移 — `BSW/bsw_freq_storage/bsw_freq_storage.c` / `.h`
- **校验语义**：三处 `>= BSW_NODE_ADDR_BROADCAST`（c:135 邻居、c:158 本机、c:337 save 门禁）
  改为 `> BSW_NODE_ADDR_UNDERGROUND`。因广播 0x7F>49，该式同时拒广播、0xFF、越界值。
  本机仍额外拒 `== GROUND`。布局 16 字节、地址各 1 字节、双字写入、静态断言**均不变**。
- **版本迁移（解耦，避免误伤频点）**：`freq_unit_version_ok = (config_version >= FREQ_CONFIG_VERSION)`
  （c:265）若直接升版本会连频点一起作废。故：
  - `FREQ_CONFIG_VERSION 3→4`（当前写入版本）。
  - 新增 `FREQ_UNIT_VERSION 3`，c:265 改用它 → 保留 v3 起的 0.1Hz 频点。
  - `FREQ_NEIGHBOR_ADDR_VERSION 1→4`、`FREQ_LOCAL_ADDR_VERSION 2→4` → 旧 4 位时代地址
    （如旧底节 0xE）被判 UNKNOWN/INVALID，重新经握手学习，避免错误角色。
  - 更新 h:23-31 版本说明注释。

### 4. 去除故障缓存 4 位截断 — `APP/app_link/app_link.c`
- **删除 `& BSW_NODE_ID_ADDR_MAX` 掩码**（c:684、685、710、716、717）。地址已是完整 uint8_t，
  且 ADDR_MAX=49 不再是全 1 掩码，保留会静默截断/错配。直接用 `node_addr`/`down_addr`/`target_addr`。
- `depth` 缺省 `= UNDERGROUND`（c:535）随宏联动到 49，应答超时公式按深度自动缩放，无需改。
- 首跳故障对 `(本机, RELAY_1)`（c:848）仍成立（首跳=地址1），不改。

### 5. 串口命令范围 — `APP/app_remote_cmd/app_remote_cmd.c`
- `_parse_set_id`（c:196/209）与 `_parse_target_arg`（c:157/167）的 `15u`/`14u` 上限
  改为 `BSW_NODE_ID_ADDR_MAX`；错误串"0..14"→"0..49"。
- 帮助文本（c:400）`id=<0..14>`/`<node 0..14>` → 0..49。
- 心跳缺省目标 `UNDERGROUND`（c:396）随宏联动。
- `id 0` 仍由 `save_local_addr` 的 GROUND 门禁拒绝（行为不变）。

### 6. 时序窗口放大（按 50 节点）
- **`APP/app_scan_listen/app_scan_listen.h:52` `LISTEN_QUIET_OBSERVE_MAX_MS`**：
  `100×BIT`(20s) → `(BSW_NODE_ADDR_UNDERGROUND * BSW_NODE_REPLY_STEP_MS) + (10U * APP_MSG_FREQ_BIT_PERIOD_MS)`
  = 49000+2000 = **51s**，覆盖最大槽 49s。需在该头文件 `#include "bsw_node_id.h"`（BSW 下层，无循环）。
  消费点 `app_scan_listen.c:691-692` 的 `since < my_slot && since < CAP` 逻辑不变；
  槽偏移 `bsw_node_id_get_reply_delay_ms()`（id×1000ms）自动联动。
- **`APP/app_scan/app_scan.h:59-62` `SCAN_WAIT_1010_TIMEOUT_MS`**：公式结构不变，
  `UNDERGROUND×STEP` 随宏 14→49 自动放大到 3800+49000+5000+70000 ≈ **128s**。
  仅更新注释（"14×…=14000/≈93s"→"49×…=49000/≈128s"）。
  （注：公式里 tail+handshake 75s 对"等不到1010"路径是冗余，属既有低效；本次按用户"放大窗口"
  决策保留结构，不做重设计。）

### 7. 陈旧注释清理（随宏联动，仅注释）
- `app_node_fsm.c:695/740` 误标 UNDERGROUND=0xF → 0x31/49。
- `app_frame_handler.c:320/870/901` 广播 0xF、`app_msg_send.h:109/113/123/127` "4位/<<4"
  （载荷实际已是 2 字节）等注释更新。
- `app_frame_handler.c:905` 的 `> UNDERGROUND` 门禁、广播门禁 c:329、方向比较均走宏/单调序，
  **逻辑不改**。

## 不改的部分（已核实）
- 线缆帧格式（DST/SRC 各 1 字节，无地址 nibble 打包；TYPE/MSG_NUM 的 nibble 与地址无关）。
- Flash 存储布局（16 字节、地址 uint8_t、双字写入）。
- 角色判定结构、方向大小比较、`app_main.c` 恢复流程、`app_msg_freq.c` 哨兵恢复/落盘。
- 帧头位同步算法（合法地址均 <0x80，不变量仍成立）。

## 验证
1. **静态一致性（grep）**：确认无残留广播 `0xFu`、`> 14u`/`> 15u` 上限、`& BSW_NODE_ID_ADDR_MAX`
   截断、`RELAY_2..13` 引用；确认地址门禁/校验均走新宏（ADDR_MAX=49、BROADCAST=0x7F）。
2. **编译**：Keil MDK 工程 `02_MCU_Code/Keil_Project/MDK-ARM/BFSK.uvprojx`。
   若本机有 UV4.exe 可命令行构建（`UV4 -b BFSK.uvprojx -o build.log`）；否则在 Keil 内构建。
   重点确认 bsw_node_id / bsw_proto / bsw_freq_storage / app_link / app_remote_cmd / app_scan* 无错误/警告。
3. **功能（需硬件或多节点仿真，手动）**：串口 `id` 分别设 0/1/48/49；验证广播 0x7F 帧能被正确接收
   （帧头同步不错位）、最深一跳（48→49）握手在放大后的窗口内完成、旧 Flash 地址升级后被正确丢弃并重学习。