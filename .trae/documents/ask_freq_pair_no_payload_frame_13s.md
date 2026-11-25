# ASK_FREQ_PAIR 去载荷（6 字节帧）+ 握手帧时长统一 13s

## Summary（做什么 / 为什么）

用户重新定义扫频握手帧 `PROTO_ASK_FREQ_PAIR`（0xB）：**去掉 4 字节频对载荷**。
理由：解调用半周期法，调谐频点就是扫频处理确认的频点；**能正确解出合法帧 ⟹ 频点一定正确**，
载荷里再附带频对纯属冗余。去载荷后帧 = `HEAD+DST+SRC+TYPE_INFO+CRC16` = 名义 6 字节。

帧时长统一为一个共享宏，挂钩比特周期 `APP_MSG_FREQ_BIT_PERIOD_MS`：
- 名义 6 字节 = 48bit，但 **CRC16 两字节仍走转义**（协议 §3：PAYLOAD 和 CRC16 都转义，与 payload 有无无关，见 [bsw_proto.c#L275-L281](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_proto/bsw_proto.c#L275-L281)）。
- 最坏（CRC 两字节都转义）8 字节 = 64bit = 12.8s。
- **用户已拍板：按最坏 64bit 兜底，`ceil(64×BIT/1000)×1000` = 13000ms**，任何转义帧都不会在发完前被误判超时。

替换原来三处各自拍脑袋的余量宏（④发 ASK 兜底 150×BIT、⑤收回复窗口 175×BIT、监听方发回复兜底 150×BIT），
统一取 13s；握手总预算两侧对称同值；清理陈旧注释。

**本轮不动**：R2 重试检查点错位（用户明确本轮不处理）；`SCAN_WAIT_1010` 里的扫频会话项 3800（仅随推导自动更新，不单独改）；
`proto_freq_payload_t` / `PROTO_FREQ_PAYLOAD_SIZE`（那是 RESPOND_FREQ 频点查询回复用的 8 字节载荷，与本帧无关，保留）。

## Current State Analysis（现状，已读代码确认）

线缆帧格式（[bsw_proto.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_proto/bsw_proto.h) 头注释）：
`HEAD(0xFF,1) + DST(1) + SRC(1) + TYPE_INFO(1) + PAYLOAD(定长查表,转义) + CRC16(2,转义)`，**无 LEN/TAIL**。
载荷长度由 `TYPE_INFO` 查 `proto_payload_len_lookup` 定长。

- 协议层 [bsw_proto.c#L118-L126](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/BSW/bsw_proto/bsw_proto.c#L118-L126)：ASK 分支 `len = PROTO_ASK_FREQ_PAIR_PAYLOAD_SIZE`。
  pack（L242-281）/ unpack（L335-348）/ 位级 RX 状态机**天然支持 0 载荷**：pack 的 payload 循环跳过、CRC 照算照转义；
  unpack `while (payload_filled < need_len || crc_filled < 2)` 在 need_len=0 时直接收 CRC。**协议层只需改一个宏，无守卫需动**。
- `PROTO_FRAME_MIN = 6u` 正好等于新名义帧长；`PROTO_FRAME_MAX = 64u`、`BSW_BFSK_MOD_MAX_BYTES = 64u` 不受影响。
- 建帧两处：扫描方 [app_scan.c `_send_ask_freq_pair` L337-360](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.c#L337-L360)（填 payload[0..3]）；
  监听方回复帧 [app_frame_handler.c L1030-1047](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L1030-L1047)（填 payload[0..3]）。
- 校验/消费一处：[app_frame_handler.c `_handle_ask_freq_pair` L887-1067](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L887-L1067)，
  三方向共用（SCAN_LISTEN / SCAN / LINKED），靠状态+子阶段门禁区分。当前会解析载荷频对、归一、比对、LINKED 期写频对。
- 频对权威源 `app_msg_freq`：双方频对都来自**本地检测**（扫描方 `app_scan_on_freq_detected` 写下行；监听方 `_run_sweep` 决选写上行），
  载荷频对仅作一致性凭证。去载荷后这些本地写入路径**全部保留不变**。
- 时序宏现状：
  - [app_scan.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan/app_scan.h)：`SCAN_1010_WAVE_MS=4000`（已挂钩扫频会话，上一轮改好）；
    `SCAN_TX_ASK_FREQ_PAIR_DONE_MAX_MS=150×BIT=30000`(L109)；`SCAN_WAITE_ASK_FREQ_PAIR_TIMEOUT_MS=175×BIT=35000`(L118)；
    `SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS=TAIL+上两宏`(L72-74，当前 69000)；`SCAN_FREQ_PAIR_PAYLOAD_SIZE=4U`(L121)。
  - [app_scan_listen.h](file:///d:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_scan_listen/app_scan_listen.h)：`LISTEN_HANDSHAKE_TOTAL_TIMEOUT_MS=350×BIT=70000`(L65，与扫描方已背离)；
    `LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS=150×BIT=30000`(L77)；`LISTEN_REPLY_1010_MS=SCAN_1010_WAVE_MS`(L55，已共享)。
  - 锚点语义（已读 .c 确认）：扫描方 `tx_done_deadline`(L359)=发 ASK 兜底、`peer_reply_deadline`(L394)=收回复窗口；
    监听方 `handshake_total_deadline`(L757，发完 1010 起算)=WAIT_ASK 窗口、`send_freq_pair_tx_done_deadline`(L807)=发回复兜底。

## Proposed Changes（逐文件 what/why/how）

### 1. bsw_proto.h — 载荷宏归零（协议真相源）
- L396 `PROTO_ASK_FREQ_PAIR_PAYLOAD_SIZE (4u)` → `(0u)`；L395 注释改为"无载荷：半周期法用扫频确认频点解调，解出合法帧即频点正确"。
- L226 枚举 `PROTO_ASK_FREQ_PAIR = 0xB` 的行尾注释"载荷 [f0_dhz(2)][f1_dhz(2)]…" → "无载荷：频点确认应答（扫频建链）"。
- 不动 `proto_freq_payload_t` / `PROTO_FREQ_PAYLOAD_SIZE`（RESPOND_FREQ 用）。

### 2. bsw_proto.c — 无需改
- L121 `len = PROTO_ASK_FREQ_PAIR_PAYLOAD_SIZE` 自动跟随为 0。pack/unpack/RX 已兼容 0 载荷（见现状）。**仅验证，不编辑**。

### 3. app_scan.h — 新增共享帧时长宏 + 替换④⑤ + 载荷宏归零 + 注释
- 在 `SCAN_1010_TAIL_MS`(L100) 之后新增：
  ```c
  /**
   * @brief 握手帧（ASK_FREQ_PAIR）线缆时长（ms）= 最坏线缆位数 × 比特周期，向上取整整秒
   * @note  去载荷后帧 = HEAD+DST+SRC+TYPE_INFO(4字节,不转义) + CRC16(2字节,转义后2~4字节)。
   *        名义6字节=48bit；CRC两字节都转义时最坏8字节=64bit。按最坏64bit兜底，
   *        任何转义帧都不会在发完前被误判超时。当前 64×200ms=12800ms → 13000ms。
   *        挂钩 APP_MSG_FREQ_BIT_PERIOD_MS（→MCAL_SYS_CFG_BIT_PERIOD_MS），改比特周期自动跟随。
   *        收发两侧共用：扫描方发ASK兜底/收回复窗口、监听方发回复兜底均取它。
   */
  #define SCAN_HANDSHAKE_FRAME_MS  (((64U * APP_MSG_FREQ_BIT_PERIOD_MS + 999U) / 1000U) * 1000U)
  ```
- L109 `SCAN_TX_ASK_FREQ_PAIR_DONE_MAX_MS (150U * APP_MSG_FREQ_BIT_PERIOD_MS)` → `(SCAN_HANDSHAKE_FRAME_MS)`；重写 L102-108 注释（删 88/136bit、150bit 旧推导）。
- L118 `SCAN_WAITE_ASK_FREQ_PAIR_TIMEOUT_MS (175U * APP_MSG_FREQ_BIT_PERIOD_MS)` → `(SCAN_HANDSHAKE_FRAME_MS)`；重写 L111-117 注释。
- L121 `SCAN_FREQ_PAIR_PAYLOAD_SIZE (4U)` → `(0U)`；L120 注释改"无载荷"。
- L72-74 `SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS` 公式不变（引用上两宏，自动 = 4000+13000+13000 = 30000）；重写 L64-71 注释（删"350×BIT=70000/25+150+175"，改"TAIL+2×帧时长=30000，与监听方对称同值"）。
- L59-62 `SCAN_WAIT_1010_TIMEOUT_MS` 公式不变（自动 = 3800+14700+4000+30000 = 52500）；重写 L49-58 注释（删"49000/5000/70000≈128s"，改"3800+14700+4000+30000=52500ms"）。
- L208 注释 `SCAN_WAITE_ASK_FREQ_PAIR_TIMEOUT_MS(175×BIT)` → `(SCAN_HANDSHAKE_FRAME_MS)`。

### 4. app_scan.c — 建帧去载荷
- `_send_ask_freq_pair`(L337-360)：删 L339 `p_pair = app_msg_freq_downlink()`、删 L349-353 载荷填充及其注释；
  `frame.payload_len = SCAN_FREQ_PAIR_PAYLOAD_SIZE`（宏已 0）保留。广播 DST/SRC/type、`app_msg_send_ack`、`tx_done_deadline` 全保留。
- `_small_loop_failed` 附近陈旧注释"重新扫频 50 点" → "重新扫频 COUNT 点（当前 9 点）"（实现时定位）。

### 5. app_scan_listen.h — 总预算对称 + 发完兜底统一 + 注释
- L65 `LISTEN_HANDSHAKE_TOTAL_TIMEOUT_MS (350U * APP_MSG_FREQ_BIT_PERIOD_MS)` → `(SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS)`（两侧对称同值 30000）；重写 L57-64 注释。
- L77 `LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS (150U * APP_MSG_FREQ_BIT_PERIOD_MS)` → `(SCAN_HANDSHAKE_FRAME_MS)`；重写 L70-76 注释（删 88/136bit/150bit）。
- L54 `LISTEN_QUIET_OBSERVE_MAX_MS` 公式不变（= 49×STEP+10×BIT = 16700），仅修陈旧注释"49×1000ms…51000" → "49×BSW_NODE_REPLY_STEP_MS(300ms)+10×BIT = 16700ms"。
- L180 注释"发完 1010 起 350×BIT" → "发完 1010 起 SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS"。

### 6. app_scan_listen.c — 仅注释
- L751 / L785 / L823 注释中"350×BIT 建链总预算 / 发完 1010 起 350×BIT" → 引用宏名/新值 30000。逻辑（deadline 用宏）不动。

### 7. app_frame_handler.c — 校验语义改造（最 delicate）
- L72 `APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE (4U)` → `(0U)`；L71 注释改"无载荷"。
- L895 长度校验 `!= APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE` 保留（宏已 0，即要求 payload_len==0）；L894 注释"必须正好 4 字节" → "必须为 0（无载荷）"。
- **删** L914-924 整段：rx_f0/rx_f1 小端解析 + f0_dhz/f1_dhz 变量 + `_normalize_freq` 调用（步骤 3 频点归一）。
- **删** L948-955 SCAN_LISTEN 分支的频对比对（`p_uplink->f0/f1 != f0/f1`）；**保留** L956 `bsw_node_id_set_upstream(peer_addr)`。
  注释改为"半周期法用扫频确认频点解调，解出合法帧即频点正确；广播帧靠子阶段+方向门禁认领，无需比对载荷频对"。
- LINKED 分支 L992-1013：**删** L1000-1001 `app_msg_freq_set_downlink(f0,f1)` 与 L1009-1010 `app_msg_freq_set_uplink(f0,f1)`（无载荷频对可写）；
  **保留** `has_downlink()/has_uplink()` 门禁 + `set_downstream/set_upstream` 地址刷新。L994 注释"根据方向更新频点" → "根据方向刷新地址（频点已由本地检测锁定）"。
- 回复帧建帧 L1038-1044：`p_reply->payload_len = APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE`（宏已 0）保留；**删** L1039-1044 载荷填充及注释。dst/src/type 保留。
- **删** `_normalize_freq` 函数（L848-859）及其 doc 注释（去载荷后全工程唯一调用点 L921 已删，避免 ARMCC unused-function 告警）。
  实现时确认无其它调用（grep 已确认仅 L848 定义 + L921 调用）。
- 更新函数头 design 注释 L868-885（校验顺序）：删"步骤 3 频点归一""步骤 5 频对一致性校验"，改述新语义（长度==0 → SRC 单播非本机 → 状态/子阶段门禁 → 方向校验 → 地址刷新；解调成功即频点正确）。
- SCAN 分支 L1048-1058（`app_msg_freq_persist` + `app_scan_on_freq_pair_accepted`）、尾部 L1064 `app_node_fsm_on_freq_pair_received` **全保留**（均不依赖载荷频对）。

### 8. app_node_fsm.h — 陈旧注释
- L170-180：`LISTEN_REPLY_1010_MS(25×BIT=5000)` → `(SCAN_1010_WAVE_MS=4000)`；`LISTEN_HANDSHAKE_TOTAL(350×BIT=70000)` → `(=SCAN_HANDSHAKE_TOTAL=30000)`；
  `LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS(150×BIT=30000)` → `(=SCAN_HANDSHAKE_FRAME_MS=13000)`；`LISTEN_QUIET_OBSERVE_MAX_MS…51000` → `16700`；
  L176-178 的 88/136bit 推导注释 → 64bit/13s 新推导。

## Assumptions & Decisions（假设与已定决策）

1. **帧时长 = 13s（最坏 64bit）**：用户已确认。CRC16 转义与 payload 无关，去载荷消不掉；按最坏 8 字节兜底，公式 `ceil(64×BIT/1000)×1000`。
2. **挂钩比特周期**：`SCAN_HANDSHAKE_FRAME_MS` 用 `APP_MSG_FREQ_BIT_PERIOD_MS`（→`MCAL_SYS_CFG_BIT_PERIOD_MS`），改比特周期/扫频起始频率自动跟随。
   1010 波形时长挂钩扫频会话（上一轮已实现），两者共同构成"改扫频配置不用回头改时序"。
3. **握手总预算两侧对称**：`LISTEN_HANDSHAKE_TOTAL = SCAN_HANDSHAKE_TOTAL = TAIL+2×FRAME = 30000`。
   监听方 WAIT_ASK 最坏 ≈ TAIL 残余 + ASK 帧时长 ≤ 17000 < 30000，余量充足。
4. **去载荷后频对正确性靠解调本身保证**：半周期法用本地扫频确认频点调谐，CRC 通过 ⟹ 频点正确。
   删除所有"解析/归一/比对/写载荷频对"逻辑；本地检测写频对路径（app_msg_freq set_uplink/downlink、persist）全保留。
5. **LINKED 期 ASK_FREQ_PAIR 语义弱化**：无载荷可写频对，仅保留方向门禁 + 地址刷新（频点已由本地检测锁定，换频仍走显式控制命令）。
6. 64bit 用文档化常量 `64U`（最坏 8 字节×8），与文件现有魔数风格一致，不为它额外 include bsw_proto.h（避免过度工程）。
7. 协议层 0 载荷兼容性已读代码确认，无需改 pack/unpack/RX 守卫。

## Verification（验证）

1. **Keil 编译**（GUI 子系统，必须 Start-Process -Wait 取 ExitCode）：
   ```powershell
   Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" `
     -ArgumentList '-b','<BFSK.uvprojx 绝对路径>','-o','<日志绝对路径>' -Wait -PassThru
   ```
   期望 ExitCode=0，日志 `0 Error(s), 0 Warning(s)`（重点确认无 `_normalize_freq` unused 告警、无宏重定义）。
   工程文件位于 `02_MCU_Code\Keil_Project\MDK-ARM\`（实现时 Glob 确认 .uvprojx 名）。
2. **静态自检**：grep 确认全工程不再有 ASK_FREQ_PAIR 载荷填充/解析残留；
   `PROTO_ASK_FREQ_PAIR_PAYLOAD_SIZE / SCAN_FREQ_PAIR_PAYLOAD_SIZE / APP_FRAME_FREQ_PAIR_PAYLOAD_SIZE` 三处均为 0。
3. **数值核对**（BIT=200ms）：FRAME=13000；SCAN_HANDSHAKE_TOTAL=LISTEN_HANDSHAKE_TOTAL=30000；
   SCAN_TX_ASK_DONE=SCAN_WAITE_REPLY=LISTEN_SEND_DONE=13000；SCAN_WAIT_1010=52500；LISTEN_QUIET_OBSERVE=16700。
4. 本轮不做硬件在环/重试检查点（R2）改动。