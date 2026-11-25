# 扫频方重试/超时模型重定义 + 复用 LINK_FAIL/LINK_RESTORE 上报建联结果

## Context（为什么改）

用户重定义主动扫频方(NODE_SCAN)收尾逻辑：

1. **等 1010 窗口 = 6 项最坏值之和（逐项向上取整整秒）= 53s**：
   扫频时差 4s + 最坏时隙 15s + 1010 波形持续 4s + 等 1010 发完 4s + 我方回复帧 13s + 对方回复帧 13s。
   频点发完 53s 内没收到 1010 → 第二轮等 1010（也 53s）。
2. **收到 1010 并回发完回复帧后单独 13s 等监听方回复**，超时回退等 1010（小循环）。
   —— 当前已实现（`_run_wait_freq_pair` 的 `peer_reply_deadline`），不动。
3. **去掉大循环（自动重扫）**，坚持"没收到扫频命令不允许自动扫频"，仅留 2 次小循环。
4. **2 次小循环用尽仍未建链 → 回 NODE_LINKED + 上报建联失败**。
5. **建联成功 → 上报建联成功**。

### 已确认决策（用户答复）
- **不新增帧**：失败复用 `PROTO_ALARM_LINK_FAIL(0x4)`、成功复用 `PROTO_ALARM_LINK_RESTORE(0x5)`，载荷均 `[本机(1)][下级(1)]` 2 字节。
- 沿用现有告警链：单播直接上级 → 中继逐跳透传 → 井上显示。井上自身扫频无上级，按惯例不上行。
- **每次扫频成功都上报 LINK_RESTORE**（去掉"仅曾报死才报"的故障缓存命中门槛，仍顺带清缓存）。

### 现状关键事实
- 正常工作态 = NODE_LINKED；GIVEUP/LINKED 当前都转 NODE_LINKED（`app_node_fsm.c:262-274`），GIVEUP 清理在 `_abandon_scan`。
- 当前 `SCAN_WAIT_1010_TIMEOUT_MS = 3800+14700+4000+30000 = 52500`（4 项未逐项取整）。
- 底层：BIT=200ms、REPLY_STEP=300ms、UNDERGROUND=49、COUNT=9、DWELL_BITS=2 → SWEEP_SESSION=3800、SCAN_1010_WAVE_MS=ceil(3800)=4000、SCAN_HANDSHAKE_FRAME_MS=ceil(64×200)=13000。
- 现成上报 API：`app_msg_send_report_downlink_fail(dn)` / `..._restore(dn)`（`app_msg_send.c:319-329`）→ 单播上级、强制 UPLINK、暂存泵发。
- 触发模式：`app_scan_on_freq_pair_accepted` 调 `app_link_notify_downstream_relinked` 置标志 → `app_link_enter` 消费（`app_link.c:625-642`，现仅故障缓存命中才报 restore）。
- LINK_FAIL 转发学习故障缓存、LINK_RESTORE 转发清缓存（`app_frame_handler.c:403-419`）——复用后自动接入该机制。
- 成功/失败互斥，各只发 1 帧，**无单缓冲竞争**，无需跟随帧。

---

## A. 扫频重试/超时模型（app_scan.h / app_scan.c）

### A1. 等 1010 窗口 = 53000（app_scan.h）
新增最坏时隙取整宏，重写 `SCAN_WAIT_1010_TIMEOUT_MS`（现 L59-62）为 6 项和：
```c
/* 最坏节点时隙向上取整整秒：49×300=14700 → 15000 */
#define SCAN_WORST_SLOT_MS  (((BSW_NODE_ADDR_UNDERGROUND * BSW_NODE_REPLY_STEP_MS + 999U) / 1000U) * 1000U)

/* 6 项最坏值之和，逐项向上取整整秒（4000+15000+4000+4000+13000+13000=53000）：
 * ① 扫频时差 ceil(会话)=SCAN_1010_WAVE_MS  ② 最坏时隙 SCAN_WORST_SLOT_MS
 * ③ 1010 波形持续 SCAN_1010_WAVE_MS        ④ 等 1010 发完 SCAN_1010_TAIL_MS
 * ⑤ 我方回复帧 SCAN_HANDSHAKE_FRAME_MS     ⑥ 对方回复帧 SCAN_HANDSHAKE_FRAME_MS */
#define SCAN_WAIT_1010_TIMEOUT_MS  (SCAN_1010_WAVE_MS + SCAN_WORST_SLOT_MS + \
                                    SCAN_1010_WAVE_MS + SCAN_1010_TAIL_MS + \
                                    SCAN_HANDSHAKE_FRAME_MS + SCAN_HANDSHAKE_FRAME_MS)
```
①扫频时差取整恰等于 SCAN_1010_WAVE_MS（其定义即 ceil(SWEEP_SESSION)），复用保持单一来源。
更新该宏注释（L48-58）：删旧"4 项 52500"推导，改述 6 项 53000；保留"只在 WAIT_1010 生效、握手段独立计时"。
`SCAN_HANDSHAKE_TOTAL_TIMEOUT_MS`（L73-75）保留（监听侧仍引用）。

### A2. 删大循环（app_scan.h / app_scan.c）
- app_scan.h：删 `SCAN_MAX_BIG_LOOPS`（L80-81）；`SCAN_MAX_SMALL_LOOPS` 注释（L77）"每个大循环内"→"每次扫频会话"；文件头（L17-18）与 `app_scan_enter` 文档（L188 附近）去大循环描述，改"2 次小循环用尽 → GIVEUP（回 NODE_LINKED + 上报 LINK_FAIL），不自动重扫"。
- app_scan.c：
  - 删 `big_loop_count` 字段（L76）。
  - `_start_sweep_session`：删 `big_loop_count++`（L138），保留 `small_loop_count=0`（L139）；更新注释。
  - `app_scan_enter`：删 `big_loop_count=0`（L163）及注释（L156-162）。
  - `_small_loop_failed`（L270-294）：删 `if (big_loop_count < SCAN_MAX_BIG_LOOPS){...}` 整段（L280-290）；小循环用尽直接 `_abandon_scan(); return SCAN_EVENT_GIVEUP;`。更新注释（L255-268）。
  - 文件头注释（L1-20）同步去大循环升级描述。

### A3. 失败通告（app_scan.c）
`_abandon_scan`（L304-324，两 GIVEUP 出口共用）末尾加 `app_link_notify_scan_gave_up();`（已 include app_link.h）。更新注释。
成功路径不改：`app_scan_on_freq_pair_accepted`（L564）已调 `app_link_notify_downstream_relinked`。

---

## B. 上报触发（app_link.h / app_link.c）——复用现有帧与 API

### B1. 失败标志与通告
- app_link.c s_ctx 加 `bool scan_gave_up;`（L127 `downstream_relinked` 旁）。
- 新增 `void app_link_notify_scan_gave_up(void)`（仿 L740-744 置标志）；app_link.h L138 旁声明。

### B2. app_link_enter 消费（L625-642 区域）
**失败**（GIVEUP，单帧）新增块：
```c
if (s_ctx.scan_gave_up) {
    s_ctx.scan_gave_up = false;
    if (app_node_fsm_is_relay() && bsw_node_id_has_downstream())
        (void)app_msg_send_report_downlink_fail(bsw_node_id_get_downstream());
}
```
**成功**（每次扫频成功都报 LINK_RESTORE）：改现有 `if (s_ctx.downstream_relinked)` 块——
保留 `is_relay() && has_downstream()` 门禁与故障缓存清除（命中则 clear_match），
把 `app_msg_send_report_downlink_restore(dn)` 移出故障命中 if，改为**无条件调用**：
```c
if (s_ctx.downstream_relinked) {
    s_ctx.downstream_relinked = false;
    if (app_node_fsm_is_relay() && bsw_node_id_has_downstream()) {
        uint8_t dn = bsw_node_id_get_downstream();
        uint8_t fn = 0U, fd = 0U;
        if (app_link_fault_cache_get(&fn, &fd) && (fn == bsw_node_id_get()) && (fd == dn))
            app_link_fault_cache_clear_match(fn, fd);   /* 顺带清缓存 */
        (void)app_msg_send_report_downlink_restore(dn); /* 每次成功都上报 */
    }
}
```
更新该块注释（L623-624）：从"若曾报死才报"改为"每次扫频建链成功都报 LINK_RESTORE，顺带清故障缓存"。

---

## 不改动（复用现有）
bsw_proto.h/.c（枚举/载荷宏/查表）、app_msg_send.h/.c（report API）、app_frame_handler.c（handler 表/转发/故障缓存）、app_remote_cmd.c（井上显示）——LINK_FAIL/LINK_RESTORE 全链路已就绪。监听侧 app_scan_listen 重试模型本轮不动。

## 验证
1. Keil 编译 0E0W：`Start-Process -FilePath "D:\Keil5\UV4\UV4.exe" -ArgumentList '-b','D:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx','-o','<Temp日志>' -Wait -PassThru` 取 ExitCode。
2. 静态数值核对：SCAN_WAIT_1010_TIMEOUT_MS=53000、SCAN_WORST_SLOT_MS=15000。
3. Grep 确认无残留 `SCAN_MAX_BIG_LOOPS` / `big_loop_count`。
4. 路径走查：GIVEUP→_abandon_scan→notify_scan_gave_up→NODE_LINKED→app_link_enter→report_downlink_fail→单播上级→逐跳学习故障缓存→井上"LINK FAIL"；成功→downstream_relinked→无条件 report_downlink_restore→逐跳清缓存→井上"LINK RESTORE"。