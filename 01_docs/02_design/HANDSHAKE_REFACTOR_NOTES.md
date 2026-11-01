# BFSK 建链握手流程重构变更说明

## 1. 变更概述

本次重构将井下节点建链握手从**四次握手精简为三次握手**，彻底移除 ACK 往返链路：
建链完成不再依赖于扫频方回发的 `ASK_ACK`，改由 `LINKED` 阶段的首帧自然替代确认。

涉及模块：

- `APP/app_scan/app_scan.c/.h` —— 扫频方（主动扫频建链）
- `APP/app_scan_listen/app_scan_listen.c/.h` —— 监听方（被动监听建链）
- `APP/app_node_fsm/app_node_fsm.c/.h` —— 主状态机
- `APP/app_frame_handler/app_frame_handler.c` —— 握手帧统一分派

## 2. 状态机变更

### 2.1 主状态机（app_node_fsm）

主状态迁移骨架保持不变：

```
NODE_BOOT → NODE_SCAN_LISTEN ? NODE_SCAN → NODE_LINKED
                       （NODE_SLEEP / NODE_FAULT）
```

变更点：

- 原 `NODE_PRE_LINKED` 主状态已折叠进 `app_scan_listen` 的子状态，状态机只消费 `SCAN_LISTEN_EVENT_LINKED` 一个事件。
- 删除 ACK 相关接口：`app_node_fsm_on_ack_received()`。
- 删除 ACK 全链路处理分支。

### 2.2 扫频方子状态（app_scan.h）

| 旧子阶段 | 新子阶段 |
|---|---|
| `SCAN_PHASE_SWEEP` | `SCAN_PHASE_SWEEP`（不变） |
| `SCAN_PHASE_WAIT_REPLY` | `SCAN_PHASE_WAIT_REPLY`（不变） |
| `SCAN_PHASE_ACK_SENT`（单一，含发 ASK + 回 ACK） | `SCAN_PHASE_SEND_ASK_FREQ_PAIR` |
| （同上） | `SCAN_PHASE_WAIT_FREQ_PAIR` |
| `SCAN_PHASE_SEND_ACK`（回 ACK） | **删除** |

变更说明：原单一的 `SCAN_PHASE_ACK_SENT` 拆分为 `SEND_ASK_FREQ_PAIR` / `WAIT_FREQ_PAIR` 两个
独立子状态，与监听侧握手子状态对称对齐；`SEND_ACK` 子状态随三次握手精简被彻底删除。

新扫频方子阶段链：

```
SWEEP → WAIT_REPLY → SEND_ASK_FREQ_PAIR → WAIT_FREQ_PAIR →（LINKED）
```

### 2.3 监听方子状态（app_scan_listen.h）

| 旧子阶段 | 新子阶段 |
|---|---|
| `LISTEN_PHASE_SWEEP` | `LISTEN_PHASE_SWEEP`（不变） |
| `LISTEN_PHASE_QUIET_OBSERVE` | `LISTEN_PHASE_QUIET_OBSERVE`（不变） |
| `LISTEN_PHASE_SELF_REPLY` | `LISTEN_PHASE_SELF_REPLY`（不变） |
| `LISTEN_PHASE_WAIT_ASK_FREQ_PAIR` | `LISTEN_PHASE_WAIT_ASK_FREQ_PAIR`（不变） |
| `LISTEN_PHASE_WAIT_ACK`（等 ACK） | `LISTEN_PHASE_SEND_FREQ_PAIR`（**替代**） |

变更说明：`LISTEN_PHASE_WAIT_ACK` 由 `LISTEN_PHASE_SEND_FREQ_PAIR` 替代——
监听方回传 `FREQ_PAIR` 后等调制器发完，发完即上报 `LINKED`，不再等待扫频方 ACK。

新监听方子阶段链：

```
SWEEP → QUIET_OBSERVE → SELF_REPLY → WAIT_ASK_FREQ_PAIR → SEND_FREQ_PAIR →（LINKED）
```

### 2.4 握手时序（三次握手）

```
① 监听方发 1010 波形
② 扫频方发 ASK_FREQ_PAIR
③ 监听方回 FREQ_PAIR（发完即 LINKED）；扫频方收 FREQ_PAIR 即 LINKED
```

（原第 ④ 步扫频方回 ASK_ACK 已删除。）

## 3. 超时参数对照

### 3.1 监听方（app_scan_listen.h）

| 宏 | 旧值 | 新值 | 说明 |
|---|---:|---:|---|
| `LISTEN_QUIET_OBSERVE_MAX_MS` | 4000 | 4000 | 静默观察最大时长（不变） |
| `LISTEN_REPLY_DURATION_MS` | 1000 | 1000 | 1010 回应时长（不变） |
| `LISTEN_DEMOD_RX_TIMEOUT_MS` | 6000 | 6000 | 由 `LISTEN_ACK_TIMEOUT_MS` 改名，解调器单次收帧超时 |
| `LISTEN_WAIT_ASK_FREQ_PAIR_TIMEOUT_MS` | 6000 | **8000** | 等 ASK_FREQ_PAIR 收包窗口，上调覆盖 ASK 帧最坏传输 |
| `LISTEN_RESEND_1010_MAX_RETRY` | 1 | 1 | 由 `LISTEN_ACK_MAX_RETRY` 改名，1010 重发最大次数 |
| `LISTEN_SEND_FREQ_PAIR_TX_DONE_MAX_MS` | 4000 | **6000** | 等 FREQ_PAIR 发完兜底（按 5460ms 最坏转义帧长上调） |

### 3.2 扫频方（app_scan.h）

| 宏 | 旧值 | 新值 | 说明 |
|---|---:|---:|---|
| `SCAN_FREQ_DURATION_MS` | 40 | 40 | 单频点发送时长（不变） |
| `SCAN_WAIT_REPLY_TIMEOUT_MS` | 12000 | **13000** | 等 1010 波形总窗口，上调覆盖对端一轮应答 + 一次重发 |
| `SCAN_1010_TAIL_MS` | 1000 | 1000 | 等对端 1010 收尾（不变） |
| `SCAN_ASK_TX_DONE_MAX_MS` | 6000 | 6000 | 等 ASK_FREQ_PAIR 发完兜底（不变） |
| `SCAN_PEER_REPLY_TIMEOUT_MS` | 8000 | 8000 | 等 FREQ_PAIR 回复窗口（不变） |
| `SCAN_ASK_RESEND_MAX_RETRY` | 2 | 2 | 由 `SCAN_ACK_MAX_RETRY` 改名，ASK_FREQ_PAIR 重发最大次数 |
| `SWEEP_SESSION_TIMEOUT_MS` | 850 | 850 | 扫频会话时长（不变） |

## 4. 命名去 ACK 化对照

| 旧名（已删除） | 新名 |
|---|---|
| `LISTEN_ACK_TIMEOUT_MS` | `LISTEN_DEMOD_RX_TIMEOUT_MS` |
| `LISTEN_ACK_MAX_RETRY` | `LISTEN_RESEND_1010_MAX_RETRY` |
| `SCAN_ACK_MAX_RETRY` | `SCAN_ASK_RESEND_MAX_RETRY` |
| `ack_retry_count` | `resend_1010_count` |
| `scan_ack_retry_count` | `scan_ask_resend_count` |
| `_restart_ack_demod` | `_restart_rx_demod` |

## 5. 删除的接口 / 函数 / 分支

- `app_node_fsm_on_ack_received()`（主状态机 ACK 回调）
- 帧处理层 `_handle_ask_ack()` 的握手期分支（保留常规通信期合法处理）
- 扫频方 `SCAN_PHASE_SEND_ACK` 子状态及回 ACK 相关逻辑
- 监听方 `LISTEN_PHASE_WAIT_ACK` 子状态及全链路 ACK 相关 API

## 6. 帧长与兜底推导

- 握手帧 payload 恒 4 字节（`f0_hz[2] + f1_hz[2]`，小端）。
- 无转义帧长：11 字节 = 88 bit × 40ms ≈ 3540ms。
- 最坏转义帧长：17 字节 = 136 bit × 40ms = **5460ms**。
- 所有等 TX 回 IDLE 的兜底窗口均 ≥ 6000ms，大于 5460ms 最坏转义帧长，
  即使调制器周期任务未接线导致 `get_state()` 永不回 IDLE，握手也不会卡死。

## 7. 验证

- 单元测试：[tests/test_handshake_sim.py](../tests/test_handshake_sim.py)，5 个用例全部通过。
- 覆盖场景：正常三次握手 happy path、扫频方 WAIT_REPLY 超时 GIVEUP、
  监听方重发 1010 后回退 SWEEP、扫频方重发 ASK 两次后 GIVEUP、
  最坏转义帧长小于 TX-done 兜底。

运行方式：

```bash
py tests/test_handshake_sim.py
# 或
py -m unittest discover -s tests -p "test_*.py"
```