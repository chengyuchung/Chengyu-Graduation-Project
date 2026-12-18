# 04_QT 上位机联调审计与修复计划

日期：2026-12-18
范围：`04_QT`（BFSK_SerialTool，Qt 6.12 Widgets/SerialPort/Charts）与 `02_MCU_Code` 当前固件（含审计修复 Fix1~7 后）的串口联调兼容性。
方法：双侧全量读码 + 逐项交叉核对（串口参数 / 命令字符 / 响应解析 / 超时预算 / 地址模型 / 日志前缀兼容性），Qt 工程基线编译验证。

**用户确认（2026-12-18）**：QFix1 采用方案 A（改 Qt 侧）；实施范围 QFix1~4（P1+P2），QFix5（P3）暂缓。
**状态：QFix1~4 已实施并编译验证通过（见文末实施记录）。**

---

## 一、审计结论总览

### 1.1 已验证兼容项（无需改动）

| # | 核对项 | 上位机侧 | 固件侧 | 结论 |
|---|--------|----------|--------|------|
| 1 | 串口参数 | 115200/8N1/无流控（serialmanager.cpp openPort，默认 115200） | mcal_init.c:24 `mcal_uart_init(UART_ID_DEBUG, 115200)`，8B/1停止/无校验 | 一致 |
| 2 | 行结束与粘包/半包 | 发送自动补 `\n`；接收按 `\n` 切行、剥 `\r`，残包留缓冲 | RX 以 `\r` 或 `\n` 为行终止（app_remote_cmd.c:569）；TX 统一 `\r\n` | 一致 |
| 3 | 命令字符 | v/t/b/f/s/h/n/id/?/depth | v/t/b/f/s/h/n/id/d/?（app_remote_cmd.c:344-474） | 除 depth 外一致（见 QFix1）；`id N` 带空格写法与 MCU 解析兼容 |
| 4 | 目标地址范围 | 0..49，底节固定 49 | BSW_NODE_ID_ADDR_MAX=49，UNDERGROUND=0x31 | 一致 |
| 5 | 响应串解析 | protocolparser.cpp 逐类型 startsWith+正则 | app_remote_cmd.c 回显：VERSION/TEMPPRESS/BATTERY/FREQ/HEARTBEAT OK\|ALIVE/LINK FAIL\|RESTORE/NOISE(采样+开关)/CMD/OK/ERR | 逐条匹配，含 `src=` 字段、temp 负数、press kPa 尾单位、FREQ 整数.小数拆印 |
| 6 | Fix7 日志前缀兼容 | [FRAME_HANDLER]/[TASK]/[MAIN] 行落 Unknown 仅进原始日志 | 业务回显由 app_remote_cmd 输出（无前缀）；[FRAME_HANDLER] 诊断行仅在中继/井下兜底路径出现 | 不破坏解析 |
| 7 | 首跳超时诊断行 | startsWith("[LINK] heartbeat: first-hop alive timeout") → 归一化 LinkFail(0,1) | app_link.c:1186 输出串完全一致 | 匹配 |
| 8 | 超时预算常量 | kShortFrameTxMs=21800 / kDataFrameTxMs=44200 / kBaseMarginMs=15000 / kFirstHopAliveMs=51600 | LBT_MAX=13×200=2600；SHORT_AIR=12×8×200=19200；DATA_AIR=26×8×200=41600；BASE_MARGIN=75×200=15000；HOP_ALIVE=2×21800+40×200=51600（app_link.c:85-125） | 逐项一致 |
| 9 | 超时公式 | 心跳 (3D-1)×短帧+余量；数据 D×(短帧+数据帧)+余量；另加 2s 主机余量 | app_link.c:826-846 同公式（无主机余量） | 一致且上位机略宽，不会先于固件误超时 |
| 10 | 地址↔索引映射 | protoAddrOf/chainPosOf/updateNodeBySrc：0=井上、49=底节取 count-1、中继地址=索引 | bsw_node_id.h 地址模型 | 一致 |
| 11 | 日志缓冲 | 最长接收行 < 128B | bsw_log buf=128；最长行（CMD 帮助 ~110 字符）不截断 | 安全 |
| 12 | 编译 | Qt6.12.0/MinGW13.1/Ninja Release，`cmake --build` 通过（产物与源码同步） | — | 通过 |

### 1.2 问题清单（分级）

| 编号 | 级别 | 问题 | 影响 |
|------|------|------|------|
| QFix1 | P1 | depth 命令格式失配：Qt 发 `depth N`，MCU 只认 `d N` | 链深永远配不上，固件应答预算按 49 跳上界估算（数据查询≈54 分钟），期间井上禁止新发送（ERR link busy） |
| QFix2 | P2 | 电量查询固件故意不回包，Qt 仍登记长超时凭据 | 必超时且误报"链路可能断裂"；固件侧 ax_query_wait 空等整个预算才解锁 |
| QFix3 | P2 | 角色门控不全：Qt 仅禁 s/h，固件 t/b/f/n 也仅井上可用 | 接入中继/井下时点查询/噪声按钮必收 ERR |
| QFix4 | P2 | v 命令凭据 expectSrc 硬编码 0 | 接入非井上节点时本地回显 src≠0 → 凭据不结算 → 2s 假超时告警 |
| QFix5 | P3（可选） | `NOISE WARN adc enable failed` 被当采样行解析 | 标签误显示 rms_sq=0 thr=0 QUIET |

---

## 二、修复项

### QFix1（P1）depth 命令格式失配

**证据**
- Qt 发送：[mainwindow.cpp:1338](file:///D:/work_code/BFSK_Demodulation/04_QT/mainwindow.cpp#L1338)（开串口时）与 [mainwindow.cpp:1821](file:///D:/work_code/BFSK_Demodulation/04_QT/mainwindow.cpp#L1821)（节点数变化时）均为 `sendLine(QStringLiteral("depth %1")...)`。
- MCU 解析：[app_remote_cmd.c:447-465](file:///D:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L447-L465) 'd' 分支调 `_parse_target_arg(s_line_buf + 1)`。对 "depth 3"，buf+1="epth 3"，首字符非数字 → 返回 UNKNOWN(0xFF) → 回 `ERR depth arg 1..49`。
- 后果链：[app_link.c:726](file:///D:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L726) `s_chain_depth` 保持 49 → [app_link.c:807-849](file:///D:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L807-L849) 应答预算按 49 跳估算（数据查询 49×66000+15000≈54 分钟）→ [app_link.c:756-759](file:///D:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_link/app_link.c#L756-L759) `ax_query_wait` 期间拒收新发送（"ERR link busy"）。与 QFix2 叠加：点一次电量查询后井上被阻塞约 54 分钟。

**改动（二选一，待用户确认）**
- 方案 A（推荐，仅改 Qt，2 行）：两处 `"depth %1"` 改为 `"d %1"`，与固件帮助文本 `d=<1..49> chain depth` 一致。无需重新烧录固件。
- 方案 B（改 MCU）：'d' 分支在解析参数前兼容跳过可选 "epth" 关键字（同时接受 `d N` 与 `depth N`），与 app_link.h "由上位机 depth 命令告知" 的注释意图一致；需全量重编译 0 错 0 警并重新烧录井上节点。

**验证**：开串口后日志应出现 `DEPTH chain=N`（而非 ERR）；节点数变化后重发 likewise；固件侧 s_chain_depth 生效（应答预算按真实跳数）。

### QFix2（P2）电量查询：禁用按钮，避免误导性超时告警

**证据**
- 固件 [app_frame_handler.c:657-668](file:///D:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_frame_handler/app_frame_handler.c#L657-L668)：`_handle_query_battery` 故意不回任何帧（采集未接线，防虚假电量），仅打印 `[FRAME_HANDLER] WARN battery query: source not wired, no reply`。
- Qt [mainwindow.cpp:1353](file:///D:/work_code/BFSK_Demodulation/04_QT/mainwindow.cpp#L1353) `onSendBattery` 仍发 `b N` 并登记凭据 → 必超时 → [mainwindow.cpp:1916-1919](file:///D:/work_code/BFSK_Demodulation/04_QT/mainwindow.cpp#L1916-L1919) 告警"链路可能断裂，建议重发或执行心跳排查"，误导运维。

**改动（Qt 侧）**
- buildCommandPage 中禁用 `m_btnBattery`，tooltip："固件电量采集未接线，暂不支持查询（硬件就绪后启用）"。
- 保留 onSendBattery 槽与解析分支（硬件就绪后一行恢复）；曲线页电量图与 CSV 电量列保留（无数据即空）。

**验证**：按钮灰显不可点；不再产生 b 命令与假超时告警。

### QFix3（P2）角色门控补全：非井上接入禁用 t/f/n

**证据**
- 固件角色门控：t/b/f（[app_remote_cmd.c:371](file:///D:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L371)）、s（:393）、n（:404）、d（:450）均仅井上可用；v/id/? 全节点可用。
- Qt [refreshLocalAccessUi](file:///D:/work_code/BFSK_Demodulation/04_QT/mainwindow.cpp#L1431-L1456) 仅禁用 s/h。

**改动（Qt 侧）**
- `refreshLocalAccessUi` 中 `!surface` 时同时禁用 `m_btnTempPress`/`m_btnFreq`/`m_btnNoise`（tooltip 同 s/h 风格："井上编排命令，仅接入井上节点(地址0)时可用"）；`m_btnBattery` 按 QFix2 恒禁用。
- v/id/? 保持全节点可用。

**验证**：localAddr≠0 时 t/f/n/s/h 灰显；localAddr=0 时 t/f/n/s/h 恢复（b 仍灰）。

### QFix4（P2）v 命令凭据不按 src 匹配

**证据**
- [mainwindow.cpp:1351](file:///D:/work_code/BFSK_Demodulation/04_QT/mainwindow.cpp#L1351) `onSendVersion` 硬编码 expectSrc=0；固件 v 为本地回显，`VERSION src=本机地址`（[app_remote_cmd.c:352-362](file:///D:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L352-L362)）。
- localAddr≠0 时回显 src≠0 → [settlePending](file:///D:/work_code/BFSK_Demodulation/04_QT/mainwindow.cpp#L1491-L1504) 匹配失败 → 2s 假超时（数据其实已正常显示）。

**改动（Qt 侧）**
- `onSendVersion` 的 expectSrc 改为 `0xFF`（v 是本地回显，无无线往返，不按 src 匹配），注释说明。

**验证**：任意 localAddr 下 v 均即时结算 RTT，无假超时。

### QFix5（P3，可选）NOISE WARN 行归入 Error

**证据**
- 固件 [app_remote_cmd.c:286](file:///D:/work_code/BFSK_Demodulation/02_MCU_Code/APP/app_remote_cmd/app_remote_cmd.c#L286) `NOISE WARN adc enable failed, retry later`。
- Qt protocolparser.cpp 通用 NOISE 分支正则不匹配 → 字段全 0 → 标签误显示 "rms_sq=0 thr=0 QUIET"。

**改动（Qt 侧）**
- 在通用 NOISE 分支前增加 `startsWith("NOISE WARN")` → Type::Error（上状态栏，不更新采样标签）。

**验证**：ADC 启动失败时状态栏显示 WARN 原文，噪声标签不被污染。

---

## 三、Verification

1. Qt 全量编译：`D:\QT\Tools\CMake_64\bin\cmake.exe --build 04_QT\build`，0 错 0 警（基线已通过）。
2. 静态对照：本计划 §1.1 十二项兼容结论在改动后复核不回退；QFix1~5 逐项对照证据行确认改动落点。
3. （可选，需硬件）联调冒烟：开串口 → `DEPTH chain=N` 回显；v 即时结算；t 49 温压曲线落盘；h 全链路心跳/首跳 ALIVE；断链时 LINK FAIL 归因与凭据清除；localAddr≠0 时按钮门控正确。
4. 若选 QFix1 方案 B：MCU 全量重编译 0 错 0 警（UV4 命令行），并复核 'd' 分支对 `d N`/`depth N`/非法输入三类用例的解析。

## 四、风险与说明

- 方案 A 不改固件，零烧录风险；方案 B 语义更完整但需重新烧录井上节点。
- QFix2 禁用按钮是跟随固件当前 intentional 行为（电量采集未接线）；硬件就绪后需同步恢复固件回包与 Qt 按钮。
- parser 中 `ALARM msg=%u` 分支对当前固件为无害遗留（无对应输出），不在本次改动范围。
- 参数漂移三项（LBT 上限 2600ms / 仲裁确认窗 200ms / 解调 push 门槛 125ms）维持用户已确认现状，不动。

---

## 五、实施记录（2026-12-18）

全部改动位于 [mainwindow.cpp](file:///D:/work_code/BFSK_Demodulation/04_QT/mainwindow.cpp)，固件零改动：

| 修复 | 落点 | 内容 |
|------|------|------|
| QFix1 | onToggleOpen（:1341）、onNodeCountChanged（:1832） | `"depth %1"` → `"d %1"`，与固件 'd' 分支解析及帮助文本一致 |
| QFix2 | buildCommandPage（:628-630） | m_btnBattery 恒禁用 + tooltip 说明固件未接线；槽与解析分支保留待硬件就绪 |
| QFix3 | refreshLocalAccessUi（:1437-1451） | !surface 时同时禁用 t/f/n（连同原有 s/h），tooltip 统一；v/id/? 全节点可用 |
| QFix4 | onSendVersion（:1354-1355） | expectSrc 0 → 0xFF（本地回显不按 src 匹配） |

验证结果：
1. 全工程 grep 无残留 `QStringLiteral("depth` 命令串。
2. `cmake --build 04_QT\build`：MOC + mainwindow.cpp 编译 + BFSK_SerialTool.exe 链接，退出码 0，0 错 0 警。
3. 四处改动落点逐行复核无误；refreshLocalAccessUi 不会重新启用 b 按钮（仅操作 t/f/n/s/h）。
4. 硬件在环冒烟（§三.3）待用户具备条件时执行。