# 04_QT 上位机与当前固件协议对齐

## Summary

上位机（04_QT，Qt6 Widgets + SerialPort + Charts，MinGW/ninja 构建）仍按**旧固件**协议实现：
底节地址 14、节点数上限 14、压力单位 0.01MPa、频点整数 Hz、超时预算按 BIT=40ms 旧值。
当前固件（02_MCU_Code）已演进为：地址 0..49（底节 49）、压力 kPa、频点 0.1Hz 小数格式、
BIT=200ms（帧空中时长数十秒）、新增噪声监测命令 n。逐项对齐如下，共 5 个源文件改动。

## 现状分析（固件事实，均已从代码核实）

### 地址模型（bsw_node_id.h L35-50）
- 0=井上，49(0x31)=井下底节，1..48=中继，0x7F=广播（仅握手），0xFF=未知哨兵。
- 最大单播地址 49 → 节点总数上限 50。中继按距井上跳数顺序编号 1..N（id 命令约定）。

### 串口命令（app_remote_cmd.c _parse_line L317-432）
- v=本机版本回显；t/b/f[ 节点0..49]=温压/电池/频点查询；s[ 节点]=扫频；
  h=全链路心跳（固定查底节49）；id <0..49>=写地址重启生效；n=噪声监测开关；?=帮助。
- 行结束符：'\r' 或 '\n' 均可（L526）→ Qt sendCommand 补 '\n' 兼容，无需改。
- 帮助回显（L425）：`CMD: v=local ver t|b|f|s[ <node 0..49>] h=full-link heartbeat id=<0..49> n=noise mon ?=help`

### 日志行格式（app_remote_cmd.c）
- L334 `VERSION src=%u sw=%u hw=%u`
- L458 `TEMPPRESS src=%u temp=%d press=%u kPa`（temp 0.01℃；press **kPa**，uint16；
  来源 app_sensor.c L105 Pa→kPa、app_frame_handler.c L630）
- L466 `BATTERY src=%u pct=%u%%`
- L482 `FREQ src=%u up=%u.%uHz,%u.%uHz dn=%u.%uHz,%u.%uHz`（**0.1Hz 单位拆整数.小数打印**）
- L493 `HEARTBEAT OK src=%u full link alive`；L499 `HEARTBEAT ALIVE src=%u hop ok`
- L565/574 `LINK FAIL/RESTORE between node %u and %u`
- L295 `NOISE node=%u rms_sq=%lu thr=%u BUSY|QUIET`；L391/407 `NOISE monitor ON (interval 1000ms)` / `NOISE monitor OFF`
- app_link.c L461/895/1092/1122 `[LINK] WARN: ...` / `[LINK] surface query answer timeout, command unlocked` /
  `[LINK] heartbeat: first-hop alive timeout, ...`（Qt 已归一化为 LinkFail(0,1)，保留）

### 定时预算（app_link.c L71-116；BIT=200ms，mcal_syscfg.h L45 = 4×1000×10/200）
- LBT_MAX = 13×BIT = 2600ms
- SHORT_AIR = 12×8×BIT = 19200ms → SHORT_TX = 21800ms
- DATA_AIR = 26×8×BIT = 41600ms → DATA_TX = 44200ms
- BASE_MARGIN = 75×BIT = 15000ms；HOP_SAFETY = 40×BIT = 8000ms
- HOP_ALIVE_TIMEOUT = 2×SHORT_TX + HOP_SAFETY = 51600ms（井上首跳 ALIVE 时限）
- 井上应答超时（L786/796/801，depth=目标地址）：
  心跳 (3D−1)×SHORT_TX + BASE；控制 D×SHORT_TX + BASE；查询 D×(SHORT_TX+DATA_TX) + BASE。

### Qt 现状差距（逐条）
| # | 位置 | 现状 | 应为 |
|---|------|------|------|
| G1 | protocolparser.cpp L65 FREQ 正则 | `up=(\d+),(\d+)` 整数 | 小数+Hz 后缀，0.1Hz 精度；现正则**完全不匹配**→频点恒 0 |
| G2 | protocolparser.h L76 pressMPa() | pressRaw/100（当作0.01MPa） | pressRaw/1000（kPa→MPa），现值**偏大10倍** |
| G3 | 无 NOISE 解析/无 n 按钮 | Unknown 仅落日志 | 新增 Noise 类型 + 命令页开关按钮与状态标签 |
| G4 | mainwindow.cpp protoAddrOf L218 | 底节=14 | 49 |
| G5 | updateNodeBySrc L1617 | src==14→底节 | src==49 |
| G6 | onSendHeartbeat L1271 | expectSrc=14 | 49 |
| G7 | timeoutForCmd L1314 | src>=14 判底节 | src>=49 |
| G8 | m_addrSpin L619 / 标签 L633 | 0..14 | 0..49 |
| G9 | m_nodeCountSpin L664 / wellboreview.cpp L45 | 2..14 | 2..50 |
| G10 | loadSamples L832 / onBrowseDataDir L1849 | i<14 | i<50 |
| G11 | 超时常量 L168-173 | 4020/9140/3000/10000（BIT≈40ms 旧值） | 21800/44200/15000/51600 |
| G12 | formatFreq L896 | 整数 Hz | 0.1Hz 单位换算显示 |
| G13 | 各处注释/头文件 doc | 旧格式（id 1..14、h=help、0.01MPa、整数Hz） | 同步更新 |
| G14 | [LINK] WARN/timeout 行 | Unknown 仅日志 | 归入 Error 上状态栏（首跳 timeout 特例保留 LinkFail） |

## 改动计划（逐文件 what/why/how）

### 1. protocolparser.h
- what：doc 注释块更新为当前格式；QueryResult 增 `Type::Noise`；pressRaw 注释改 kPa；
  `pressMPa()` 改 `pressRaw/1000.0`；FREQ 四字段注释改"0.1Hz 单位（deciHz）"（字段名/类型 quint16 不变）；
  新增噪声字段 `quint8 noiseNode; quint32 noiseRmsSq; quint32 noiseThr; bool noiseBusy; int noiseSwitch=-1;`
  （noiseSwitch：-1=非开关行，0=OFF，1=ON）。
- why：G1/G2/G3/G13。单位与格式是解析正确性的根。
- how：直接编辑；tempCelsius() 不变（0.01℃ 一致）。

### 2. protocolparser.cpp
- what：
  a) FREQ 正则改 `up=(\d+)\.(\d+)Hz,(\d+)\.(\d+)Hz\s+dn=(\d+)\.(\d+)Hz,(\d+)\.(\d+)Hz`，
     每对合并 `整数×10+小数` 存 quint16 deciHz。
  b) 新增 NOISE 分支（置于 ALARM 之前）：`NOISE monitor ON`→Noise(noiseSwitch=1)；
     `NOISE monitor OFF`→Noise(noiseSwitch=0)；`NOISE node=` 用正则
     `node=(\d+)\s+rms_sq=(\d+)\s+thr=(\d+)\s+(BUSY|QUIET)` 填字段。
  c) 首跳 timeout 特例之后增通用 `[LINK]` 前缀→Type::Error（message=整行），上状态栏。
  d) TEMPPRESS 正则不变（尾部 " kPa" 自然忽略），注释更新。
- why：G1/G3/G14。
- how：直接编辑；src 通用提取、VERSION/BATTERY/HEARTBEAT/LINK/CMD/OK/ERR 分支均已匹配，不动。

### 3. mainwindow.h
- what：增 `QPushButton *m_btnNoise; QLabel *m_noiseLabel;` 与槽 `onSendNoise()`；
  formatFreq 参数注释改 deciHz；NodeData 频点字段注释改 0.1Hz；m_targetCombo 注释改"底节49/中继1~48"。
- why：G3/G13。

### 4. mainwindow.cpp
- what：
  a) 匿名 namespace 增 `constexpr int kProtoAddrBottom = 49; constexpr int kNodeCountMax = 50;`；
     超时常量改 kShortFrameTxMs=21800、kDataFrameTxMs=44200、kBaseMarginMs=15000、
     kFirstHopAliveMs=51600（注释引 app_link.c 对应宏）；kHostMarginMs=2000、kVersionTimeoutMs=2000 保留。
  b) protoAddrOf 末端返回 kProtoAddrBottom；注释更新。
  c) buildCommandPage：m_addrSpin setRange(0,49)、标签"地址(0~49):"；
     新增 m_btnNoise("噪声监测 (n)") 与 m_noiseLabel（初始"--"），加入 cmdLayout，connect onSendNoise。
  d) buildSettingsPage：m_nodeCountSpin setRange(2, kNodeCountMax)。
  e) loadSamples / onBrowseDataDir 循环上界改 kNodeCountMax。
  f) formatFreq(quint16 dhz)：0→"--"；kHz→dhz/10000.0 'f',4；Hz→dhz/10.0 'f',1。
  g) onSendHeartbeat expectSrc 改 kProtoAddrBottom；timeoutForCmd `src>=49` 判底节。
  h) updateNodeBySrc：src==kProtoAddrBottom→末端；中继注释 1~48。
  i) handleResult Freq 分支 info 字符串用 dhz/10.0 'f',1 显示；
     新增 Noise 分支：noiseSwitch>=0 → 标签"噪声监测: 开/关"；采样行 →
     标签"rms_sq=%1 thr=%2 %3"（BUSY 红/QUIET 绿可选，最简用文本）+ statusBar。
  j) onSendNoise() { sendLine("n"); }（无端到端回复，不登记凭据）。
- why：G4~G12/G14。
- how：直接编辑；超时公式结构不变（主机按真实链深 H=nodeCount−1 估算，比固件地址上界更紧，
  属既有设计决策，仅更新每帧预算常量）。

### 5. wellboreview.h / wellboreview.cpp
- what：setNodeCount `qBound(2, count, 50)`；头文件注释"范围 2~50"。
- why：G9。nodeName/绘制逻辑与地址无关，不动。

## 假设与决策
1. 中继地址按跳数顺序 1..N（与固件 id 约定一致）；底节恒 49，与节点数无关。
2. 频点内部统一存 0.1Hz 整数（quint16 deciHz），保留固件分辨率；显示 Hz 1 位小数 / kHz 4 位小数。
3. 压力内部规范单位 MPa（kPa/1000）；**修复前落盘的 CSV 压力值偏大 10 倍，不做自动迁移**
   （避免重复缩放风险），在汇报中提示用户历史数据需自行甄别。
4. 主机超时保留"真实链深"设计，仅对齐每帧预算；kFirstHopAliveMs 与固件 HOP_ALIVE_TIMEOUT 一致
   （固件首跳诊断行先到则 LinkFail 清凭据，主机预警为兜底）。
5. 保留 ALARM msg= 旧解析分支（固件已不发，但属通用解析，无害）；保留 src=0xFF 旧固件兼容落底节。
6. serialmanager 补 '\n' 与固件 '\r'/'\n' 双兼容，已核实无需改。
7. 噪声 UI 最简：命令页一个开关按钮 + 一个状态标签，采样明细落原始日志。

## 验证
1. 构建：`cmake --build 04_QT/build`（MinGW ninja，工具链路径见 build/CMakeCache.txt），0 error。
2. 解析单测（临时文件放 %TEMP%，不进工作区）：g++ 编译 protocolparser.cpp + 测试 main，
   喂固件真实样例行断言：
   - `FREQ src=49 up=20.0Hz,25.5Hz dn=30.0Hz,35.5Hz` → upF0=200,upF1=255,dnF0=300,dnF1=355
   - `TEMPPRESS src=49 temp=2512 press=1013 kPa` → tempCelsius=25.12, pressMPa≈1.013
   - `NOISE node=0 rms_sq=1234 thr=50000 QUIET` → 字段正确
   - `NOISE monitor ON (interval 1000ms)` / `OFF` → noiseSwitch 1/0
   - `VERSION src=0 sw=20261201 hw=20250101`、`BATTERY src=3 pct=87%`、
     `HEARTBEAT OK src=49 ...`、`LINK FAIL between node 5 and 6`、`[LINK] WARN: ...`→Error
3. grep 核对：04_QT 源码中地址语境不再残留 14（底节）、节点上限 14、旧超时常量。
4. 汇报：改动清单 + 验证结果 + 历史 CSV 压力数据提示。
