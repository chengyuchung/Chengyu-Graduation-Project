# 实时监控页视觉升级：极简深度轨 + 高级感精修

## Context（为什么做）

用户认为「实时监控」页不够美观高级，左侧井筒示意图的节点图画标志（现源码为地层色带/井架/套管剖面/仪器短节金属盒+LED+小屏，比截图更厚重）太丑、"还不如不要"。经确认用户选择：**保留左侧面板但整体重画为「极简深度轨」**，并顺带把数据卡片/节点表/排版精修得更高级。目标：干净、现代、有质感的深色仪表盘，去掉一切厚重工程图画，但保留深度拓扑与点击选节点联动。

约束：Qt6 Widgets、深色主题、不引新依赖；**保留 WellboreView 公开 API 与信号**，使 mainwindow 约 20 处调用点零改动；不改固件。

## 推荐方案

### 1. 极简深度轨 — 重画 `wellboreview.cpp` paintEvent (L149-477)

删除旧绘制段：背景网格/5 层地质色带+纹理+标签/地表混凝土/A 型井架/井口法兰/水泥环+套管+流体+油管+接箍+井底塞 (约 L174-358)，以及旧 `drawNode` 仪器短节 (L384-477)。保留控件骨架与 API。

新画法（单色冷调、留白、发光点）：
- 背景：竖渐变 `#0b1220 → #0a0f1e`，无网格无地层。
- 脊柱：x=72、宽 3 的竖渐变细线 `#1e3a5f → #38bdf8 → #1e3a5f`；topY=40、botY=h-28。节点 0 置顶，其余 y 按 `depth/totalDepth` 线性映射（语义不变）。
- 深度刻度：x=56，5 主刻度 9px `#64748b` 右对齐 + 副刻度 `#1e293b`，替代旧 15 格描边标尺。
- 节点行：脊柱上状态圆点 r5（径向光晕 α90→0 + 核 lighter(130)；休眠`#94a3b8`/在线`#4ade80`/告警`#f87171`）→ 细横线至 x=96 → 名称 12px 粗 `#f1f5f9` + 地址 9px `#64748b` → 右侧状态胶囊 h16 r8（底=状态色 α28、边 α90、字 9px）。
- 选中态：整行底 `#38bdf8` α18 + 左 3px 强调条 + 点外环 `#38bdf8`（替代旧橙环）。
- 命中：`m_nodeRects[i] = QRect(8, y-14, w-16, 28)` 整行可点。
- **保留不变**：`setNodeCount/setTotalDepth/setNodeDepth/setNodeInfo/setSelectedIndex`、信号 `nodeClicked`、`nodeName/nodeInfo`（表格/下拉框数据源）、`minimumSize(320,460)`、mousePress/mouseMove 命中逻辑。

### 2. 高级感精修 — `main.cpp` QSS (L9-273)

- `#panel`：玻璃渐变 `rgba(30,58,110,60) → rgba(11,21,38,120)`、边 `rgba(125,211,252,40)`、圆角 12。
- `QGroupBox`：底 `#0f1b31`、边 `#1c3357`、圆角 12、padding 12；title 11px `#94a3b8`（弱化标题、突出内容）。
- 大数字 `numTemp/numPress/numBatt`：30px → 34px，字重保持 bold。
- `QTableWidget`：gridline 透明、去外边框、选中行 `rgba(56,189,248,60)`；`QHeaderView::section` 透明底、字 `#64748b` 11px、仅留底边。
- `QProgressBar`：高 10、圆角 5（更纤细）。

### 3. 卡片/表格/火花线 — `mainwindow.cpp`

- `refreshSparkLines` (约 L1644-1645)：手绘色 `#ff9800/#29b6f6` → `#fb923c/#38bdf8`，与 QSS 大数字强调色统一。
- `refreshNodeTable` (L1578-1626)：状态列改 `setCellWidget` 状态胶囊 QLabel（设 `WA_TransparentForMouseEvents` 保证 cellClicked 仍触发），去掉 "● " 前缀；颜色沿用 `#f87171/#4ade80/#94a3b8/#64748b`。
- `buildMonitorPage` (L326-474)：卡片行/卡片内 spacing 12、内边距 14；三卡片 `setObjectName("card")` 共用新玻璃规则；其余布局与 splitter 3:2 不变。

## 关键文件

- `04_QT/wellboreview.cpp`（paintEvent 重画，核心）
- `04_QT/main.cpp`（QSS 精修）
- `04_QT/mainwindow.cpp`（火花线配色 / 状态胶囊 / 卡片间距）
- `04_QT/wellboreview.h`（预计无需改，API 保留）

## 验证

1. 构建：`& "D:\QT\Tools\CMake_64\bin\cmake.exe" --build "D:\work_code\BFSK_Demodulation\04_QT\build"`（PATH 需含 mingw1310_64/Ninja/Qt6.12.0 bin），期望 0 error。
2. 运行 `build/BFSK_SerialTool.exe`，观察监控页：
   - 深度轨↔节点表↔节点下拉框 三向选中联动正常；点击轨行能切换卡片。
   - 状态色在 轨圆点/表格胶囊/卡片 三处一致；无旧地层/井架/仪器盒残留。
   - 火花线与大数字同色；状态胶囊不拦截表格行点击；缩窗无绘制残影。