# BFSK_Demodulation —— EM-MWD 井下测量 BFSK 通信系统

> 本仓库是一套面向 **EM-MWD（电磁随钻测量）** 的井下无线测量通信系统完整资料集：
> 节点固件（STM32）、硬件原理图、Qt 上位机、仿真测试与设计文档。
> 协议细节以 [01_docs](./01_docs) 下的设计文档与代码头文件为准；文档与代码冲突时以代码为准。

---

## 1. 项目概述

井上主机、多级中继与井下底节沿同一根金属钻杆/油管柱串联，
整根管柱是一根**连续、无差别、共享的导电总线**。节点之间通过 **BFSK（二进制频移键控）** 在这根总线上做
**半双工、逐跳点对点**通信，完成：

- **无信道冷启动建链**：主动扫频 → 被动监听 → 频对决选 → 物理握手（频对匹配即寻址）；
- **常规通信**：温压/电池/频点查询、控制命令、告警上报、心跳确认与断链自愈；
- **频点与邻居地址 Flash 持久化**：掉电后免扫频快速恢复。

**同一份固件三种角色**：节点角色由本机地址决定（见 `bsw_node_id.h`），地址越小越靠井上：

| 地址 | 角色 |
|------|------|
| `0x0` | 井上主机（地面站） |
| `0x1 ~ 0xD` | 中继 1 ~ 中继 13 |
| `0xE` | 井下底节（终端） |
| `0xF` | 广播地址（仅握手期使用） |

### 1.1 硬件与工具链

| 项目 | 说明 |
|------|------|
| MCU | STM32L476（Cortex-M4） |
| RTOS | FreeRTOS（CMSIS-RTOS v1 封装） |
| 载波发生 | AD9833 DDS（SPI1，MCLK 25 MHz，FSYNC = PC4），FREQ0/FREQ1 切换实现 BFSK 调制 |
| 信号采集 | ADC1 @ 10 kHz DMA 循环采样（TIM6 10 μs TRGO 触发） |
| 解调测频 | TIM1 输入捕获（跳变间隔 Δt → 频率 → bit） |
| 传感器 | DS18B20 温度（1-Wire）、BMP280 气压（I2C1，地址 0x76） |
| 电源控制 | 继电器 5V 母线（PA12）、功放电源（PC8），见 `bsw_power_ctrl` |
| 调试串口 | USART1（`bsw_log` 输出 + 井上命令控制台输入） |
| 工程文件 | Keil MDK-ARM：`02_CodeProject/02_03_UnderGround/UnderGround/MDK-ARM/UnderGround.uvprojx` |

---

## 2. 仓库目录结构

```
BFSK_Demodulation/
├── 01_docs/          # 设计文档：需求规格（01_spec）与详细设计（02_design）
├── 02_CodeProject/   # STM32 节点固件工程（本 README 第 3~8 节）
├── 03_HwProject/     # 硬件工程（立创 EDA 专业版，.eprj2）
├── 04_QT/            # Qt6 上位机工具 BFSK_SerialTool（CMake 构建）
├── 05_Tests/         # Python 仿真回归测试（握手/查询回显状态机镜像）
└── 06_Paper/         # 论文素材：插图（SVG/PNG）与小论文
```

---

## 3. 固件工程目录（02_CodeProject）

```
02_CodeProject/
└── 02_03_UnderGround/                 # 节点固件工程（Keil）
    ├── APP/                           # 应用层：状态机、建链、帧业务、任务
    │   ├── app_main/                  #   启动编排（三层 init 聚合入口）
    │   ├── app_task/                  #   FreeRTOS 任务统一注册与创建
    │   ├── app_node_fsm/              #   节点主状态机（唯一主状态迁移负责人）
    │   ├── app_scan/                  #   主动扫频（NODE_SCAN 子状态机）
    │   ├── app_scan_listen/           #   被动监听 + 握手（NODE_SCAN_LISTEN 子状态机）
    │   ├── app_link/                  #   LINKED 常规通信流水线（解调→处理→调制）
    │   ├── app_frame_handler/         #   帧业务分派（查询/控制/告警/握手帧）
    │   ├── app_msg_send/              #   发送缓冲 + 心跳确认制投递保障
    │   ├── app_msg_receive/           #   接收会话管理（解调驱动 + 协议喂帧）
    │   ├── app_msg_freq/              #   频点表 + 频对权威源 + 唯一落盘口
    │   ├── app_freq_detector/         #   频率检测（ADC → Goertzel → FSM 事件）
    │   ├── app_sensor/                #   传感器聚合（温压快照）
    │   └── app_remote_cmd/            #   井上串口命令控制台
    ├── BSW/                           # 板级支撑层：协议、调制解调、外设驱动
    │   ├── bsw_proto/                 #   统一帧协议（打包/解包/CRC/位级收帧状态机）
    │   ├── bsw_bfsk_mod/              #   BFSK 调制器（功放时序 + 发前监听 LBT）
    │   ├── bsw_bfsk_demod/            #   BFSK 解调器（TIM1 IC → bit 流）
    │   ├── bsw_ad9833/                #   AD9833 DDS 驱动
    │   ├── bsw_adc_ringbuf/           #   ADC1 DMA 环形缓冲（512 点，400 点快照）
    │   ├── bsw_freq_analyzer/         #   19 路 Goertzel 窄带能量检测
    │   ├── bsw_freq_storage/          #   频对 + 邻居/本机地址 Flash 持久化
    │   ├── bsw_node_id/               #   节点地址（本机/上级/下级 + 应答槽时序）
    │   ├── bsw_power_ctrl/            #   电源通道控制（继电器/功放）
    │   ├── bsw_ds18b20/  bsw_bmp280/  #   温度/气压传感器驱动
    │   ├── bsw_led/  bsw_log/         #   LED 状态指示 / 串口日志
    │   ├── bsw_version/               #   版本信息（YYYYMMDD 日期格式）
    │   └── bsw_init/                  #   BSW 层初始化聚合
    ├── MCAL/                          # 微控制器抽象层：外设初始化原语
    │   ├── mcal_clock/  mcal_gpio/    #   时钟树 / GPIO
    │   ├── mcal_uart/  mcal_spi/      #   USART1 / SPI1 / I2C1 / 1-Wire
    │   ├── mcal_i2c/   mcal_ow/
    │   ├── mcal_adc/   mcal_dma/      #   ADC1+DMA / DMA 通道
    │   ├── mcal_timer/                #   TIM1(IC)/TIM2/TIM3/TIM6 + us/ms 延时
    │   └── mcal_init/                 #   MCAL 层初始化聚合
    └── UnderGround/                   # CubeMX 工程本体
        ├── Core/                      #   main.c / FreeRTOSConfig / 中断表
        ├── Drivers/                   #   CMSIS + STM32L4xx HAL
        ├── Middlewares/               #   FreeRTOS 内核
        └── MDK-ARM/                   #   Keil 工程（.uvprojx）
```

---

## 4. 分层架构与启动流程

依赖方向严格单向：**APP → BSW → MCAL → HAL**，禁止反向依赖与跨层编排。

```
main.c
 └─ HAL_Init()
 └─ app_main_init()                     # APP 顶层 boot 编排
     ├─ mcal_init_all()                 # 外设底座（时钟/GPIO/UART/SPI/I2C/OW/ADC/DMA/TIM）
     ├─ bsw_init_all()                  # 传感器驱动注时基 → 电源 → BMP280 → AD9833
     │                                  #   → 5V 母线上电 → ADC 环形缓冲 → 调制/解调 → Flash 存储
     ├─ app_init_all()                  # 传感器 → 发送/帧处理/链路/扫频/监听/遥控
     │                                  #   → Flash 恢复本机地址 → app_node_fsm_init()
     └─ app_task_create_all()           # 创建全部 FreeRTOS 任务
 └─ osKernelStart()                     # 启动调度器（不返回）
```

**状态机分层设计约定**（全工程强制）：

- 主状态迁移**只由 `app_node_fsm` 负责**；
- 子状态（扫频子阶段、监听握手子阶段、LINKED 流水线阶段）的逻辑与数据**完全收敛在对应业务模块内部**；
- 子模块**不得主动调用状态迁移接口**，只把"需要主状态转移"的结果以事件形式上报
  （如 `SCAN_EVENT_LINKED` / `SCAN_LISTEN_EVENT_LINKED` / `LINK_EVENT_NEED_LISTEN`）；
- 时基统一由最外层注入（任务里用 `xTaskGetTickCount()`），模块内部不得自行取时基。

### 4.1 运行时任务

4 个 FreeRTOS 任务（CMSIS-RTOS v1 风格，参数集中在 [app_task.h](./02_CodeProject/02_03_UnderGround/APP/app_task/app_task.h)）：

| 任务 | 周期 | 栈 | 职责 |
|------|------|----|------|
| `Sensor` | 100 ms | 384 B | 驱动 `app_sensor_task()`：5 min 采样温压，失败 5 s 快重试 |
| `Cmd` | 10 ms | 1536 B | 串口命令控制台 `app_remote_cmd_run()` |
| `Fsm` | 10 ms | 1024 B | 主状态机 `app_node_fsm_run()`（含 app_link 解调流水线） |
| `Tx` | 10 ms | 1536 B | `bsw_bfsk_mod_run()` 调制状态机 → `app_msg_send_pump()` 发暂存帧 → `app_msg_send_tick()` 超时重传结算 |

---

## 5. 主状态机与建链流程

### 5.1 主状态（[app_node_fsm.h](./02_CodeProject/02_03_UnderGround/APP/app_node_fsm/app_node_fsm.h)）

```
BOOT → SCAN_LISTEN ? SCAN → LINKED ? (SLEEP / FAULT)
```

| 状态 | 说明 |
|------|------|
| `NODE_BOOT` | 启动：Flash 恢复频对，有效则直达 LINKED（免扫频速恢复） |
| `NODE_SCAN_LISTEN` | 被动监听上级扫频（含全部握手子阶段） |
| `NODE_SCAN` | 主动扫频下级（**唯一入口：上级下发 `PROTO_CONTROL_SCAN`**，节点不得自行进入） |
| `NODE_LINKED` | 已建链，常规通信 |
| `NODE_SLEEP` / `NODE_FAULT` | 休眠 / 故障 |

### 5.2 扫频建链（三次握手）

物理参数：19 个频点 `125~1025 Hz`（步进 50 Hz，容差 ±15 Hz）；单点扫频 40 ms；扫频会话 850 ms；
码元周期 40 ms；接收侧 10 kHz 采样、400 点窗口、19 路 Goertzel 并行摸底（10 ms 刷新，75% 重叠）。

```
[扫频方（上级）]                                [监听方（下级）]
① SWEEP：19 频点逐点扫频(760ms)      ────>    SELECT_FREQ：幅度表打分，850ms 决选频对
                                                （强频点≥10、幅值相近、间隔≥150Hz）
                                     <────    ② REPLY_1010：时隙避让后回发 1010 波形(1s)
③ WAIT_1010：检测 1010 锁定下行频对
④ SEND_ASK_FREQ_PAIR：发 ASK_FREQ_PAIR（广播，频对匹配即寻址）
                                     <────    ⑤ 校验频对 → 学上级地址 → 回 FREQ_PAIR
⑥ 收 FREQ_PAIR 即 LINKED（学下级地址、落盘）    发完即 LINKED（落盘）
```

关键机制：

- **静态地址即 TDMA 时隙**：回显延迟 = `node_id × 200 ms`，叠加总线能量侦听主动退避，免集中仲裁防碰撞；
- **频对命名契约**：`f0 = 低频点 = bit0`，`f1 = 高频点 = bit1`，恒 `f0 < f1`，与幅值无关（防解调反相）；
- **频点权威源**：上/下行频对与收/发方向只在 `app_msg_freq` 读写；落盘只走 `app_msg_freq_persist()`；
- **持久化**：频对 + 上下级地址 + 本机地址原子写入 Flash 最后一页（16 字节，magic "FRQQ"，版本号兼容旧数据）；
- **LBT 作用域**：发前总线监听仅在 LINKED 常规通信阶段启用；扫频/握手等时序精密阶段一律关闭
  （`bsw_bfsk_mod_enable_listen()` 由状态 entry 切换）。

### 5.3 LINKED 常规通信（[app_link](./02_CodeProject/02_03_UnderGround/APP/app_link/app_link.h)）

四阶段流水线循环：`DEMOD（解调收帧）→ PROCESS（帧分派/组回复）→ MOD（调制发送）→ TX_GUARD（发完保护）`。
中继节点在此完成跨侧透传（收一侧、发一侧，收发方向独立标志），并维护 4 标志位事务上下文用于断点定位。

---

## 6. 统一帧协议速览

实现基准：[bsw_proto.h](./02_CodeProject/02_03_UnderGround/BSW/bsw_proto/bsw_proto.h)，
完整定义见 [统一帧协议.md](./01_docs/02_design/统一帧协议.md)。

```
┌──────┬───────────┬────────────┬──────┬─────────┬──────────┬──────┐
│ HEAD │   ADDR    │ TYPE_INFO  │ LEN  │ PAYLOAD │  CRC16   │ TAIL │
│ 0xFF │ DST<<4|SRC│ TYPE<<4|MN │ 0..10│ 转义后  │ 低字节先 │ 0x00 │
└──────┴───────────┴────────────┴──────┴─────────┴──────────┴──────┘
```

- **转义**（仅 PAYLOAD/CRC16）：`0xFF→0xFE 01`，`0x00→0xFE 02`，`0xFE→0xFE 03`；
- **CRC**：CRC-16/CCITT-FALSE，覆盖 ADDR → PAYLOAD 原始字节；
- **帧类型**（TYPE 4 位）：QUERY(0x0) / CONTROL(0x1) / ASK(0x2) / RESPOND(0x3) / ALARM(0x4)；
  ASK 用 MSG_NUM 高位区分询问(0x0~0x7)/应答(0x8~0xF)：HEARTBEAT / ALIVE / ACK / NACK / FREQ_PAIR；
- **端到端地址**：QUERY/CONTROL/RESPOND 载荷首字节携带真实目标/来源节点，中继透传不改写；
- **投递保障（心跳确认制，无盲重传、无 SEQ）**：
  1. 首发业务帧等 ACK，4 s 超时；
  2. 超时 → 发 `ASK_HEARTBEAT` 探测，等 `ALIVE`；无 ALIVE → 上报 `ALARM_LINK_FAIL`；
  3. 有 ALIVE → 重发一次，仍无 ACK → 上报断链；
  4. NACK 仅由 CRC 校验失败触发，收到 NACK 最多快速重传 2 次，封顶不再重传。

---

## 7. 串口命令控制台（井上节点）

调试串口 USART1，ASCII 命令、换行结束、大小写不敏感（[app_remote_cmd.h](./02_CodeProject/02_03_UnderGround/APP/app_remote_cmd/app_remote_cmd.h)）：

| 命令 | 说明 | 权限 |
|------|------|------|
| `v` | 本地回显固件版本号（不经链路） | 所有节点 |
| `t [n]` | 查询目标节点温压 | 仅井上 |
| `b [n]` | 查询目标节点电池电量 | 仅井上 |
| `f [n]` | 查询目标节点上/下行通信频对 | 仅井上 |
| `s [n]` | 命令目标节点进入扫频（中心化扫频唯一入口） | 仅井上 |
| `id <n>` | 设置本机地址（0~14，写 Flash，重启生效） | 所有节点 |
| `h` / `?` | 打印帮助 | 所有节点 |

`n` 为目标节点地址 0~14，缺省为井下底节（0xE）。

---

## 8. 构建与烧录

1. 使用 **Keil MDK（uVision5）** 打开
   `02_CodeProject/02_03_UnderGround/UnderGround/MDK-ARM/UnderGround.uvprojx`；
2. 目标芯片 **STM32L476xx**（启动文件 `startup_stm32l476xx.s`）；
3. 编译（F7）生成 `UnderGround` 目标，经 ST-Link/J-Link 烧录；
4. 节点角色由本机地址决定：上电优先从 Flash 恢复（串口 `id` 命令保存），
   恢复失败回退编译期默认值 `LOCAL_ADDRESS`（[bsw_node_id.h](./02_CodeProject/02_03_UnderGround/BSW/bsw_node_id/bsw_node_id.h)，默认井下底节 0xE）；
   **同一固件烧录不同节点前，先用 `id` 命令配置地址或修改 `LOCAL_ADDRESS` 宏**。

---

## 9. 上位机与仿真测试

### 9.1 Qt 上位机（04_QT）

**BFSK_SerialTool**：Qt6（Widgets + Charts + SerialPort）+ CMake 构建的井上监控工具：

- 串口连接管理与统一帧协议解析（`serialmanager` / `protocolparser`）；
- 监控页：节点信息表、温压电三卡片、通信频点面板、井筒示意图（`wellboreview`）；
- 曲线页：温压/电量历史曲线，采样数据按节点 CSV 持久化，可回溯。

### 9.2 Python 仿真测试（05_Tests）

不依赖硬件的回归测试，驱动与固件逐一对应的纯 Python 状态机镜像：

- `test_handshake_sim.py`：三次握手子状态机时序、超时与重发/放弃分支；
- `test_query_echo_sim.py`：查询—应答回显链路。

运行：`py -m unittest discover -s 05_Tests -p "test_*.py"`

---

## 10. 关联文档

| 文档 | 内容 |
|------|------|
| [统一帧协议.md](./01_docs/02_design/统一帧协议.md) | 帧格式、转义、CRC、帧类型、重传机制（协议宪法） |
| [扫频启动协议.md](./01_docs/02_design/扫频启动协议.md) | 扫频建链全流程：信道摸底、频对决选、物理握手、持久化与自愈 |
| [HANDSHAKE_REFACTOR_NOTES.md](./01_docs/02_design/HANDSHAKE_REFACTOR_NOTES.md) | 四次握手 → 三次握手重构变更记录 |

> 注：`扫频启动协议.md` 中部分参数（如 1010 等待窗口、握手时序）已随三次握手重构更新，
> 最新取值以 `app_scan.h` / `app_scan_listen.h` 头文件注释为准。
