# Keil 编译调用指南

> 用途：规范后续通过命令行调用 Keil µVision 编译本工程的方式。**默认用增量编译（`-b`），只编译改动的文件**，避免每次全量重编浪费时间。
> 适用工程：`02_MCU_Code/Keil_Project/MDK-ARM/BFSK.uvprojx`（Target 名 `BFSK`）
> 文中耗时与退出码均为 2026-12-28 在本机实测核实。

---

## 1. 环境与路径

| 项 | 值 |
|---|---|
| µVision 可执行文件 | `D:\Keil5\UV4\UV4.exe` |
| 工程文件 | `d:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM\BFSK.uvprojx` |
| 工作目录（命令的 cwd） | `d:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM` |
| 编译器 | ARMCC V5.06 update 5 (build 528)，`D:\Keil5\ARM\ARMCC\Bin` |
| 产物目录 | `MDK-ARM\BFSK\`（`BFSK.axf` / `BFSK.hex` / `BFSK.map` 等） |

---

## 2. 三种编译模式

UV4 命令行用不同开关区分编译模式：

| 开关 | 模式 | 行为 | 实测耗时（本工程） |
|---|---|---|---|
| `-b` | **增量编译（Build，等价 IDE 的 F7）** | 只编译自上次编译后改动的文件，再链接 | 无改动约 2s；改 1 个 .c 约 7s |
| `-r` | 全量重编（Rebuild，等价 Ctrl+Alt+F7） | 强制重新编译全部文件 | 约 150s（00:02:30 左右） |
| `-c` | 清理（Clean） | 删除中间产物与输出，不编译 | 数秒 |

**结论：日常改代码后用 `-b`。** 实测改一个文件增量编译约 7s（含链接），全量约 150s，相差约 20 倍。

实测样例（改 `app_task.c` 一处后 `-b`，日志只出现该文件）：

```text
Build target 'BFSK'
compiling app_task.c...
linking...
Program Size: Code=65824 RO-data=2272 RW-data=372 ZI-data=23212
"BFSK\BFSK.axf" - 0 Error(s), 0 Warning(s).
Build Time Elapsed:  00:00:07
```

---

## 3. 推荐命令（PowerShell 5）

UV4 是 GUI 程序，直接 `& UV4.exe ...` 会立即返回、不等编译完成。**必须用 `Start-Process -Wait -PassThru`** 等待编译结束并取退出码。`-j0` 隐藏 µVision 界面，`-o` 把编译输出写到日志文件（路径相对工作目录）。

### 3.1 增量编译（默认，改代码后用这个）

```powershell
$p = Start-Process -FilePath 'D:\Keil5\UV4\UV4.exe' `
  -ArgumentList '-b','BFSK.uvprojx','-j0','-o','build.log' `
  -WorkingDirectory 'd:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM' `
  -Wait -PassThru
Write-Output "UV4_EXIT=$($p.ExitCode)"
```

### 3.2 全量重编（必要时，见第 5 节）

把 `-b` 换成 `-r`：

```powershell
$p = Start-Process -FilePath 'D:\Keil5\UV4\UV4.exe' `
  -ArgumentList '-r','BFSK.uvprojx','-j0','-o','build.log' `
  -WorkingDirectory 'd:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM' `
  -Wait -PassThru
Write-Output "UV4_EXIT=$($p.ExitCode)"
```

### 3.3 清理

```powershell
$p = Start-Process -FilePath 'D:\Keil5\UV4\UV4.exe' `
  -ArgumentList '-c','BFSK.uvprojx','-j0' `
  -WorkingDirectory 'd:\work_code\BFSK_Demodulation\02_MCU_Code\Keil_Project\MDK-ARM' `
  -Wait -PassThru
```

> 多 Target 时可用 `-t 'TargetName'` 指定；本工程只有 `BFSK` 一个 Target，可省略。

---

## 4. 退出码与结果判读

UV4 进程退出码（`$p.ExitCode`）：

| 退出码 | 含义 | 处理 |
|---|---|---|
| 0 | 无错误、无警告 | 通过 |
| 1 | 仅有警告 | 查看日志，警告需评估 |
| 2 | 有错误 | 必须修复 |
| 3 | 致命错误 | 必须修复 |
| 其它非 0 | 工程/命令行/器件等异常 | 查看日志定位 |

> 实测：干净编译返回 0；存在 1 条警告（如函数隐式声明）时返回 1。**非 0 一律打开日志确认。**

日志文件 `MDK-ARM\build.log` 关键行：

- `compiling xxx.c...`：本次实际编译的文件（增量模式下应只有改动文件）。
- `Program Size: Code=... RO-data=... RW-data=... ZI-data=...`：产物尺寸。
- `"BFSK\BFSK.axf" - N Error(s), M Warning(s).`：最终错误/警告数。
- `Build Time Elapsed: ...`：编译耗时。

读取日志用 Read 工具打开 `MDK-ARM\build.log` 即可。

---

## 5. 何时必须用全量重编（`-r`）

增量编译依赖文件时间戳与头文件依赖跟踪，下列情况增量可能不可靠，应改用 `-r`：

- 修改了**工程编译选项**（优化等级、告警集、宏定义 Define、include 路径等）。
- 修改了**器件型号**或链接/分散加载配置。
- 修改了**被广泛包含的核心头文件**（如 `mcal_syscfg.h` 的全局派生宏）后，为确保所有派生量一致，建议全量。
- 增量结果可疑（改了代码但日志未编译对应文件、产物尺寸/行为异常）时，用 `-r` 排除依赖跟踪问题。
- 切换分支、合并大量改动后，建议先全量一次建立干净基线。

仅修改个别 `.c`/`.h` 的业务逻辑时，`-b` 即可。

---

## 6. 注意事项

- **沙箱**：Keil 需访问 `D:\Keil5` 工具链并向工作区外写临时文件，命令行编译需以 `dangerouslyDisableSandbox: true` 运行（沙箱内会因工作区外文件写入被拒而失败）。
- **必须 `-Wait`**：UV4 为 GUI 子系统程序，不加 `-Wait` 会在编译完成前就返回，拿不到真实退出码与完整日志。
- **临时日志清理**：`-o` 生成的 `build.log` 属临时产物，验证完成后删除，避免留在工作区（产物 `.axf/.hex/.map` 按项目约定保留）。
- **不要并发编译**：同一工程同时跑多个 UV4 会争抢产物与 `.crf` 依赖文件，串行执行。
- **编译通过 ≠ 功能正确**：0 Error/0 Warning 只说明可编译链接，时序/故障路径仍需 HIL 验证。

---

## 7. 快速参考

| 场景 | 命令开关 | 说明 |
|---|---|---|
| 改了代码，日常验证 | `-b` | 增量，约 7s/单文件 |
| 改编译选项/宏/器件/核心头文件 | `-r` | 全量，约 150s |
| 清空产物 | `-c` | 清理 |
| 隐藏界面 | `-j0` | 配合上述开关 |
| 输出日志 | `-o build.log` | 相对工作目录 |
| 等待并取退出码 | `Start-Process -Wait -PassThru` | GUI 程序必需 |
