# 烧录规范 — CtrBoard-H7_V1.0 / DAP_WL 无线烧录器

本文件是这块板子的唯一烧录流程。**照做即可，不要临时改用 Keil 图形界面下载**（原因见 §1.3）。

适用范围：`E:\RM\GimbalJointDebugging`，MCU = STM32H723VGT6，烧录器 = Horco DAP_WL（CMSIS-DAP V208）。

---

## 0. 一句话流程

```
改代码  →  UV4 命令行编译  →  pyOCD 命令行烧录  →  pyOCD 读内存验证
```

三段都是命令行，可脚本化、可复现、有明确退出码。

---

## 1. 前置条件

### 1.1 硬件

| 项 | 要求 |
|---|---|
| 烧录器 | DAP_WL 无线烧录器（Horco CMSIS-DAP V208） |
| 连接 | USB 插电脑，无线端连目标板 SWD |
| 目标板供电 | 必须独立供电。**SWD 只给信号，不给板子供电** |
| 电机 | 调试期间**务必架空**（见 §7） |

### 1.2 确认烧录器在线

```powershell
Get-PnpDevice | Where-Object { $_.InstanceId -like 'USB\VID_FAED*' } |
    Select-Object Status, Class, FriendlyName, InstanceId
```

正常应该看到 **`VID_FAED&PID_4874`** 这一组全部 `Status = OK`：

```
USB\VID_FAED&PID_4874\B6E84C58              USB Composite Device     OK
USB\VID_FAED&PID_4874&MI_00\...             Horco CMSIS-DAP v2       OK
USB\VID_FAED&PID_4874&MI_02\...             USB 串行设备 (COM6)      OK
USB\VID_FAED&PID_4874&MI_04\...             USB 大容量存储设备       OK
```

**`VID_FAED&PID_4873` 是失效残留实例，`Status = Unknown` 属于正常现象，忽略即可。** 只要 4874 是 OK 的就能用。

同时会挂出一个 `G:` 盘（0.1MB FAT），那是 DAPLink 的 MSD 分区，**不要往里面拷 hex 当烧录用**——这个自定义固件没有实现 MSD 拖拽烧录。

### 1.3 为什么不用 STM32CubeProgrammer / Keil 下载

| 工具 | 结果 | 原因 |
|---|---|---|
| STM32CubeProgrammer CLI | `Error: No debug probe detected.` | 只支持 ST-Link / UART / DFU，不认 CMSIS-DAP |
| Keil 图形界面下载 | 连不上 | `uvoptx` 里配的是 `STLink\ST-LINKIII-KEIL_SWO.dll` |
| **pyOCD** | ✅ 可用 | 原生支持 CMSIS-DAP v2 |

Keil 只用来**编译**，不用来下载。

---

## 2. 一次性环境配置

### 2.1 安装 pyOCD

```powershell
$py = 'C:\Users\18603\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
& $py -m pip install pyocd
```

`$py` 可以是任意 Python 3.10+。当前已验证版本：**Python 3.12.14 + pyOCD 0.46.1**。

pyOCD 脚本装到 `...\python\Scripts\`，不在 PATH 里，所以统一用 `python -m pyocd` 调用。

### 2.2 打 pyOCD 补丁（关键，不打必然失败）

pyOCD 的 STM32H723 支持脚本里有一句硬断言：

```python
# site-packages/pyocd/target/builtin/target_STM32H723xx.py:151
def safe_reset_and_halt(self):
    assert self.dp.is_reset_asserted()
```

DAP_WL 固件不上报 nRESET 状态 → 断言必然崩 → **连接在进入 flash 算法之前就结束**，表现为一句没有正文的 `C Error:`。

打补丁：

```powershell
& $py 'E:\RM\GimbalJointDebugging\_tools\ensure_pyocd_patch.py'
```

输出 `patched <路径>` 或 `already patched, nothing to do` 都算成功。脚本幂等，**每次升级/重装 pyocd 后重跑一次**（升级会把文件还原）。

还原原文件：

```powershell
& $py 'E:\RM\GimbalJointDebugging\_tools\ensure_pyocd_patch.py' --revert
```

---

## 3. 编译

```powershell
& 'D:\keil5\arm5\UV4\UV4.exe' -b `
  'E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging.uvprojx' `
  -j0 -o 'E:\RM\GimbalJointDebugging\MDK-ARM\_build.log'

Get-Content 'E:\RM\GimbalJointDebugging\MDK-ARM\_build.log' |
    Select-String -Pattern 'Program Size|Error|Warning' | Select-Object -Last 5
```

判读日志末尾：

```
Program Size: Code=19068 RO-data=956 RW-data=168 ZI-data=20768
"...\GimbalJointDebugging.axf" - 0 Error(s), 0 Warning(s).
```

**必须看到 `0 Error(s), 0 Warning(s)`。** 有 Warning 也要当场清掉，不要积累。

注意：

- Keil GUI 开着不影响命令行编译，`UV4.exe -b` 会复用现有实例
- `-b` 是增量编译，改动后会自动重编相关文件
- 需要全量重编时把 `-b` 换成 `-r`

### 3.1 产物路径陷阱

Keil 的 Output 目录被设在子目录里，**hex 不在 `MDK-ARM\` 根下**：

```
✅ E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.hex
❌ E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging.hex
```

路径少一层会得到 `Error: [Errno 2] No such file`。烧录前先 `Test-Path` 确认。

---

## 4. 烧录

```powershell
$py  = 'C:\Users\18603\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
$hex = 'E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.hex'

Test-Path $hex          # 必须 True

& $py -m pyocd load -t stm32h723xx --frequency 1M $hex
```

正常输出：

```
0002220 I Loading ...\GimbalJointDebugging.hex [load_cmd]
0004257 I Erasing... [loader]
0006xxx I Programming... [loader]
```

同时 stderr 会有一行警告，**属正常，不影响烧录**：

```
W probe did not report reset asserted; continuing anyway
```

目标名固定为 **`stm32h723xx`**（不是 `stm32h723vg`，pyocd 的命名是 `stm32h723xx`）。查可用目标：

```powershell
& $py -m pyocd list --targets | Select-String h723
```

### 4.1 连接失败 / 固件跑飞后的救砖

以下三种情况都必须加 `--connect under-reset`。共同特征是 pyOCD 只吐一行**没有正文的** `C Error:` —— 这是 pyusb 后端在 SWD 握手失败时的表现，不带原因，极容易被误判成 pyocd 自己崩了：

| 情况 | 观察到的现象 |
|---|---|
| 烧进去的固件把时钟 / 低功耗配坏 | 正常连接超时 |
| 上一次 pyocd 进程异常退出，USB 句柄没释放 | `pyusb_v2_backend.py:99: assert self.closed is True` |
| **CPU 正被 halt，或者手按着板上复位键** | 空的 `C Error:` |

```powershell
& $py -m pyocd load -t stm32h723xx --frequency 1M --connect under-reset $hex
```

按着复位时普通连接会失败，因为 SWD 握手要求内核时钟在跑；`under-reset` 模式改成在复位保持期间挂总线，所以能进。

彻底救不回来时走 System Bootloader：短接板上 `P14` 焊盘（BOOT0 上拉）→ 上电 → 通过 USB 口（PA11/PA12）用 STM32CubeProgrammer 的 USB/DFU 模式烧录。

---

## 5. 验证

烧录复位后继续物理断开电机动力，遥控保持 HL 且摇杆回中，再从仓库根目录运行下面的命令。OFF 是运行档。

```powershell
$probeId = Read-Host 'Probe UID from pyOCD list'
$image = 'MDK-ARM/GimbalJointDebugging/GimbalJointDebugging.hex'
$traceTool = '.agents/skills/stm32-chassis-bringup/scripts/board_trace.py'
& $py $traceTool --probe $probeId --hex $image --seconds 0
& $py $traceTool --probe $probeId --hex $image --seconds 2 --out (Join-Path $env:TEMP "chassis-$(Get-Date -Format yyyyMMdd-HHmmss).csv")
```

第一条采集命令逐字节对照 HEX，第二条增加两秒的实板数据。保持对应的 `.hex` 和 `.map` 来自同一次编译。确认遥控在线且档位为 HL。电调断电时，电机和编码器反馈会变为离线。主控和遥控仍应可读。

可用板载 USB-C 发送 `PING`、`RC`、`CAN1`、`YAW` 做同样的连通性检查。详细字段见 [USB-C 诊断协议](USB_CDC.md)，板卡识别和采集方法见 [板卡连接与记录](.agents/skills/stm32-chassis-bringup/references/board-debug.md)。

| 脚本 | 用途 |
|---|---|
| `_tools/probe.py` | 检查芯片型号、SP、PC 和 CPUID |
| `board_trace.py` | 只读校验 Flash，采集遥控、轮速、电流和角度反馈 |
| `_tools/ensure_pyocd_patch.py` | 应用或还原探针兼容补丁 |
| [DAP_WL 调试 MCP](_tools/dap_wl_mcp/README.md) | 用 AI 检查探针、板卡和固件源码，备份并校验无动力诊断镜像 |

---

## 6. 常见故障对照表

| 现象 | 原因 | 处理 |
|---|---|---|
| `Error: No debug probe detected.` | 用了 STM32CubeProgrammer | 改用 pyOCD |
| `C Error:`（无正文）+ 连接即断 | pyOCD 硬断言 | 跑 `ensure_pyocd_patch.py` |
| `AssertionError` in `safe_reset_and_halt` | 同上 | 同上 |
| `Error: [Errno 2] No such file: ...hex` | hex 路径少一层子目录 | 见 §3.1 |
| `pyocd list` 看不到探针 | 4874 未枚举 / USB 未插好 | 查 §1.2 |
| `unknown session option` | 传了不存在的 `-O` 参数 | 去掉该参数，警告不影响 |
| `Invalid coresight component, cidr=0x0` | H7 ROM table 深层探测告警 | 可忽略，本地已有过先例 |
| 烧录成功但读到的全是随机值 | 固件没跑到初始化完 | 多等几秒；或读 `0x08000004` 确认向量表 |
| 读到的 SP/PC 明显异常 | 固件崩溃 | 查 `Error_Handler`、HSE 起振 |

快速健康检查会复位并暂时暂停芯片，然后恢复运行：

```powershell
& $py 'E:\RM\GimbalJointDebugging\_tools\probe.py' 1000000
```

期望：`part_number : STM32H723xx`、`CPUID : 0x411fc272`。

---

## 7. 烧录前确认输出

1. 物理断开电机动力并确认机械部件已停止。遥控保持 HL、摇杆回中，再暂停或者烧录主控。
2. 使用独立应用扇区进行烧录。烧录前备份待写扇区，烧录后对照镜像并核对保留数据。完整步骤见 [板卡连接与记录](.agents/skills/stm32-chassis-bringup/references/board-debug.md)。
3. 上电时先为控制板供电，再接通电机动力。断电顺序相反。

---

## 8. 完整复制粘贴版

```powershell
# ---- 0. 变量 ----
$py   = 'C:\Users\18603\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'
$proj = 'E:\RM\GimbalJointDebugging'
$uv4  = 'D:\keil5\arm5\UV4\UV4.exe'
$uvp  = "$proj\MDK-ARM\GimbalJointDebugging.uvprojx"
$log  = "$proj\MDK-ARM\_build.log"
$hex  = "$proj\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.hex"

# ---- 1. 环境检查（首次或重装 pyocd 后跑）----
& $py "$proj\_tools\ensure_pyocd_patch.py"

# ---- 2. 编译 ----
$build = Start-Process -FilePath $uv4 -ArgumentList @('-r', ('"' + $uvp + '"'), '-j0', '-o', ('"' + $log + '"')) -WindowStyle Hidden -Wait -PassThru
if ($build.ExitCode -ne 0) { throw "Keil build failed, see $log" }
if (-not (Select-String -LiteralPath $log -Pattern ' - 0 Error\(s\), 0 Warning\(s\)\.')) {
    throw "Keil build report did not show 0 errors and 0 warnings, see $log"
}
Get-Content $log | Select-String 'Program Size|Error|Warning' | Select-Object -Last 5

# ---- 3. 烧录 ----
if (-not (Test-Path $hex)) { throw "hex not found: $hex" }
$probeId = Read-Host 'Probe UID from pyOCD list'
& $py -m pyocd load --uid $probeId -t stm32h723xx --frequency 1M --connect under-reset --erase sector $hex

# ---- 4. 验证 ----
Start-Sleep -Seconds 5
& $py "$proj\.agents\skills\stm32-chassis-bringup\scripts\board_trace.py" --probe $probeId --hex $hex --seconds 0
```
