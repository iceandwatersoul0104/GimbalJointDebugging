# 板卡连接与记录

以下命令从仓库根目录运行。烧录器专用问题见 [烧录指南](../../../../FLASH_GUIDE.md)，底盘验收使用下面的 CAN1 步骤。

## 两条 USB 链路

- **烧录器 → SWD → 目标板。** Horco DAP_WL 的活动设备是 `VID_FAED&PID_4874`。目标板单独供电。DAP 复合设备还会枚举串口和磁盘。用 `pyocd list` 从当前连接选择探针，用 `stm32h723xx` 作为目标。
- **电脑 → 板载 USB-C。** STM32 CDC 设备 ID 是 `VID_0483&PID_5740`。从该设备选 COM 口并进行 `PING` 验证。探针所属的串口可从 `VID_FAED` 识别。

```powershell
Get-PnpDevice -PresentOnly | Where-Object InstanceId -Match 'VID_(FAED&PID_4874|0483&PID_5740)'
python -m pyocd list
```

板载串口用 `115200 8N1` 和 LF。若已有串口工具，可直接发送下列命令。下面是 PowerShell 读数示例，输入对应 STM32 CDC 的实际端口。

```powershell
$boardPort = Read-Host 'STM32 CDC COM port'
$serial = [System.IO.Ports.SerialPort]::new($boardPort, 115200)
$serial.NewLine = "`n"
$serial.ReadTimeout = 1000
$serial.WriteTimeout = 1000
try {
    $serial.Open()
    foreach ($query in @('PING', 'RC', 'CAN1', 'YAW')) {
        $serial.WriteLine($query)
        $serial.ReadLine()
    }
} finally {
    $serial.Dispose()
}
```

| 读数 | 当前实车的核对项 |
| --- | --- |
| `PING` | `PONG 1` |
| `RC` | PD02 接 DBUS，`READY=1` 和 `ONLINE=1`。`HIGH=3` 对应 CL，实测 HL 为 `HIGH=2`。左杆前推为 `CH3` 正值，满杆约 `+660`。左右用 `CH2`，旋转用 `CH0` |
| `CAN1` | `READY=1`、`BUSOFF=0`，`0x201–0x204` 四个节点计数持续增加且反馈年龄低于 50 ms。编号依次是右前、左前、左后、右后 |
| `YAW` | CAN1 `0x005`，状态为 0 或 1，位置读数随大 Yaw 角度变化。轮组坐标基准为 `39772`，计数增加对应角度减小 |

`STATUS` 对应该工程的 CAN2 台架状态。在底盘构建里通常为 `00`。CAN1 诊断看 `CAN1`、`RC`、`YAW` 和 SWD 采样。

## 编译、烧录和读回

1. 确认遥控 HL/OFF、回中、四轮零速和 `0x200` 的四路电流指令为零。可以用下面的采集脚本和**实板当前版本**的 `.hex`、`.map` 核实。固件版本未知时，在电机动力隔离后识别板卡和准备烧录。
2. 用本机安装的 Keil `UV4.exe` 编译 `MDK-ARM/GimbalJointDebugging.uvprojx`。查看编译日志并确认 `0 Error(s), 0 Warning(s)`。新 `.hex` 和 `.map` 位于 `MDK-ARM/GimbalJointDebugging/`。先读出并备份将擦除的应用扇区；历史版本使用首个 128 KiB 扇区 `0x08000000–0x0801FFFF`，确认新镜像地址范围后再选择实际擦除范围。
3. Horco 固件无法报告 nRESET 状态时，按 [烧录指南](../../../../FLASH_GUIDE.md) 使用仓库的 `_tools/ensure_pyocd_patch.py`。实测环境为 pyOCD `0.46.1`。诊断进程结束后再打开烧录会话，避免两个客户端争用同一探针。看门狗启用后，连接方式优先用 `under-reset`，避免打开常规暂停会话后 IWDG 在读备份期间复位。调试会话如临时冻结看门狗，仅在 HL、零输出的烧录过程中使用，结束后恢复。保存完整扇区后再烧录。

下面以本次经过确认的首个应用扇区为例。`savemem` 会建立烧录前的备份。先核对读回文件大小，再执行 `load`。

```powershell
$image = 'MDK-ARM/GimbalJointDebugging/GimbalJointDebugging.hex'
$probeId = Read-Host 'Probe UID from pyOCD list'
$backup = Join-Path $env:TEMP "chassis-flash-$(Get-Date -Format yyyyMMdd-HHmmss).bin"
('savemem 0x08000000 0x20000 "{0}"' -f $backup) |
    python -m pyocd commander --uid $probeId --target stm32h723xx --frequency 1M --connect under-reset --execute -
if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $backup) -or
    (Get-Item -LiteralPath $backup).Length -ne 0x20000) { throw 'Flash backup failed' }
python -m pyocd load --uid $probeId --target stm32h723xx --frequency 1M --connect under-reset --erase sector $image
```

4. 复位运行后在 HL 下用采集脚本比较 HEX 中的实际烧录字节，再检查四轮、DBUS 和 Yaw 有新反馈及零输出。需要核对 HEX 区域之外的保留数据时，把整个扇区与烧录前备份和新镜像叠加后的预期内容逐字节对照。实车 `READY=3` 表示 CAN1 与遥控接收均已初始化。

## SWD 只读采集

脚本使用本仓库 Keil 产物与 pyOCD。先把当前版本的 `.hex` 和同名 `.map` 留在同一目录。脚本用 `attach` 读数，先核对 Flash，再按 `.map` 解析 RAM 符号。`--seconds 0` 只比较 Flash，省略 `--out` 时输出 CSV 到终端。

```powershell
$image = 'MDK-ARM/GimbalJointDebugging/GimbalJointDebugging.hex'
python .agents/skills/stm32-chassis-bringup/scripts/board_trace.py --probe $probeId --hex $image --seconds 0
$trace = Join-Path $env:TEMP "chassis-trace-$(Get-Date -Format yyyyMMdd-HHmmss).csv"
python .agents/skills/stm32-chassis-bringup/scripts/board_trace.py --probe $probeId --hex $image --seconds 35 --out $trace
```

- 在现场开始操作前等到脚本报 Flash 一致并开始采集。保留时间、拨杆和通道、Yaw 原始值、每轮目标转速、反馈转速、反馈年龄、`0x200` 邮箱里的指令以及电调反馈原始电流。比较前先切分起步、稳态、松杆和停稳的区段。独立的 SWD 读数可能跨过一个控制周期，孤立样本结合相邻数据和时间戳判断。
- `stop_reason` 是最近一次强制停机原因，手动重新使能后仍可读，重启会清零。具体值看 [底盘说明](../../../../CHASSIS.md)。`0x13` 对应左后轮。`cmd_raw` 来自 STM32 发送邮箱，`feedback_current_raw` 来自电调反馈。
- `CoreSight` 枚举偶发告警时，以是否读到正确目标与新鲜数据为准。`Probe not found` 或读超时时，结束当前采集进程，重新枚举活动的 4874 设备，再尝试 `--frequency 500000`。上次就是通过降 SWD 频率重新读到了实车状态。烧录连接故障按烧录指南核对供电、驱动和复位连接。
- 看门狗实测是在 HL、四轮零速、零输出时暂停 MCU，等它自行重启，读 STM32 的 `RCC_RSR.IWDG1RSTF` 确认来源，再查遥控与 CAN 恢复以及零指令。看门狗运行时，保持采集模式为 `attach`。
