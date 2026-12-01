# CAN1 四轮 PI 自动调参

现有底盘在 1 kHz 任务中运行四个独立的速度环。电流由 `Kp × 转速误差`、积分和低速淡入前馈组成。正常构建使用 `chassis_config.h` 中的 `Kp`、`Ki` 和固定的 `Kd=0`。四轮共用增益，各自保存积分和输出状态。调参复用原速度环、目标斜坡、电流硬限幅、积分防饱和及堵转保护。

## 固定工况

四轮架空，现场用现有遥控器维持 CL 和前推。程序只在已看到 HL、CL 回中过渡，且四轮都低于 25 RPM 持续 250 ms 后提交下一组参数。每次从零以原固件斜坡上升到 `600 RPM`，持续窗口固定为 `2.50 s`，每 `10 ms` 在 STM32 上记录一组目标、实测转速和电流指令。结束后归零，等待轮子停稳。摇杆在试验中松开、拨回 HL、遥控或反馈丢失、堵转或试验超速时，立即退出当前脉冲。中断和缺样的记录保留在目录中，不进入评分。

临时映像通过独立构建目录启用测试模式。正常构建的开关默认关闭。Keil 和 pyOCD 仍使用本项目现有连接方式，使用同一探针的 SWD 调试内存加载受限的 Kp 和 Ki。USB-C 接口保持原来的查询协议。运行前后读取并比较应用扇区，恢复原固件需要遥控在 HL/OFF、摇杆回中以及四轮零速、零指令。

## 评分与搜索

每轮单独计算后取四轮平均，所有指标限在 `[0,1]`。两次重复的分数均有效才参与排序。

| 指标 | 归一化方式 |
| --- | --- |
| E | 固定窗口内绝对跟踪误差的时间平均值除以 600 RPM，跟踪目标包含实际目标斜坡 |
| M | 超出 600 RPM 的最大同向峰值除以 600 RPM |
| T | 进入最终目标 ±5% 后一直维持在带内的时间除以 2.50 秒。窗口结束前需在带内保持至少 0.20 秒，未满足记为 1 |
| U | 重采样到 10 ms 后，电流指令相邻差的绝对值平均，除以每步 120 原始电流单位。分母对应现有 `12000 单位/秒` 的释放斜率 |

用 `J=0.55E+0.20M+0.15T+0.10U` 打分。搜索从基线出发，在 `Kp∈[1,3]`、`Ki∈[0,4]` 内轮询相邻参数，改进后迁移中心，整轮无改进时把步长减半。初始步长为 `ΔKp=0.5`、`ΔKi=1.0`。最低平均 J 给出本次实际测试过的最佳组合。架空试验的结果描述该工况和转速，落地负载需单独验证。

## 运行与复现

从仓库根目录执行。Python 需要 NumPy、Matplotlib、pyOCD 及 IntelHex。Horco 探针按 [烧录指南](FLASH_GUIDE.md) 使用现有的 STM32H723 pyOCD 兼容补丁。`--baseline` 指向已在实板运行、且 `.map` 与 `.hex` 来自同次构建的原固件。测试期间保持架空台架和电机供电条件一致。

```powershell
$run = 'artifacts/pi-new-run'
$probeId = Read-Host 'Probe UID from pyOCD list'
$baseline = 'MDK-ARM/GimbalJointDebugging/GimbalJointDebugging.hex'
python _tools/pi_autotune.py run --probe $probeId --baseline $baseline --out $run `
    --uv4 'D:\keil5\arm5\UV4\UV4.exe' --budget 9 --repeats 2 `
    --bench-note 'Four wheels raised, same mounting and supply'
```

临时固件已验证后，程序提示回中切 CL 并持续前推。全部脉冲结束后松杆并切回 HL，程序备份和读回的原固件随即恢复。若会话在恢复前中断，停稳后可单独恢复。已有记录可直接重算和重画。

```powershell
python _tools/pi_autotune.py restore --probe $probeId --out $run
python _tools/pi_autotune.py report --out $run
```

每次搜索保存 `manifest.json`、逐脉冲原始 CSV、评分明细、`candidates.csv`、`result.json`、四轮响应对比 `response.png` 和搜索过程 `search.png`。基线和测试固件及对应的 MAP、原 Flash 扇区和恢复状态也随本次目录保存。
