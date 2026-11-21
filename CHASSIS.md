# CAN1 四轮底盘

这个构建启用 CAN1 和 PD02 的 DBUS 接收，关闭 CAN2 台架。当前配置用于四轮底盘的低速遥控调试。`CHASSIS_DRIVE_ENABLE=0` 时仅采集反馈及查询大 Yaw 状态。USB-C 可用 `RC`、`CAN1` 和 `YAW` 查询读数。详见 [USB 诊断协议](USB_CDC.md)。

## 遥控方式

以下摇杆分配按 DT7 Mode 2 配置。通道号和正负方向可在 [chassis_config.h](Core/Inc/chassis_config.h) 里修改。

| 遥控操作 | 底盘行为 |
| --- | --- |
| 左杆前后 | 以大 Yaw 的当前朝向为前方，前行或后退 |
| 左杆左右 | 以同一朝向为基准，向左或向右平移 |
| 右杆左右 | 使底盘绕自身中心转动 |
| CL | 正常模式。观察到一次 HL 或 OFF 且摇杆回中后才允许驱动 |
| HL、OFF | 退出驱动，清除四轮调速器的状态并请求零电流 |

CL 下摇杆回中时也会撤掉四轮电流并清除速度环积分。

GPS/ATTI 拨杆暂未分配。遥控超过 100 ms 无有效帧、任一轮或大 Yaw 超过 50 ms 无反馈、CAN 进入 Bus-Off 时，控制器退出驱动。恢复后先切至 HL 或 OFF，再在摇杆中立时切回 CL。若 CAN 处于 Bus-Off，恢复总线后复位控制板。零电流让驱动器撤去输出，轮子可能继续滑行。

## 读出实车配置

1. 用 USB 串口发送 `RC`（以换行结束），依次拨到 HL、CL、OFF。实车已确认 CL 对应 `HIGH=3`，固件使用这一字段。可用同一个命令查看三个摇杆的通道、符号和回中值。
2. `CHASSIS_WHEEL_MAP` 来自 ARBATOS SENTINEL-M 的麦克纳姆轮配置。左前、右前、左后、右后电调编号依次为 2、1、3、4，实车可通过 `CAN1` 对照反馈和轮位。四个电调使用共用电流帧 `0x200`，反馈为 `0x201–0x204`。
3. 大 Yaw 配置为达妙 DM-J8006-2EC V1.1、电机 ID 5。固件发送只读状态请求，实车回复的反馈 ID 是 `0x005`。底盘坐标的参考读数是 `39772`，按四轮编码器换算，Yaw 原始读数增大对应航向角减小。方形底盘可以保持 HL，沿镜头朝向手推车，对照四轮编码器验证方向。`YAW` 可查看状态及 16 位位置值。角度换算使用 ARBATOS 型号配置的 `PMAX=12.5 rad`。

四个速度环共用 P、I 参数，各自接收对应轮子的转速反馈，以 1 kHz 运行。目标转速上限为 1,800 转子 RPM，电流指令上限为 3,400 原始单位。四轮目标按同一比例限幅，起步和换向使用相同的插值比例，每轮目标每秒最多变化 3,600 RPM。满杆起步约 0.5 秒到达目标。摇杆回中、拨到 HL 或 OFF、反馈超时均立即请求零电流并清除斜坡状态。

速度环在目标方向叠加最多 700 原始单位的电流前馈，低于 80 RPM 时按目标转速逐步减小前馈。电流指令每秒最多增加 5,000 原始单位，释放电流的速度上限为每秒 12,000 单位。实测转速从 1,800 接近 1,980 RPM 时，逐步收紧同向加速电流，达到 1,980 RPM 时撤掉加速电流并保留速度环积分。

[ARBATOS SENTINEL-M](https://github.com/iceandwatersoul0104/ARBATOS/tree/f1d743115e9ae7632c9179cc0cf0d24e72262393/Robotconfig/SENTINEL-M) · [达妙 DM-J8006-2EC 手册](https://f.foxtech.com/manual/DM-J8006-2EC-V1.1.pdf) · [RoboMaster C620 手册](https://cdn-hz.robomaster.com/robomasters/public/document/RoboMaster%20C620%20Brushless%20DC%20Motor%20Speed%20Controller%20V1.0.pdf)
