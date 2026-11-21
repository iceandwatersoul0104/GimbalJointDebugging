# CAN1 四轮底盘

这个构建启用 CAN1 和 PD02 的 DBUS 接收，关闭 CAN2 台架。初始配置 `CHASSIS_DRIVE_ENABLE=0` 时，CAN1 接收标准数据帧并参与 CAN 应答，固件不发电机电流指令。USB-C 可用 `RC` 和 `CAN1` 查询读数。详见 [USB 诊断协议](USB_CDC.md)。

## 遥控方式

以下摇杆分配按 DT7 Mode 2 配置。通道号和正负方向可在 [chassis_config.h](Core/Inc/chassis_config.h) 里修改。

| 遥控操作 | 底盘行为 |
| --- | --- |
| 左杆前后 | 以大 Yaw 的当前朝向为前方，前行或后退 |
| 左杆左右 | 以同一朝向为基准，向左或向右平移 |
| 右杆左右 | 使底盘绕自身中心转动 |
| CL | 正常模式。观察到一次 HL 或 OFF 且摇杆回中后才允许驱动 |
| HL、OFF | 退出驱动，清除四轮调速器的状态并请求零电流 |

GPS/ATTI 拨杆暂未分配。遥控超过 100 ms 无有效帧、任一轮或大 Yaw 超过 50 ms 无反馈、CAN 进入 Bus-Off 时，控制器退出驱动。恢复后先切至 HL 或 OFF，再在摇杆中立时切回 CL。若 CAN 处于 Bus-Off，恢复总线后复位控制板。零电流让驱动器撤去输出，轮子可能继续滑行。

## 读出实车配置

1. 用 USB 串口发送 `RC`（以换行结束），依次拨到 HL、CL、OFF。确认 CL 的读数为 3，并记录随它变化的是 `HIGH` 还是 `LOW`。查看三个摇杆轴移动时对应通道、符号和回中值。
2. 给 CAN1 上的电调和大 Yaw 反馈上电，通过 `CAN1` 查看 ID 和帧。确认实物电调型号并把四个轮位与 ID 一一对应。如果需要逐个确认 ID，断电后变更接线，每次只接一个待识别的电调。M3508 P19 是电机型号，CAN 协议由电调决定。
3. 确认大 Yaw 编码器的报文格式、相对轮组的安装方向和零位。在大 Yaw 朝向车头时记下编码器值，再观察向左转动时计数的变化方向。当前实现支持独立大 Yaw 的 DJI GM6020 格式反馈，标准帧 ID 为 `0x205–0x20B`，头两字节为 0–8191 的单圈计数。
4. 根据实际全向轮的排列，填写左前、右前、左后、右后四行系数。每行由 C620 电调号和三个带符号的系数组成，依次对应车体前进、左移和左转时该轮所需的转速比例。只有确认 C620 的四个电调号分别为 1–4，且拨杆、大 Yaw、轮位和系数均已核对后，才打开 `CHASSIS_DRIVE_ENABLE`。四个电调使用共用电流帧 `0x200`，反馈为 `0x201–0x204`。

四轮速度环以 1 kHz 运行，使用工程现有 PID，初版只用 P 和 I 项。目标转速用 C620 回传的电机转子 RPM，限速为 1,500 RPM。合成的四轮速度按同一比例限幅，以保留平移和转动比例。大 Yaw 仅提供方向反馈。

[DJI DT7 与 DR16 手册](https://dl.djicdn.com/downloads/dt7/en/DT7%26DR16_RC_System_User_Manual_v2.00_en.pdf) · [RoboMaster C620 手册](https://cdn-hz.robomaster.com/robomasters/public/document/RoboMaster%20C620%20Brushless%20DC%20Motor%20Speed%20Controller%20V1.0.pdf)
