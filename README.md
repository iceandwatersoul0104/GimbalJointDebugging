# GimbalJointDebugging — STM32H723 麦轮底盘与双轴云台联合控制固件

基于 **CtrBoard-H7 V1.0（STM32H723VGT6 + FreeRTOS 1 kHz 控制循环）** 的 RoboMaster 麦轮底盘与双轴云台一体化电控固件，集成了：

1. **三层全向底盘与 360° 无限连转大 Yaw 自主控制（`LQR + PID + MIT`）**
2. **USB-C 双轴视觉自瞄追踪（`OFF` 档，`0x01 / 0x81`）**
3. **USB-C 雷达自主导航底盘控制（`CL + 右下档 ATTI`，`0x02 / 0x83`）**
4. **基于无线 `UART7` / 零暂停 SWD 邮箱的实车闭环 DARE 自动调参 MCP 工具链**

---

## 1. 硬件拓扑与外设映射

| 子系统 | 硬件型号 / 规格 | 接口与地址 |
| --- | --- | --- |
| 主控板 | CtrBoard-H7 V1.0 (`STM32H723VGT6`) | `1 kHz` FreeRTOS 控制任务 + `IWDG1` 硬件看门狗（`~125 ms`） |
| 四轮底盘 | 4× DJI M3508 + C620（SENTINEL-M 麦轮排布） | `FDCAN1` 指令 `0x200`，反馈 `0x201–0x204`（右前/左前/左后/右后） |
| 大 Yaw 转台 | 达妙 `DM-J8006-2EC V1.1` + 导电滑环（360° 无限制旋转） | `FDCAN1` 电机 ID `5`，反馈 `0x005`（`20 kHz` 硬件 MIT 模式） |
| Pitch 俯仰 | DJI GM6020 | `FDCAN2` 指令 `0x1FF` 槽位 2，反馈 `0x206` |
| 云台姿态 IMU | HiPNUC HI14R2（HI91 协议，`921600 8N1`） | `USART10_RX (PE2)` |
| 遥控器 | DJI DT7 / DR16（DBUS `100000 8E1`） | `UART5_RX (PD2)` |
| 上位机通信 | 板载 USB-C HS CDC-ACM（`VID_0483&PID_5740`，`921600 8N1`） | 共线承载视觉自瞄（`0x01/0x81`）与雷达导航（`0x02/0x83`） |
| 无线遥测与调参 | Horco `DAP_WL`（SWD + `UART7` `921600 8N1`） | `100 Hz` 372B V4 遥测帧 + 19 参数热更新 + 零暂停 SWD 邮箱 |

---

## 2. 遥控器档位与工作模式

| 左拨杆 (`HIGH`) | 右拨杆 (`LOW`) | 模式名称 | 控制行为 |
| --- | --- | --- | --- |
| **`HL`** (`2`) | 任意 | **硬件急停安全档** | 最高优先级：立即切断板载两路 XT30 24V 动力（`PC13/PC14`）并请求全车电机失能归零 |
| **`CL`** (`3`) | 最上档 (`1`) | **人工普通模式** | 左杆沿大 Yaw 朝向全向平移，右杆左右控制底盘自转，右杆上下控制大 Yaw 360° 无限制旋转（松杆 IMU 锁世界航向） |
| **`CL`** (`3`) | 中档 (`3`) | **人工小陀螺模式** | 底盘全速连续自转（LQR 保速 + `18.5 ms` 旋转相位超前），左杆沿云台正方向稳定直线平移，右杆上下丝滑调节大 Yaw 朝向 |
| **`CL`** (`3`) | **最下档 `ATTI` (`2`)** | **雷达自主导航模式** | 通过 USB-C 接收上位机 `0x02` 物理速度 `(vx, vy, wz)` 与 `flags`（支持云台系 / 底盘 `base_link` 系及小陀螺），复用三层底盘控制行走；超时 `>200 ms` 自动 MIT 主动刹停 |
| **`OFF`** (`1`) | 任意 | **视觉自瞄追踪模式** | 底盘保持零电流停机，云台大 Yaw + Pitch 依据 USB-C `0x01` 绝对世界角目标闭环追踪（带软限位与 `200 ms` 断联保护） |

### 2.1 板载 WS2812 RGB 状态灯（`PA7 / SPI6_MOSI`）

| 颜色与闪烁 | 对应状态 / 模式 |
| --- | --- |
| **红灯常亮** | `HL` 硬件急停 / 看门狗停机 |
| **红灯呼吸慢闪（0.5 Hz）** | 遥控器未开机 / 失联待机 |
| **红 ↔ 黄急闪（5 Hz）** | 硬件或通信故障（CAN / IMU / 编码器 / 过温 / 协议冲突或拒收） |
| **绿灯常亮** | `CL + 上档` 人工普通模式 |
| **青灯快闪（4 Hz）** | `CL + 中档` 人工小陀螺模式 |
| **蓝灯慢闪（1 Hz）** | `CL + 下档 ATTI` 雷达导航待命（等待上位机使能 / STOP） |
| **蓝灯常亮** | `CL + 下档 ATTI` 雷达导航 `HOLD` 运行中 |
| **紫灯中速闪（2 Hz）** | `CL + 下档 ATTI` 雷达导航 `PATROL` 云台巡逻中 |
| **紫 ↔ 青快闪（5 Hz）** | `CL + 下档 ATTI` 雷达导航 + 底盘独立自转中 |
| **黄灯慢闪 / 常亮** | `OFF` 视觉档（慢闪=待锁，常亮=追踪锁定） |

---

## 3. 核心控制架构亮点

### 3.1 底盘三层控制（Outer LQR + Middle PID + Inner 1 kHz MIT）
- **顶层状态空间 LQR**：直行自动锁定底盘世界航向（`lqr_yaw_kp = 1950 RPM/rad`、`lqr_omega_kd = 225 RPM/(rad/s)`）；小陀螺平移采用实测标定的相位超前角（`spintop_lead_s = 18.5 ms`），消除高速自转平移画弧偏航。
- **中层扰动观测 PID**：仅承担地面阻力、重心偏置与电池压降的残差力矩补偿（`Kp = 2.30, Ki = 34.0, Kd = 0.035`）。
- **底层 `1 kHz` M3508 软件 MIT 阻抗**：解缠绕 `0..8191` 转子角并构建弹性窗口锁相弹簧（`Kp_mit = 380.0, Kd_mit = 56.4`），把四轮耦合成虚拟同步带抵抗单轮打滑，并在松杆/停机时提供零滞后 MIT 阻尼制动。

### 3.2 大 Yaw 时延对齐解耦与 20 kHz 硬件 MIT 稳像
- 针对实测 HI14R2 IMU `50 ms`（航向角）/ `58 ms`（角速度）群延迟与达妙 CAN1 反馈的时延失配：
  - 构建 **`1 kHz` 四轮运动学角速度 + `64 ms` 环形缓冲时延对齐滑移观测器**，彻底消除云台转向时误判底盘自转引发的 `3.2 Hz` 正反馈抖动；
  - 对手动摇杆目标引入 **Smith 型 `50 ms` 参考延迟匹配**，消除转弯积分饱和与松杆回弹；
  - 底层向达妙下发 `20 kHz` 原生 MIT 速度阻尼 + 连续滑环摩擦前馈（`Kp_mit = 0, Kd_mit = 3.35`），保证普通与小陀螺模式下 360° 静音丝滑转向。

---

## 4. 上下位机 USB-C 通信协议总览

板载 USB-C 采用统一二进制流式帧格式（`0xA5` 帧头 + `cmd_id` + `len` + `seq` + 小端 `payload` + `CRC-16/CCITT-FALSE`，自检向量 `"123456789" -> 0x29B1`），坐标系严格遵循 **ROS REP 103 右手系（+X 前、+Y 左、+Z 逆时针左转）**：

| `cmd_id` | 方向 | 长度 / 频率 | 用途 | 详细规范 |
| --- | --- | --- | --- | --- |
| `0x01` | 上位机 → STM32 | `20 B` / `100 Hz` | 视觉自瞄目标 `(yaw, pitch, tracking, distance)` | [STM32_PROTOCOL_SPEC.md](STM32_PROTOCOL_SPEC.md) |
| `0x81` | STM32 → 上位机 | `29 B` / `250 Hz` | 云台世界姿态欧拉角 `(yaw, pitch, roll)` | [STM32_PROTOCOL_SPEC.md](STM32_PROTOCOL_SPEC.md) |
| `0x02` | 上位机 → STM32 | `20 B` / `50–100 Hz` | 雷达底盘导航速度 V1（与 V2 `0x03` 互斥） | [RADAR_NAV_PROTOCOL.md](RADAR_NAV_PROTOCOL.md) |
| **`0x03`** | **上位机 → STM32** | **`26 B` / `100 Hz`** | **雷达双自转控制 V2（`STOP / HOLD / PATROL` + 独立底盘自转）** | **[RADAR_NAV_PROTOCOL_V2.md](RADAR_NAV_PROTOCOL_V2.md)** |
| **`0x83`** | **STM32 → 上位机** | **`40 B` / `100 Hz`** | **底盘实测速度、里程计 `(x, y)`、底盘/云台角与状态位** | **[RADAR_NAV_PROTOCOL_V2.md](RADAR_NAV_PROTOCOL_V2.md)** |
| **`0x84`** | **STM32 → 上位机** | **`32 B` / `250 Hz`** | **大 Yaw 与双自转高频反馈（`1 MHz` 微秒戳、`echo_seq`、`caps=0x0F`、`faults`）** | **[RADAR_NAV_PROTOCOL_V2.md](RADAR_NAV_PROTOCOL_V2.md)** |

上位机联调与离线协议自测脚本：
```bash
python _tools/mock_radar_nav_host.py --self-test
```

---

## 5. 编译、烧录与自动调参

- **编译**：使用 Keil MDK-ARM v5 命令行编译 `MDK-ARM/GimbalJointDebugging.uvprojx`（`0 Error(s), 0 Warning(s)`），详见 [FLASH_GUIDE.md](FLASH_GUIDE.md)。
- **烧录与校验**：使用 pyOCD（目标 `stm32h723xx`）烧录 `MDK-ARM/GimbalJointDebugging/GimbalJointDebugging.hex`，烧录前冻结 `IWDG1` 并在逐字节读回校验后恢复看门狗运行。
- **实车自动调参 MCP**：位于 [`_tools/autotune_mcp/`](_tools/autotune_mcp/README.md)，支持在线辨识、DARE 求解三层最优增益与带电子围栏的往返地面实测评估。

---

## 6. 文档索引

- [RADAR_NAV_PROTOCOL.md](RADAR_NAV_PROTOCOL.md) — **雷达自主导航上下位机 USB 通信协议（含 C/C++ 与 Python 示例）**
- [STM32_PROTOCOL_SPEC.md](STM32_PROTOCOL_SPEC.md) — 视觉自瞄上下位机 USB 通信协议规范
- [CHASSIS.md](CHASSIS.md) — 四轮麦轮底盘、大 Yaw 标定与遥控档位说明
- [FLASH_GUIDE.md](FLASH_GUIDE.md) — Keil CLI 编译与 Horco `DAP_WL` pyOCD 烧录指南
- [USB_CDC.md](USB_CDC.md) — USB-C 文本诊断命令说明（`VISION_USB_PROTOCOL_ENABLE=0` 时）
- [_tools/autotune_mcp/README.md](_tools/autotune_mcp/README.md) — 三层控制实车闭环自动调参 MCP 使用说明
