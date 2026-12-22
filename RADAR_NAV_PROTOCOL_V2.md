# STM32 下位机通信与控制协议规范 · 雷达导航串口协议 V2（`0x03 / 0x83 / 0x84`）

**适用对象**：STM32 下位机固件开发与联调人员  
**协议基线**：ROS 2 上位机 `rm_serial_driver/spin_serial_node`（2026-12-22 升级版）  
**文档定位**：独立可转发的完整下位机对接规范。沿用现有 V2 协议，不新增协议版本、命令字或外部依赖。

> **本车硬件配置**  
> 麦克纳姆轮全向底盘；大 Yaw 轴可无限旋转；Livox Mid-360 激光雷达固连于大 Yaw（只随大 Yaw 旋转，不随 Pitch 俯仰）；云台口所指方向为云台正前方。当前无摄像头、无发射机构，**不启用视觉跟踪（`TRACKING`）**。

---

## 1. 固件交付目标与验收总览

| 模块 | 交付与验收要求 |
|---|---|
| **USB 接收与互斥** | 流式解析 `0x03`（26 B），待机与未使能时也接收并回显合法 STOP。V2 会话严禁与旧版 `0x02` 同时驱动电机 |
| **双路持续反馈** | 保留原有 `0x83`（40 B, 100 Hz），新增/核对 `0x84`（32 B, 250 Hz）。上电即持续上报真实状态，未使能、静止、故障时均不中断 |
| **云台→底盘解算** | 下位机在 1 kHz 控制循环内只做一次云台系到实际底盘系的旋转；无论云台转、底盘转或双转，均使用当前实时相对角 $\theta$ |
| **独立双闭环** | 底盘自转角速度与大 Yaw 惯性角速度分别闭环控制。云台巡逻不得触发底盘小陀螺；零平移不等于停转 |
| **失效与安全保护** | 急停最高优先级；失联、超限、本地故障、拨离导航档均立即撤销导航控制权，恢复后严禁重放断线前旧速度 |

**上位机运行入口约定**（供联调对照）：
- 导航入口：`navigation_mode.launch.py`，串口节点为 `spin_serial_node`，默认 `use_serial=false`、`drive_enable=false`、`mode=0`。
- 建图入口：`mapping_mode.launch.py`，不启动串口节点，不会发送任何控制帧。
- 旧版 `0x02` 调试工具与 V2 `spin_serial_node` **禁止共用同一串口会话**。

---

## 2. 物理链路、帧边界与校验

### 2.1 链路与编码约定
- **物理接口**：USB-C 虚拟串口（CDC-ACM，Linux 下通常为 `/dev/ttyACM0`）
- **串口参数**：默认 `921600 8N1`，无硬件流控
- **字节序与对齐**：所有多字节字段采用**小端序（Little-Endian）**，`u8/u16/u32` 为无符号整数，`f32` 为 IEEE 754 单精度浮点。结构体**必须 1 字节紧密打包**（`#pragma pack(push, 1)`），无填充、无换行符；禁止直接发送编译器默认对齐的结构体。

### 2.2 通用帧结构

| 整帧偏移 | 字段 | 类型 | 字节 | 说明 |
|---:|---|---|---:|---|
| `0` | `sof` | `u8` | 1 | 固定帧头 `0xA5` |
| `1` | `cmd_id` | `u8` | 1 | 命令字，见下表 |
| `2` | `len` | `u8` | 1 | 仅载荷字节数（不含 4 B 帧头与 2 B CRC），通用上限 `64` |
| `3` | `seq` | `u8` | 1 | **每种 `cmd_id` 各自独立递增**，`0xFE → 0xFF → 0x00 → 0x01` |
| `4 .. 3+len` | `payload` | 紧排结构体 | `len` | 载荷区（载荷内偏移 = 整帧偏移 − 4） |
| `4+len .. 5+len` | `crc16` | `u16` | 2 | 小端序（低字节在前），校验范围覆盖整帧字节 `0 .. 3+len` |

### 2.3 V2 命令字一览

| 方向 | `cmd_id` | `len`（十进制 / Hex） | 整帧长度 | 额定频率 | 说明 |
|---|---|---|---|---|---|
| 上位机 → MCU | `0x03` | `20` / `0x14` | **26 B** | 默认 100 Hz（10 ms） | 双自转控制及安全停车心跳 |
| MCU → 上位机 | `0x83` | `34` / `0x22` | **40 B** | 100 Hz（10 ms） | 底盘状态与轮式里程计（沿用原载荷） |
| MCU → 上位机 | `0x84` | `26` / `0x1A` | **32 B** | 250 Hz（4 ms） | 大 Yaw 与双自转高频反馈 |

### 2.4 CRC-16/CCITT-FALSE 参数与自检向量
- 参数：`Poly = 0x1021`，`Init = 0xFFFF`，`RefIn = false`，`RefOut = false`，`XorOut = 0x0000`
- **自检向量**：9 字节 ASCII 字符串 `"123456789"` 计算结果必须为 **`0x29B1`**，线上小端字节序为 **`B1 29`**。

### 2.5 USB 字节流解析要求
- USB CDC 按字节流到达：单次接收回调可能只有半帧，也可能粘连多帧，载荷内部同样可能出现 `0xA5`。
- 解析器须使用环形缓冲或流式状态机：缓存不足时等待补齐；先检查 `len <= 64` 再按 `cmd_id` 校验固定长度与 CRC。
- 长度非法或 CRC 错误时，仅丢弃当前伪帧头（前进 1 字节）并重新同步 `0xA5`，**不得更新目标速度、回显序号或看门狗**。
- 同链路若保留视觉帧 `0x01 / 0x81`，单独分流处理；本车无需等待任何视觉数据。

---

## 3. 上位机 → 下位机：`0x03` 控制与停车心跳帧（26 B）

| 整帧偏移 | 载荷偏移 | 字段 | 类型 | 含义 |
|---:|---:|---|---|---|
| `4` | `0` | `version` | `u8` | 协议版本号，固定为 **`2`** |
| `5` | `1` | `flags` | `u8` | `bit0 (0x01)` 运动使能；`bit1 (0x02)` 请求底盘独立自转；其余保留位必须为 `0` |
| `6` | `2` | `mode` | `u8` | 大 Yaw 控制模式：`0=STOP`、`1=HOLD`、`2=PATROL`、`3=TRACKING` |
| `7` | `3` | `ttl_ms` | `u8` | 本帧有效期（ms），默认 `150`（`0x96`）；`0` 立即失效。MCU 实际有效期取 `min(ttl_ms, 200 ms)` |
| `8–11` | `4–7` | `vx_gimbal_mps` | `f32` | 云台系前向目标线速度（m/s，向前为正） |
| `12–15` | `8–11` | `vy_gimbal_mps` | `f32` | 云台系左向目标线速度（m/s，向左为正） |
| `16–19` | `12–15` | `chassis_rate_rads` | `f32` | 底盘独立自转目标角速度（rad/s，俯视逆时针为正） |
| `20–23` | `16–19` | `patrol_rate_rads` | `f32` | 大 Yaw 相对惯性系目标角速度（rad/s，俯视逆时针为正） |
| `24–25` | — | `crc16` | `u16` | 校验整帧字节 `0–23`（小端） |

### 3.1 `mode` 控制语义

| `mode` | 名称 | 下位机执行行为 |
|---:|---|---|
| `0` | `STOP` | 撤销导航的平移、底盘自转与云台巡逻目标。正常停车心跳为 `flags=0, mode=0`，四个浮点全 `0`，`ttl_ms` 通常仍为 `150` |
| `1` | `HOLD` | **进入该模式时锁存一次当前云台惯性航向**并持续闭环保持，忽略 `patrol_rate_rads`（禁止每收到一帧都重新锁存）。底盘平移与按请求执行的底盘独立自转仍正常生效 |
| `2` | `PATROL` | 大 Yaw 按 `patrol_rate_rads` 跟踪惯性角速度；底盘平移与底盘独立自转仍独立有效。允许 `vx=vy=0` 原地只转云台或双转 |
| `3` | `TRACKING` | 视觉接管预留模式。本车固件不声明能力位 `0x10`，收到使能的 `mode=3` 时必须直接拒绝、停车并置故障位 `0x0020`，**禁止静默降级为 `HOLD`** |

### 3.2 执行优先级与合法性校验
1. **急停与本地保护最高优先级**：急停、硬件保护、非导航档位优先于一切 `0x03` 指令。
2. **停机条件**：`flags & 0x01 == 0`、`mode == 0` 或 `ttl_ms == 0` 时，均立即清除导航目标并受控制动，即使速度字段存在非零残值也不得执行。**严禁将旧 `0x02` 的 `bit2` 坐标系位沿用到 `0x03`**。
3. **底盘自转显式请求规则**：
   - 仅当 `(flags & 0x02) != 0` 且 `|chassis_rate_rads| > 0.0001 rad/s` 时执行底盘独立自转。
   - 未置位 `bit1` 时底盘自转目标固定为 `0`，不得因云台转动而自动触发底盘跟随或小陀螺。
   - 若标志位与速度字段明显矛盾（例如 `bit1 == 0` 但 `|chassis_rate_rads|` 明显非零），按异常命令拒绝，禁止擅自起转。
4. **异常拒收边界（置故障 `0x0020`）**：
   - 任一浮点数为 `NaN / Inf`；
   - `version != 2`、`mode > 3`、保留标志位置位（`(flags & ~0x03) != 0`）；
   - 任一线速度分量 `|v| > 5.0 m/s` 或任一角速度分量 `|w| > 15.0 rad/s`；
   - 出现上述任一异常，必须拒收、撤销当前导航目标、置 `faults |= 0x0020`，且**不能刷新看门狗**。
5. **限幅说明**：上位机串口节点当前默认按分量限幅为平移 `±1.12 m/s`、底盘自转 `±4.86 rad/s`、云台巡逻 `±3.0 rad/s`（通信硬限幅 `±4.9 m/s`、`±14.9 rad/s`）。下位机仍须保留自身的电流、温度、轮速、加速度斜坡与机构限幅；首次联调切勿直接用上限测试。

---

## 4. 坐标系、速度解算与传感器方向

### 4.1 符号与零点约定（ROS REP 103 右手系）
- 线速度：`+X` 向前、`+Y` 向左（m/s）。
- 角度与角速度：俯视**逆时针（左转）为正**，单位分别为 `rad` 和 `rad/s`。
- 大 Yaw 编码器零点：云台口与底盘正前方重合时 $\theta = 0$。
- 相对角定义：$\theta = \psi_{\text{gimbal}} - \psi_{\text{chassis}}$，归一化至 $[-\pi, \pi]$。跨 $\pm\pi$ 边界求导计算 $\omega_{\text{rel}}$ 时，必须使用最短角差或连续展开角，避免产生整圈跳变尖峰。

### 4.2 云台系 → 底盘系解算公式（1 kHz 执行）
上位机已完成从里程计坐标系到云台系的投影。下位机在 **1 kHz 控制循环**中读取最新 $\theta$，将收到的云台系速度变换到实际底盘系后，再送入原有麦克纳姆轮逆解：

$$
\begin{aligned}
v_{x,\text{chassis}} &= \cos(\theta)\,v_{x,\text{gimbal}} - \sin(\theta)\,v_{y,\text{gimbal}} \\
v_{y,\text{chassis}} &= \sin(\theta)\,v_{x,\text{gimbal}} + \cos(\theta)\,v_{y,\text{gimbal}}
\end{aligned}
$$

> **防重复变换提示**：
> - 若原有底盘跟随模块已含此旋转，整条控制链**只保留这一处**；
> - **不要**在下位机叠加 Mid-360 安装角、后置偏移、地图航向或固定 180° 翻转（雷达安装外参统一由上位机处理）；
> - 若编码器原始计数正方向与“俯视逆时针为正”相反，应在读取物理角入口处统一修正全链路符号。

### 4.3 五组无动力台架方向核对表

| 云台相对底盘角 $\theta$ | 收到云台系 $(v_x, v_y)$（m/s） | 预期底盘系 $(v_x, v_y)$（m/s） | 底盘运动方向 |
|---:|---|---|---|
| `0` | `(+0.125, 0)` | `(+0.125, 0)` | 前 |
| `+π/2` | `(+0.125, 0)` | `(0, +0.125)` | 左 |
| `−π/2` | `(+0.125, 0)` | `(0, −0.125)` | 右 |
| `±π` | `(+0.125, 0)` | `(−0.125, 0)` | 后 |
| `+π/2` | `(0, +0.125)` | `(−0.125, 0)` | 后 |

### 4.4 角速度交叉核对与直线测试区分
- **物理一致性**：同一采样周期内近似满足 `gimbal_w ≈ chassis_w + omega_rel`：
  - 底盘以 `+1.0 rad/s` 自转、云台 `HOLD`：预期 `gimbal_w ≈ 0`、`omega_rel ≈ -1.0 rad/s`。
  - 底盘静止、云台以 `+0.5 rad/s` 巡逻：预期 `omega_rel ≈ +0.5 rad/s`，且 `0x83` 的 `SPINTOP` 位为 `0`。
  - 若大 Yaw 电机内环基于相对角速度控制，目标相对速度可由“云台目标惯性角速度 − 实测底盘惯性角速度”得到，避免在惯性闭环内部重复补偿。
- **区分两种直线测试**：固定下发云台系正向速度时，云台转动会改变车辆在世界系的前进方向；验证“云台旋转期间沿楼道走直线”时，由上位机持续实时投影同一世界方向的速度，MCU 每周期只需用最新 $\theta$ 执行上式解算。

---

## 5. 下位机 → 上位机：`0x83` 底盘状态与里程计帧（40 B, 100 Hz）

沿用既有 34 B 载荷布局，每 10 ms 上报一次。

| 整帧偏移 | 载荷偏移 | 字段 | 类型 | 含义 |
|---:|---:|---|---|---|
| `4–7` | `0–3` | `mcu_time_ms` | `u32` | 采样时刻，**毫秒**单调计数（相邻帧须严格递增，禁止连发相同毫秒戳） |
| `8–11` | `4–7` | `vx_mps` | `f32` | 实测底盘系前向速度（m/s） |
| `12–15` | `8–11` | `vy_mps` | `f32` | 实测底盘系左向速度（m/s） |
| `16–19` | `12–15` | `wz_rads` | `f32` | 实测或融合底盘角速度（rad/s） |
| `20–23` | `16–19` | `odom_x_m` | `f32` | 轮式里程计世界系 X（m） |
| `24–27` | `20–23` | `odom_y_m` | `f32` | 轮式里程计世界系 Y（m） |
| `28–31` | `24–27` | `chassis_yaw_rad` | `f32` | 底盘世界系航向角，$[-\pi, \pi]$（rad） |
| `32–35` | `28–31` | `gimbal_rel_yaw_rad` | `f32` | 云台相对底盘角，与 `0x84.theta_rel_rad` 同零点、同符号 |
| `36` | `32` | `robot_mode` | `u8` | `0` 急停、`1` 人工、`2` 人工小陀螺、`3` 待机、`4` 视觉、`5` **雷达导航** |
| `37` | `33` | `status_flags` | `u8` | 状态位掩码，见下表 |
| `38–39` | — | `crc16` | `u16` | 校验整帧字节 `0–37`（小端） |

### 5.1 `status_flags` 位定义与联合门控

| Bit | 掩码（Hex） | 宏名 | 含义 |
|---:|---|---|---|
| `bit0` | `0x01` | `RM_CHASSIS_STATUS_NAV_MODE` | 遥控器已处于雷达导航档（`CL + 下档 ATTI`） |
| `bit1` | `0x02` | `RM_CHASSIS_STATUS_NAV_ACTIVE` | 导航控制生效 |
| `bit2` | `0x04` | `RM_CHASSIS_STATUS_SPINTOP` | 底盘正在执行自转 / 小陀螺 |
| `bit3` | `0x08` | `RM_CHASSIS_STATUS_IMU_ONLINE` | 陀螺仪在线正常 |
| `bit4` | `0x10` | `RM_CHASSIS_STATUS_CAN_OK` | 四轮与大 Yaw CAN 电机在线正常 |
| `bit5` | `0x20` | `RM_CHASSIS_STATUS_RC_ONLINE` | 遥控器在线正常 |

- 进入雷达导航档后，**无需等待第一条运动命令**，即应如实上报 `robot_mode = 5` 与各在线位。
- 上位机按掩码检查 `robot_mode == 5 && (status_flags & 0x39) == 0x39`：
  - 正常待命可为 `0x39`；平移生效可为 `0x3B`；平移与底盘自转同时生效可为 `0x3F`。**严禁写死为常量 `0x39`**。
  - 注意：`0x83.robot_mode`（`5` 表示雷达导航档）与 `0x03/0x84.mode`（`0/1/2/3` 表示控制模式）是两个独立字段。
- **单调性注意**：上位机同时对 `0x83` 校验 `mcu_time_ms` 严格递增（`dt_ms > 0`）和帧头 `seq` 严格递增；若出现同毫秒重复发包或 `seq` 停滞，上位机会拒收并触发 `0x83_timeout`。

---

## 6. 下位机 → 上位机：`0x84` 大 Yaw 与双自转高频反馈帧（32 B, 250 Hz）

每 4 个 1 kHz 控制周期（`4 ms`）锁存一次，所有角度、角速度、时间戳、模式与故障位必须来自**同一采样周期**。反馈字段必须使用实测值或真实估计值，严禁照抄上位机控制目标。USB 发送阻塞时不得阻塞 1 kHz 控制循环，也不得在恢复后积压补发一串重复时间戳的旧帧。

| 整帧偏移 | 载荷偏移 | 字段 | 类型 | 含义 |
|---:|---:|---|---|---|
| `4` | `0` | `version` | `u8` | 固定为 **`2`** |
| `5` | `1` | `caps` | `u8` | 固件真实能力位掩码，见 6.1 |
| `6` | `2` | `mode` | `u8` | 当前实际生效控制模式 `0–3`，故障停机报 `0` |
| `7` | `3` | `echo_seq` | `u8` | 最近一次通过校验并被接受的 `0x03` 帧头 `seq`（含合法 STOP） |
| `8–11` | `4–7` | `mcu_time_us` | `u32` | 采样时刻，**微秒**单调计数（1 MHz 定时器，相邻帧约差 `4000`） |
| `12–15` | `8–11` | `theta_rel_rad` | `f32` | 大 Yaw 相对底盘角 $\theta$，$[-\pi, \pi]$（rad） |
| `16–19` | `12–15` | `omega_rel_rads` | `f32` | 大 Yaw 相对底盘角速度（rad/s） |
| `20–23` | `16–19` | `gimbal_w_rads` | `f32` | 云台惯性系实测 Z 轴角速度（rad/s） |
| `24–27` | `20–23` | `chassis_w_rads` | `f32` | 底盘惯性系实测或估计 Z 轴角速度（rad/s） |
| `28–29` | `24–25` | `faults` | `u16` | 故障位掩码（小端），`0x0000` 表示无故障，见 6.2 |
| `30–31` | — | `crc16` | `u16` | 校验整帧字节 `0–29`（小端） |

### 6.1 `caps` 能力位掩码（`u8`）

| Bit | 掩码（Hex） | 宏名 | 能力定义 |
|---:|---|---|---|
| `bit0` | `0x01` | `RM_SPIN_CAP_PROTO_V2` | 支持 `0x03 / 0x84` V2 帧格式 |
| `bit1` | `0x02` | `RM_SPIN_CAP_GIMBAL_YAW_LOOP` | 具备大 Yaw 1 kHz 惯性闭环与角加速度斜坡 |
| `bit2` | `0x04` | `RM_SPIN_CAP_CHASSIS_INDEP_SPIN` | 具备底盘独立自转角速度闭环 |
| `bit3` | `0x08` | `RM_SPIN_CAP_REL_ENCODER_RATE` | 具备 250 Hz 相对角与相对角速度高频反馈 |
| `bit4` | `0x10` | `RM_SPIN_CAP_TRACKING_ARB` | 可选视觉接管与超时仲裁（**本车固定置 `0`**） |

- 上位机强制要求 `(caps & 0x0F) == 0x0F`；即使只运行 `HOLD` 也须完整实现前四项。缺失能力时保持禁动，**严禁伪造能力位**。
- 编码器失效时必须置 `faults |= 0x0040`，严禁使用假角度维持就绪。

### 6.2 `faults` 故障位掩码（`u16`）

| Bit | 掩码（Hex） | 宏名 | 故障原因 |
|---:|---|---|---|
| `bit0` | `0x0001` | `RM_SPIN_FAULT_IMU_OFFLINE` | IMU 离线或数据异常 |
| `bit1` | `0x0002` | `RM_SPIN_FAULT_CAN_OFFLINE` | CAN 总线或必要电机离线 |
| `bit2` | `0x0004` | `RM_SPIN_FAULT_RC_OFFLINE` | 遥控器离线 |
| `bit3` | `0x0008` | `RM_SPIN_FAULT_ESTOP` | 急停触发 |
| `bit4` | `0x0010` | `RM_SPIN_FAULT_CMD_TIMEOUT` | 控制命令超时 |
| `bit5` | `0x0020` | `RM_SPIN_FAULT_CMD_REJECTED` | 控制命令非法被拒收（含不支持的 `TRACKING`） |
| `bit6` | `0x0040` | `RM_SPIN_FAULT_ENCODER_INVALID` | 相对编码器丢帧或跳变无效 |
| `bit7` | `0x0080` | `RM_SPIN_FAULT_MOTOR_LIMIT` | 过温、堵转、过流等保护 |
| `bit8` | `0x0100` | `RM_SPIN_FAULT_PROTO_CONFLICT` | V1（`0x02`）与 V2（`0x03`）控制源冲突 |
| `bit9–15` | — | 保留 | 固定填 `0` |

- 故障可按位组合，**任意非零值都会触发上位机立即禁动**；真实原因未消除前不得清位。
- 能力位描述固件静态功能，在线状态与运行时故障分别由 `0x83.status_flags` 与 `0x84.faults` 报告。

---

## 7. 状态机、握手、看门狗与恢复规则

```mermaid
stateDiagram-v2
    [*] --> DISARMED: "上电/重连(清目标)"
    DISARMED --> ARMED_STOP: "导航档 && 0x83基础就绪 && faults==0 && 回显合法STOP"
    ARMED_STOP --> HOLD: "0x03(ENABLE=1, mode=HOLD)"
    ARMED_STOP --> PATROL: "0x03(ENABLE=1, mode=PATROL)"
    HOLD --> PATROL: "mode=PATROL"
    PATROL --> HOLD: "mode=HOLD"
    HOLD --> ARMED_STOP: "ENABLE=0 或 mode=STOP"
    PATROL --> ARMED_STOP: "ENABLE=0 或 mode=STOP"
    ARMED_STOP --> DISARMED: "退出导航档或断连"
    HOLD --> DISARMED: "退出导航档或断连(清缓存)"
    PATROL --> DISARMED: "退出导航档或断连(清缓存)"
    ARMED_STOP --> FAULT_STOP: "超时/拒收/硬件故障/0x02冲突"
    HOLD --> FAULT_STOP: "超时/拒收/硬件故障/0x02冲突"
    PATROL --> FAULT_STOP: "超时/拒收/硬件故障/0x02冲突"
    FAULT_STOP --> DISARMED: "故障解除 && 收到新合法STOP"
    DISARMED --> ESTOP: "急停(旁路斜坡)"
    ARMED_STOP --> ESTOP: "急停(旁路斜坡)"
    HOLD --> ESTOP: "急停(旁路斜坡)"
    PATROL --> ESTOP: "急停(旁路斜坡)"
    FAULT_STOP --> ESTOP: "急停(旁路斜坡)"
    ESTOP --> DISARMED: "本地解除急停"
```

1. **上电与重连**：清空所有导航目标、积分残留与待执行缓存，立即持续上报 `0x83` 与 `0x84`。未收到首帧 `0x03` 前不得伪造递增的 `echo_seq`。上位机打开串口后首先发送禁动 STOP 心跳。**`seq == 0` 合法，不可用作“未收到”哨兵值**。
2. **握手回显**：进入导航档后，先接受经校验的合法 STOP 帧并在 `0x84.echo_seq` 中回显其 `seq`，随后才允许执行新的使能运动命令。不要等电机开始转动再回显。示例：收到控制序号 `41`、`42` 后，250 Hz `0x84` 的 `echo_seq` 可依次为 `41, 41, 42, 42, 42`，而 `0x84` 自身的帧头 `seq` 仍逐帧递增。未完成握手前收到的使能命令不得执行。
3. **上位机保持就绪门控**：上位机同时检查两路反馈有效、基础状态与能力满足、`faults == 0`、自转状态一致及近期真实回显。默认门控超时：`0x83` `200 ms`、`0x84` `100 ms`、回显龄（按被确认命令的发送时间计）`200 ms`。重复出现相同 `echo_seq` 不能刷新回显时效。上位机另外要求显式 `drive_enable=true` 且只放行就绪后新到达的运动命令。
4. **MCU 本地看门狗**：按 MCU 本地单调时钟，自上次收到有效新命令起满 `min(ttl_ms, 200 ms)` 时撤销运动、清缓存、主动制动并置 `0x0010`。合法 STOP 维持通信但不延长上一条运动命令有效期；重复、乱序、CRC 错误及非法帧均不得续命；出错或失序的 STOP 不得续命，停车始终优先。
5. **序号与 32 位时间戳回绕**：
   - 同命令字内，8 位模 256 差值 `d = (uint8_t)(curr - prev)`：`1–127` 为前进，`0` 为重复，`128–255` 视为旧帧。
   - 时间差按 32 位无符号模减转有符号（`int32_t(curr - prev)`），自然回绕不得引发跳变或误保护（`0x84` 约 71.58 分钟回绕，`0x83` 约 49.71 天回绕）。
   - 断连、重新入档或上位机重启（新会话从 `seq=0` 开始）时，先停机，并通过新合法 STOP 重建接收序号基准，禁止因序号回退而永久锁死。
6. **控制权切换与冲突保护**：
   - 急停立即旁路斜坡、按硬件急停链路切断驱动力；正常 STOP 清零目标并受控制动。
   - 拨离导航档立即撤销导航控制权，恢复原手动逻辑并继续上报 `0x83/0x84`。
   - 同会话窗口内（建议 `500 ms`）混收 `0x02` 与 `0x03` 时立即停机并置 `faults |= 0x0100`，禁止按最后一帧抢占控制。
7. **故障恢复与自转宽限期**：
   - 故障状态下仍须能校验并回显合法 STOP；通信类故障在原因解除且收到新合法 STOP 后按状态机清除，硬件保护/急停按本地安全规则解除。再次就绪后仅接受全新使能命令，严禁恢复故障前速度。
   - 上位机未请求底盘自转时，若 `0x83.status_flags` 的 `SPINTOP` 位仍为 `1` 且超过上次请求后的 **`300 ms` 宽限期**，上位机将判定 `unexpected_spintop` 并禁动。

---

## 8. STM32 C99 结构体与参考实现（可直接移植）

```c
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/* 帧头与命令字 */
#define RM_FRAME_SOF                    0xA5U
#define RM_FRAME_HEADER_SIZE            4U
#define RM_FRAME_CRC_SIZE               2U
#define RM_FRAME_MAX_PAYLOAD_LEN        64U

#define RM_CMD_CHASSIS_NAV_V1           0x02U  /* 旧版，与 V2 互斥 */
#define RM_CMD_SPIN_NAV                 0x03U  /* V2 上位机 -> MCU (20B payload / 26B frame) */
#define RM_CMD_CHASSIS_STATE            0x83U  /* MCU -> 上位机 (34B payload / 40B frame) */
#define RM_CMD_SPIN_STATE               0x84U  /* V2 MCU -> 上位机 (26B payload / 32B frame) */
#define RM_SPIN_PROTO_VERSION           2U

/* 0x03 flags */
#define RM_SPIN_CMD_ENABLE              (1U << 0)  /* 0x01 */
#define RM_SPIN_CMD_CHASSIS_SPIN_REQ    (1U << 1)  /* 0x02 */
#define RM_SPIN_CMD_FLAGS_KNOWN_MASK    (RM_SPIN_CMD_ENABLE | RM_SPIN_CMD_CHASSIS_SPIN_REQ)

/* 0x03 / 0x84 mode */
#define RM_SPIN_MODE_STOP               0U
#define RM_SPIN_MODE_HOLD               1U
#define RM_SPIN_MODE_PATROL             2U
#define RM_SPIN_MODE_TRACKING           3U

/* 0x83 robot_mode & status_flags */
#define RM_ROBOT_MODE_ESTOP             0U
#define RM_ROBOT_MODE_MANUAL            1U
#define RM_ROBOT_MODE_MANUAL_SPINTOP    2U
#define RM_ROBOT_MODE_IDLE              3U
#define RM_ROBOT_MODE_VISION            4U
#define RM_ROBOT_MODE_RADAR_NAV         5U

#define RM_CHASSIS_STATUS_NAV_MODE      (1U << 0)  /* 0x01 */
#define RM_CHASSIS_STATUS_NAV_ACTIVE    (1U << 1)  /* 0x02 */
#define RM_CHASSIS_STATUS_SPINTOP       (1U << 2)  /* 0x04 */
#define RM_CHASSIS_STATUS_IMU_ONLINE    (1U << 3)  /* 0x08 */
#define RM_CHASSIS_STATUS_CAN_OK        (1U << 4)  /* 0x10 */
#define RM_CHASSIS_STATUS_RC_ONLINE     (1U << 5)  /* 0x20 */
#define RM_CHASSIS_STATUS_REQUIRED_MASK 0x39U

/* 0x84 caps */
#define RM_SPIN_CAP_PROTO_V2            (1U << 0)  /* 0x01 */
#define RM_SPIN_CAP_GIMBAL_YAW_LOOP     (1U << 1)  /* 0x02 */
#define RM_SPIN_CAP_CHASSIS_INDEP_SPIN  (1U << 2)  /* 0x04 */
#define RM_SPIN_CAP_REL_ENCODER_RATE    (1U << 3)  /* 0x08 */
#define RM_SPIN_CAP_TRACKING_ARB        (1U << 4)  /* 0x10 (本车置 0) */
#define RM_SPIN_CAPS_REQUIRED           0x0FU

/* 0x84 faults */
#define RM_SPIN_FAULT_IMU_OFFLINE       (1U << 0)  /* 0x0001 */
#define RM_SPIN_FAULT_CAN_OFFLINE       (1U << 1)  /* 0x0002 */
#define RM_SPIN_FAULT_RC_OFFLINE        (1U << 2)  /* 0x0004 */
#define RM_SPIN_FAULT_ESTOP             (1U << 3)  /* 0x0008 */
#define RM_SPIN_FAULT_CMD_TIMEOUT       (1U << 4)  /* 0x0010 */
#define RM_SPIN_FAULT_CMD_REJECTED      (1U << 5)  /* 0x0020 */
#define RM_SPIN_FAULT_ENCODER_INVALID   (1U << 6)  /* 0x0040 */
#define RM_SPIN_FAULT_MOTOR_LIMIT       (1U << 7)  /* 0x0080 */
#define RM_SPIN_FAULT_PROTO_CONFLICT    (1U << 8)  /* 0x0100 */

#pragma pack(push, 1)
typedef struct {
  uint8_t  version;            /* 整帧 4: 固定 2 */
  uint8_t  flags;              /* 整帧 5: bit0=enable, bit1=chassis_spin_req */
  uint8_t  mode;               /* 整帧 6: 0=STOP, 1=HOLD, 2=PATROL, 3=TRACKING */
  uint8_t  ttl_ms;             /* 整帧 7: 默认 150, 0 立即失效 */
  float    vx_gimbal_mps;      /* 整帧 8..11: m/s, 前正 */
  float    vy_gimbal_mps;      /* 整帧 12..15: m/s, 左正 */
  float    chassis_rate_rads;  /* 整帧 16..19: rad/s, 左正 */
  float    patrol_rate_rads;   /* 整帧 20..23: rad/s, 左正 */
} rm_spin_nav_cmd_t;           /* 20 bytes */

typedef struct {
  uint32_t mcu_time_ms;        /* 整帧 4..7: 毫秒单调时钟 */
  float    vx_mps;             /* 整帧 8..11: 底盘系前向速度 m/s */
  float    vy_mps;             /* 整帧 12..15: 底盘系左向速度 m/s */
  float    wz_rads;            /* 整帧 16..19: 底盘角速度 rad/s */
  float    odom_x_m;           /* 整帧 20..23: 轮式里程计 X (m) */
  float    odom_y_m;           /* 整帧 24..27: 轮式里程计 Y (m) */
  float    chassis_yaw_rad;    /* 整帧 28..31: 底盘世界航向 [-pi, pi] */
  float    gimbal_rel_yaw_rad; /* 整帧 32..35: 云台相对底盘角 [-pi, pi] */
  uint8_t  robot_mode;         /* 整帧 36: 5=RADAR_NAV */
  uint8_t  status_flags;       /* 整帧 37: 状态位掩码 */
} rm_chassis_state_t;          /* 34 bytes */

typedef struct {
  uint8_t  version;            /* 整帧 4: 固定 2 */
  uint8_t  caps;               /* 整帧 5: 能力位掩码 (本车 0x0F) */
  uint8_t  mode;               /* 整帧 6: 当前生效模式 0..3 */
  uint8_t  echo_seq;           /* 整帧 7: 最近合法 0x03 的帧头 seq */
  uint32_t mcu_time_us;        /* 整帧 8..11: 微秒单调时钟 */
  float    theta_rel_rad;      /* 整帧 12..15: 大 Yaw 相对底盘角 [-pi, pi] */
  float    omega_rel_rads;     /* 整帧 16..19: 大 Yaw 相对底盘角速度 rad/s */
  float    gimbal_w_rads;      /* 整帧 20..23: 云台惯性角速度 rad/s */
  float    chassis_w_rads;     /* 整帧 24..27: 底盘惯性角速度 rad/s */
  uint16_t faults;             /* 整帧 28..29: 故障位掩码 */
} rm_spin_state_t;             /* 26 bytes */
#pragma pack(pop)

_Static_assert(sizeof(rm_spin_nav_cmd_t) == 20, "rm_spin_nav_cmd_t must be 20 bytes");
_Static_assert(sizeof(rm_chassis_state_t) == 34, "rm_chassis_state_t must be 34 bytes");
_Static_assert(sizeof(rm_spin_state_t) == 26, "rm_spin_state_t must be 26 bytes");

/* CRC-16/CCITT-FALSE: Poly=0x1021, Init=0xFFFF, RefIn=false, RefOut=false, XorOut=0x0000 */
static inline uint16_t rm_crc16_ccitt_false(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8U;
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000U) != 0U) {
        crc = (uint16_t)((crc << 1U) ^ 0x1021U);
      } else {
        crc = (uint16_t)(crc << 1U);
      }
    }
  }
  return crc;
}

/* 1 kHz 控制循环内：将云台系速度变换至实际底盘系 */
static inline void rm_gimbal_vel_to_chassis(
    float vx_gimbal, float vy_gimbal, float theta_rel_rad,
    float *vx_chassis_out, float *vy_chassis_out) {
  const float c = cosf(theta_rel_rad);
  const float s = sinf(theta_rel_rad);
  *vx_chassis_out = c * vx_gimbal - s * vy_gimbal;
  *vy_chassis_out = s * vx_gimbal + c * vy_gimbal;
}
```

---

## 9. 可逐字节对照的整帧样例（A–H）

均为十六进制，空格仅用于分组，末两字节为小端 CRC-16。**以下均为独立离线编解码测试用例，不是可直接回放的运动脚本；含使能位的样例仅用于隔离解析器验证，严禁直接灌入已上电电机控制链。**

- **A · 停车握手**（上位机 `0x03`，26 B）：`seq=1`, `version=2`, `flags=0x00`, `mode=0(STOP)`, `ttl_ms=150`, 四浮点全 `0`，CRC=`0x2136`
  ```text
  A5 03 14 01  02 00 00 96  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  36 21
  ```

- **B · 底盘就绪**（MCU `0x83`，40 B）：`seq=32(0x20)`, `mcu_time_ms=1000`, 七浮点全 `0`, `robot_mode=5`, `status_flags=0x39`，CRC=`0x9F12`
  ```text
  A5 83 22 20  E8 03 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  05 39  12 9F
  ```

- **C · 回显 A**（MCU `0x84`，32 B）：`seq=15(0x0F)`, `version=2`, `caps=0x0F`, `mode=0(STOP)`, `echo_seq=1`, `mcu_time_us=1000000`（与 B 同采样时刻）, 四浮点全 `0`, `faults=0x0000`，CRC=`0xF948`
  ```text
  A5 84 1A 0F  02 0F 00 01  40 42 0F 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00  48 F9
  ```

- **D · HOLD 平移**（上位机 `0x03`，26 B）：`seq=2`, `flags=0x01`, `mode=1(HOLD)`, `ttl_ms=150`, `vx=+0.125 m/s`, 其余为 `0`，CRC=`0xDECE`
  ```text
  A5 03 14 02  02 01 01 96  00 00 00 3E  00 00 00 00  00 00 00 00  00 00 00 00  CE DE
  ```

- **E · 仅云台巡逻**（上位机 `0x03`，26 B）：`seq=3`, `flags=0x01`（底盘自转请求位为 `0`）, `mode=2(PATROL)`, `ttl_ms=150`, `vx=vy=chassis_rate=0`, `patrol_rate=+0.5 rad/s`，CRC=`0x731B`
  ```text
  A5 03 14 03  02 01 02 96  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 3F  1B 73
  ```

- **F · 平移与双自转**（上位机 `0x03`，26 B）：`seq=42(0x2A)`, `flags=0x03`, `mode=2(PATROL)`, `ttl_ms=150`, `vx=+0.5`, `vy=-0.25`, `chassis_rate=+2.5`, `patrol_rate=+2.0`，CRC=`0x455A`
  ```text
  A5 03 14 2A  02 03 02 96  00 00 00 3F  00 00 80 BE  00 00 20 40  00 00 00 40  5A 45
  ```

- **G · 运动反馈**（MCU `0x84`，32 B）：`seq=16(0x10)`, `caps=0x0F`, `mode=2`, `echo_seq=42(0x2A)`, `mcu_time_us=1000000`, `theta_rel=+0.5`, `omega_rel=-1.5`, `gimbal_w=+2.0`, `chassis_w=+3.5`, `faults=0x0000`（实测示例，可与目标不同），CRC=`0x5827`
  ```text
  A5 84 1A 10  02 0F 02 2A  40 42 0F 00  00 00 00 3F  00 00 C0 BF  00 00 00 40  00 00 60 40  00 00  27 58
  ```

- **H · CAN 故障停机**（MCU `0x84`，32 B）：`seq=17(0x11)`, `caps=0x0F`, `mode=0(STOP)`, `echo_seq=42(0x2A)`, `mcu_time_us=1004000`（较 G 晚 4000 μs）, `theta_rel=+0.5`, 三角速度为 `0`, `faults=0x0002`，CRC=`0x6647`
  ```text
  A5 84 1A 11  02 0F 00 2A  E0 51 0F 00  00 00 00 3F  00 00 00 00  00 00 00 00  00 00 00 00  02 00  47 66
  ```

---

## 10. 联调验收与故障定位

### 10.1 无动力只读首连（上位机侧）
**务必先断开电机动力，仅保留主控板通信，且保持硬件急停可用。** 确认原串口进程已退出后，在上位机工作区根目录运行（按实际串口设备号修改）：

```bash
source scripts/env.sh
ros2 run rm_serial_driver spin_serial_node --ros-args -p serial_port:=/dev/ttyACM0 -p drive_enable:=false
```

另开终端查看诊断状态：

```bash
ros2 topic echo /diagnostics
```

重点关注 `rm_serial_driver: Spin V2 Link (0x03/0x84)`。此时 `drive_enable=false`、`ready=false` 属正常现象；断开电机动力可能真实触发 CAN 离线故障，**禁止为通过测试而屏蔽故障位**。

### 10.2 常见诊断 `reason` 排查表

| 指标或 `reason` | 优先核对项 |
|---|---|
| `rx_0x83_hz` / `rx_0x84_hz` / `tx_0x03_hz` | 稳态应分别约 `100` / `250` / `100`；核对 `crc_errors`、`out_of_order`、`tx_errors` 不持续增长 |
| `no_v2_firmware_0x84` / `0x84_timeout` | `0x84` 命令字、32 B 整帧、4 ms 周期、USB 发送阻塞 |
| `0x84_out_of_order` | `0x84` 独立 `seq`、`mcu_time_us` 严格递增不重复、USB 积压补发旧帧或传输延迟超过 100 ms |
| `0x83_timeout` | `0x83` 40 B 整帧、10 ms 周期，以及 **`mcu_time_ms` 与帧头 `seq` 是否严格单调递增** |
| `0x83_mode_or_status_invalid` | `robot_mode == 5`、`(status_flags & 0x39) == 0x39` 与真实在线状态 |
| `insufficient_caps` / `mcu_fault_nonzero` | 核对 `caps & 0x0F == 0x0F` 及 `faults` 非零位，逐位消除真实原因 |
| `echo_seq_stale_or_unconfirmed` | 是否在待机/禁动时回显 STOP、是否误把 `0x84` 自身 `seq` 填成 `echo_seq` |
| `unexpected_spintop` | 是否误将云台巡逻当底盘小陀螺置位 `SPINTOP`、是否有旧控制器抢占 |

### 10.3 下位机交付验收清单
- [ ] 提供固件版本、大 Yaw 编码器零位与正方向定义、控制周期及 `0x03/0x83/0x84` 各自收发计数。
- [ ] 提供至少一段带时间戳的双向原始十六进制抓包，覆盖上电、STOP 回显、进入导航档、退出导航档，并标明真实故障位与采样时间单位。
- [ ] 电机禁能下通过 A–H 编解码、分包粘包、错误 CRC、错误长度、重复/旧序号、32 位时间戳回绕与断线重连测试，确认异常输入不会续命。
- [ ] 无动力台架核对第 4.3 节五组方向并记录旋转前后底盘速度目标；验证云台跨 $\pm\pi$ 时 `omega_rel` 无整圈跳变。
- [ ] 在机械固定、车轮悬空、云台旋转范围清空、硬件急停可用且现场人员确认后，分项验证低速 `HOLD` 平移、仅云台 `PATROL`、仅底盘自转与双自转，记录实测速度与制动时间。
- [ ] 验证断开发送、模拟编码器异常（`0x0040`）、触发急停及切回手动均立即撤销导航目标，恢复后不会重放旧速度。
