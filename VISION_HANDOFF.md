# 云台视觉追踪下位机对接说明（给上位机）

下位机固件已严格按照 [STM32_PROTOCOL_SPEC.md](STM32_PROTOCOL_SPEC.md) 完成开发，并通过 USB-C 端到端双向通信与双轴实机闭环测试。上位机直接插线即可联调。

---

## 1. 物理接口与串口参数

| 项目 | 参数 / 说明 |
| --- | --- |
| 物理接口 | 主控板（CtrBoard-H7）板载 **USB-C**（PA11/PA12，STM32 USB CDC-ACM） |
| USB 设备标识 | `VID = 0x0483`，`PID = 0x5740` |
| 串口设备名 | Linux 通常为 `/dev/ttyACM0`（Windows 为对应 COM 口） |
| 波特率与格式 | `921600` bps，`8N1`，无硬件流控（CDC-ACM 实际走 USB 传输） |
| 字节序与对齐 | 小端（Little-Endian），1 字节紧密打包 |
| 校验算法 | `CRC-16/CCITT-FALSE`（Poly `0x1021`，Init `0xFFFF`，已通过 `"123456789" -> 0x29B1` 上电自检） |

---

## 2. 通信协议与当前字段定义

### 2.1 下位机 → 上位机：云台状态帧（`cmd_id = 0x81`，29 字节）
- **实测发送频率**：约 **246 ~ 250 Hz**（4 ms 周期），**无论遥控器处于哪个档位（HL / CL / OFF）上电后均持续上报**，确保上位机 `odom -> gimbal_link` 动态 TF 不中断。
- **坐标系**：已严格对齐 **ROS REP 103 右手世界系绝对角（单位：rad）**，方向已实机验证：
  - `yaw`：**向左转（俯视逆时针）为正**，范围 $[-\pi, \pi]$；
  - `pitch`：**向下低头为正，向上抬头为负**，水平位置为 `0.0 rad`（已实机标定水平零点）；
  - `roll`：**向右侧倾为正**。
- **姿态融合说明**：外置 IMU 装在 Yaw 底座（随 Yaw 旋转，不随 Pitch 俯仰），下位机已自动完成 `world_pitch = imu_pitch + pitch_encoder_rel` 融合，**上位机无需做额外补偿**，直接使用 `0x81` 上报的世界系角度即可。
- **当前纯追踪阶段固定字段**：
  - `bullet_speed = 0.0f`
  - `enemy_color = 255`（红蓝都识别）
  - `mode = 1`
  - `fire_allowed = 0`（禁止开火）

### 2.2 上位机 → 下位机：云台控制帧（`cmd_id = 0x01`，20 字节）
- **期望发送频率**：建议 **`100+ Hz`**；无目标时上位机需继续以 `100 Hz` 发送 `tracking = 0, fire = 0` 安全心跳帧。
- **字段处理**：
  - `yaw`、`pitch`：世界系**绝对目标角度（rad）**，下位机自动做最短角过 $\pm\pi$ 归一化（`wrap_pi`）与 `isfinite()` 合法性过滤；
  - `tracking`：`1` = 锁定并追踪目标，`0` = 丢目标/空闲；
  - `fire`：纯追踪阶段下位机直接忽略；
  - `distance`：已解析保存，当前纯追踪不参与控制。
- **健壮性**：下位机采用流式状态机逐字节解包，支持半包、粘包与假帧头 1 字节重同步；超过 **200 ms** 未收到合法 `0x01` 帧自动触发超时保护（置 `tracking = 0`）。

---

## 3. 云台执行器特性与软限位

| 轴 | 硬件 | 软限位 / 速度能力 | 备注 |
| --- | --- | --- | --- |
| **Yaw（大 Yaw）** | CAN1 达妙 DM-J8006-2EC（MIT 模式，反馈 `0x005`） | 以车头标定值为中心限制在 `±120°`，限速 `2.5 rad/s`（约 `143°/s`） | 实测角度超出行程触发停机锁定 |
| **Pitch** | CAN2 GM6020（反馈 `0x206`） | 世界俯仰角与编码器相对俯仰角均检查 **`[-0.61 rad, +0.44 rad]`** | 任一角度触及边界时禁止继续向外施力 |

- **实机验证指标**：
  - 模拟上位机实测连续收发 `9714` 帧 `0x01`，**零丢包、`crc_err = 0`**；
  - 静态目标定位稳态误差约 **`0.4°`**（Yaw 与 Pitch 均已验证）；
  - **无观测与通信失效**：`tracking = 0` 时云台请求零输出或失能。通信或必要反馈超时会锁定输出并切断板载动力。撤力时轴可能因重力运动。

---

## 4. 遥控器档位与联调安全操作

下位机遵循**遥控器手动急停绝对优先**原则：

| 遥控器 `switch_high` | 模式 | 底盘 | 云台（大 Yaw + Pitch） |
| --- | --- | --- | --- |
| **`HL`（中/安全档）** | **安全档，关断板载两路 XT30** | 请求零电流停机 | 请求大 Yaw 失能、Pitch 零输出 |
| **`CL`** | 手动模式 | 正常麦轮控制 | 大 Yaw 右杆手动、Pitch 零输出 |
| **`OFF`** | **视觉自瞄追踪** | 强制零电流停机 | **接受上位机 `0x01` 双轴闭环追踪** |

切入 OFF 后需要一帧新收到的 `tracking=0` 心跳、反馈就绪和停机帧确认，随后才允许动作。`tracking=0` 请求大 Yaw 失能和 Pitch 零输出，即使停止帧和下一帧在同一批 USB 数据中也会先处理停止。视觉、IMU 或 CAN 故障触发动力锁定后，四个摇杆轴回中，在 HL 保持至少 150 ms，再重新选择档位。

### 推荐现场联调流程
1. **保持遥控在 `HL` 档**，将板载 USB-C 接入上位机，启动上位机节点：
   ```bash
   ros2 launch vision_bringup auto_aim.launch.py \
     source:=mvs serial_mock:=false serial_port:=/dev/ttyACM0 debug:=true
   ```
2. **只读核对上行 `0x81`**：
   ```bash
   ros2 topic echo /serial/gimbal_state --qos-profile sensor_data
   ```
   确认频率约 `250 Hz`、无 `crc_err`；手扳云台确认**左转 `yaw` 增大、低头 `pitch` 增大**。
3. **核对下行 `0x01` 解算方向**：
   ```bash
   ros2 topic echo /vision/gimbal_command --qos-profile sensor_data
   ```
   将装甲板置于镜头前，确认 `tracking` 为 `true`，板子左移 `yaw` 增大、板子抬高 `pitch` 减小（更负）。
4. **确认动力隔离**。接线、检修和烧录时保持 HL 并物理断开电机动力。板载 XT30 关断无法切断外接独立电源。发生故障后保持 HL，查明原因再恢复。

---

## 5. 排障与辅助工具（仓库内）
- `_tools/mock_vision_host.py`：Windows 侧模拟上位机（100 Hz 发 `0x01` + 实时收 `0x81`，支持直接输入 `yaw, pitch` 角度测试）。
- `_tools/read_vision.py`：通过 SWD（pyOCD）无侵入读取下位机 `dbg_vision`，可实时查看 `crc_self_test_ok`、`rx_valid_cnt`、`rx_crc_err_cnt`、`imu_online`、`pitch_online`、`yaw_online`、目标与实测角度。
- 若需调整符号、水平零点、Pitch 软限位或大 Yaw 行程上限，所有参数均集中在 [Core/Inc/vision_config.h](Core/Inc/vision_config.h)。
