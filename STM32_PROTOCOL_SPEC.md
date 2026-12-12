# STM32 下位机串口对接与控制编写规范

本文档与上位机 `vision_serial`（[protocol.cpp](src/vision_serial/src/protocol.cpp)）及 C99 协议头文件 [stm32_protocol.h](src/vision_serial/include/vision_serial/stm32_protocol.h) 严格一致。下位机按本规范编写，即可与上位机直接通信并跑通云台追踪。

---

## 1. 物理接口与基本约定

| 项目 | 要求 |
| --- | --- |
| 接口类型 | USB 虚拟串口（CDC-ACM，推荐）或 UART 转 USB |
| 波特率与帧格式 | **`921600` bps，8 数据位，无校验，1 停止位（8N1），无硬件流控**（若下位机使用其他波特率，上位机改 `auto_aim_params.yaml` 中的 `baud_rate` 即可） |
| 字节序 | **小端（Little-Endian）**，IEEE 754 单精度 `float`（STM32 Cortex-M 原生一致） |
| 结构体对齐 | **1 字节紧密打包**（`#pragma pack(push, 1)` / `__attribute__((packed))`） |
| 协议头文件 | 直接将 `src/vision_serial/include/vision_serial/stm32_protocol.h` 拷入 STM32 工程使用 |

---

## 2. 坐标系与角度定义（最关键，务必核对！）

上位机全部采用 **ROS REP 103 右手坐标系**，所有角度单位均为 **弧度（rad）**，**不是角度（deg）**：

| 角度 | 物理意义 | 正方向规定（站在云台后方朝前看） | 常见踩坑 |
| --- | --- | --- | --- |
| **`yaw`** | 偏航角（绕竖直 Z 轴） | **向左转（俯视逆时针）为正** | 很多陀螺仪向右为正，若是则需取反 `-yaw` |
| **`pitch`** | 俯仰角（绕水平 Y 轴） | **向下低头为正，向上抬头为负** | **最容易反！** 若你的 IMU 抬头为正，上报前必须取反 `-pitch`，收到指令后也取反 |
| **`roll`** | 横滚角（绕前后 X 轴） | **向右侧倾为正** | 暂未做横滚补偿时可先填 `0.0f` |

### 坐标系与绝对角要求

1. **同一世界系绝对角**：下位机上报的 `(yaw, pitch, roll)` 必须是 **IMU 惯性世界系下的绝对角度**；上位机下发的 `(yaw, pitch)` 也是**同一世界系下的绝对目标角度**（**不是**相对误差 `delta_yaw / delta_pitch`）。
2. **跨 ±π 过零点处理**：
   - 上位机解算目标 `yaw` 时会自动围绕下位机当前 `yaw` 就近展开（避免跨 ±π 绕远路）。
   - 下位机在 PID 算误差时，也强烈建议做一次最短角归一化：
     ```c
     static float wrap_pi(float angle) {
       while (angle >  3.14159265f) angle -= 6.28318531f;
       while (angle < -3.14159265f) angle += 6.28318531f;
       return angle;
     }
     // PID 误差：
     float yaw_err = wrap_pi(cmd.yaw - imu_yaw);
     ```
3. **当前上位机处于「纯追踪模式」**：`gravity = 0`、`drag_k = 0`、`system_latency_ms = 0`，上位机下发的 `(yaw, pitch)` 就是纯粹对准装甲板中心的几何角度，不含弹道抬枪。

---

## 3. 通用帧结构与 CRC-16 校验

每一帧（双向通用）格式如下：

| 字节偏移 | 字段 | 类型 | 长度 | 说明 |
| --- | --- | --- | --- | --- |
| `0` | `sof` | `uint8_t` | 1 | 固定帧头 **`0xA5`** |
| `1` | `cmd_id` | `uint8_t` | 1 | 命令字：`0x01` 上位机→下位机；`0x81` 下位机→上位机（欧拉角）；`0x82`（可选四元数） |
| `2` | `len` | `uint8_t` | 1 | `payload` 字节数（最大 64） |
| `3` | `seq` | `uint8_t` | 1 | 8 位递增帧序号（0~255 循环，用于查丢包） |
| `4 .. 4+len-1` | `payload` | 结构体 | `len` | 紧密打包的小端载荷 |
| `4+len .. 5+len` | `crc16` | `uint16_t` | 2 | **小端**（低字节在前，高字节在后），覆盖字节 `0 .. 4+len-1` |

### CRC-16/CCITT-FALSE 参数与自检向量

- 算法：`CRC-16/CCITT-FALSE`（Poly `0x1021`，Init `0xFFFF`，RefIn `false`，RefOut `false`，XorOut `0x0000`），代码见 `stm32_protocol.h` 中的 `rm_crc16_ccitt_false()`。
- **自检测试向量（强烈建议上电先跑一次）**：
  - 输入 9 字节 ASCII `"123456789"`（`{0x31,0x32,0x33,0x34,0x35,0x36,0x37,0x38,0x39}`）
  - 正确返回值必须是 **`0x29B1`**（线上传输时低字节 `0xB1` 在前、高字节 `0x29` 在后）。

---

## 4. 下位机 → 上位机：云台状态帧（`cmd_id = 0x81`）

- **发送频率**：建议 **`200 ~ 500 Hz`**（例如 2 ms 或 5 ms 定时发送），越稳定越好，上位机据此构建 `odom → gimbal_link` 动态 TF。
- **总帧长**：`4 + 23 + 2 = 29` 字节（`len = 23`）。

| Payload 偏移 | 字段 | 类型 | 字节 | 说明 | 纯追踪阶段推荐填法 |
| --- | --- | --- | --- | --- | --- |
| `0..3` | `mcu_time_ms` | `uint32_t` | 4 | 下位机毫秒时间戳（如 `HAL_GetTick()`） | 填 `HAL_GetTick()` |
| `4..7` | `yaw` | `float` | 4 | 当前云台世界系偏航角（rad，向左为正） | IMU 实测值 |
| `8..11` | `pitch` | `float` | 4 | 当前云台世界系俯仰角（rad，**低头为正**） | IMU 实测值（注意符号） |
| `12..15` | `roll` | `float` | 4 | 当前云台世界系横滚角（rad，右倾为正） | IMU 实测值或 `0.0f` |
| `16..19` | `bullet_speed` | `float` | 4 | 弹速（m/s），未知填 `0.0f` | 暂填 `25.0f` 或 `0.0f` |
| `20` | `enemy_color` | `uint8_t` | 1 | `0`=打蓝，`1`=打红，`255`=红蓝都识别 | 测试阶段填 **`255`** |
| `21` | `mode` | `uint8_t` | 1 | 自瞄模式号（自定义，暂留扩展） | 暂填 `1` |
| `22` | `fire_allowed` | `uint8_t` | 1 | 下位机是否允许开火（`0`=禁止，`1`=允许） | 纯追踪阶段填 **`0`** |

> **可选 `cmd_id = 0x82`（四元数状态帧，`len = 27`，总长 33 字节）**：如果你的 IMU 直接输出 `odom → gimbal_link` 的单位四元数 `(qx, qy, qz, qw)`，也可以用 `rm_gimbal_state_quat_payload_t` 发 `0x82` 帧，上位机自动识别，免去欧拉角万向锁。

---

## 5. 上位机 → 下位机：云台控制帧（`cmd_id = 0x01`）

- **接收频率**：有图像推理时约 **`100+ Hz`**；上位机超过 200 ms 无目标时，也会以 `100 Hz` 发送安全心跳帧（`tracking=0, fire=0`）。
- **总帧长**：`4 + 14 + 2 = 20` 字节（`len = 14`）。

| Payload 偏移 | 字段 | 类型 | 字节 | 说明 | 纯追踪阶段下位机动作 |
| --- | --- | --- | --- | --- | --- |
| `0..3` | `yaw` | `float` | 4 | 目标绝对偏航角（rad，向左为正） | `tracking==1` 时作为 Yaw 姿态环目标 |
| `4..7` | `pitch` | `float` | 4 | 目标绝对俯仰角（rad，**低头为正**） | `tracking==1` 时限幅后作为 Pitch 姿态环目标 |
| `8` | `fire` | `uint8_t` | 1 | `1`=请求发射，`0`=不发射 | **纯追踪阶段直接忽略** |
| `9` | `tracking` | `uint8_t` | 1 | `1`=已锁定目标，`0`=未锁定/丢目标 | 仅当 `tracking==1` 时接管云台角度 |
| `10..13` | `distance` | `float` | 4 | 目标距离（m） | 可选显示/调试用 |

---

## 6. 下位机软件编写必须满足的 5 条安全与健壮性要求

1. **必须用流式状态机逐字节/环形缓冲解包**：
   - USB CDC 或 UART DMA 中断可能会把一帧 20 字节拆成两段，或把两帧粘成 40 字节；**严禁假设一次回调恰好是 1 帧 20 字节**。
   - 若 CRC 校验失败，仅丢弃当前 1 字节 `0xA5` 后继续向后找下一个 `0xA5`（防止假帧头导致后续好帧丢失）。
2. **数值合法性与机械限位保护（防撞车！）**：
   - 使用前必须检查 `isfinite(cmd.yaw) && isfinite(cmd.pitch)`（排除 `NaN`/`Inf`）。
   - 对 `cmd.pitch` 必须做**硬软件限位钳位**（例如 `[PITCH_MIN_RAD, PITCH_MAX_RAD]`），切勿把未限幅的角度直接给电机！
3. **通信超时看门狗（必须）**：
   - 记录每次收到合法 `0x01` 帧的系统时间 `last_rx_ms = HAL_GetTick()`。
   - 连续 200 ms 无有效帧时，强制本地命令为 `tracking = 0, fire = 0`。OFF 档请求双轴停止并锁定板载动力，恢复前需要遥控回到 HL 后重新选择档位。
   - OFF 入档后先收到新 `tracking = 0` 心跳，待反馈和停机指令确认后才允许动作。后续收到 `tracking = 0` 时，大 Yaw 请求失能，Pitch 发送零输出。
4. **手动开关优先（安全急停）**：
   - 只有通过 OFF 档动力互锁且 `tracking == 1`、命令未超时时，才允许云台输出。从 OFF 切换到 CL 时，先经过 HL 回中确认，再进入手动控制。
5. **角度符号转换集中在一处**：
   - 把 IMU 坐标系到 ROS REP 103 的正负号转换封装在发帧前、收帧后的同一对函数里，避免多处取反搞乱。

---

## 7. STM32 C99 参考代码（可直接集成）

### 7.1 发送 `0x81` 云台状态帧

```c
#include "stm32_protocol.h"

static uint8_t g_tx_seq = 0;

void vision_send_gimbal_state(float imu_yaw_rad, float imu_pitch_rad, float imu_roll_rad,
                              float bullet_speed, uint8_t enemy_color, uint8_t fire_allowed)
{
  rm_gimbal_state_euler_payload_t payload;
  payload.mcu_time_ms  = HAL_GetTick();
  /* 若 IMU 方向与 REP 103 相反，请在此处统一加负号 */
  payload.yaw          = imu_yaw_rad;    /* 向左(逆时针)为正 */
  payload.pitch        = imu_pitch_rad;  /* 低头为正，抬头为负 */
  payload.roll         = imu_roll_rad;   /* 右倾为正 */
  payload.bullet_speed = bullet_speed;
  payload.enemy_color  = enemy_color;    /* 测试阶段填 RM_COLOR_UNKNOWN (255) */
  payload.mode         = 1u;
  payload.fire_allowed = fire_allowed ? 1u : 0u;

  uint8_t tx_buf[RM_PROTO_HEADER_SIZE + sizeof(payload) + RM_PROTO_CRC_SIZE];
  size_t len = rm_pack_frame(tx_buf, sizeof(tx_buf),
                             RM_PROTO_CMD_GIMBAL_STATE_EULER, g_tx_seq++,
                             &payload, (uint8_t)sizeof(payload));
  /* 通过 USB CDC 或 UART DMA 发送 tx_buf[0..len-1] */
  // CDC_Transmit_FS(tx_buf, (uint16_t)len);
  // HAL_UART_Transmit_DMA(&huart1, tx_buf, (uint16_t)len);
}
```

### 7.2 流式解析 `0x01` 云台控制帧（支持粘包、半包、错位重同步）

```c
#include <math.h>
#include <string.h>
#include "stm32_protocol.h"

typedef struct {
  uint8_t buf[128];
  size_t  size;
  rm_gimbal_command_payload_t latest_cmd;
  uint32_t last_rx_ms;
  uint32_t valid_cnt;
  uint32_t crc_err_cnt;
} vision_rx_parser_t;

void vision_rx_feed(vision_rx_parser_t * p, const uint8_t * data, size_t len, uint32_t now_ms)
{
  for (size_t i = 0; i < len; ++i) {
    if (p->size >= sizeof(p->buf)) {
      /* 缓冲区满时丢弃最旧一半，防止溢出 */
      memmove(p->buf, p->buf + sizeof(p->buf) / 2, sizeof(p->buf) / 2);
      p->size = sizeof(p->buf) / 2;
    }
    p->buf[p->size++] = data[i];
  }

  size_t offset = 0;
  while (offset < p->size) {
    if (p->buf[offset] != RM_PROTO_SOF) {
      ++offset;
      continue;
    }
    if (p->size - offset < RM_PROTO_HEADER_SIZE) {
      break;  /* 帧头未收全，等后续字节 */
    }
    uint8_t cmd_id      = p->buf[offset + 1];
    uint8_t payload_len = p->buf[offset + 2];
    if (payload_len > RM_PROTO_MAX_PAYLOAD) {
      ++offset;  /* 非法长度，丢弃假帧头继续找 */
      continue;
    }
    size_t frame_len = RM_PROTO_HEADER_SIZE + (size_t)payload_len + RM_PROTO_CRC_SIZE;
    if (p->size - offset < frame_len) {
      break;  /* 半包，等后续字节 */
    }

    uint16_t expect_crc = rm_crc16_ccitt_false(p->buf + offset, RM_PROTO_HEADER_SIZE + payload_len);
    uint16_t actual_crc = (uint16_t)p->buf[offset + RM_PROTO_HEADER_SIZE + payload_len] |
                          ((uint16_t)p->buf[offset + RM_PROTO_HEADER_SIZE + payload_len + 1] << 8);
    if (actual_crc != expect_crc) {
      p->crc_err_cnt++;
      ++offset;  /* CRC 失败，丢弃 1 字节重同步 */
      continue;
    }

    if (cmd_id == RM_PROTO_CMD_GIMBAL_COMMAND &&
        payload_len == sizeof(rm_gimbal_command_payload_t)) {
      rm_gimbal_command_payload_t cmd;
      memcpy(&cmd, p->buf + offset + RM_PROTO_HEADER_SIZE, sizeof(cmd));
      if (isfinite(cmd.yaw) && isfinite(cmd.pitch) && isfinite(cmd.distance)) {
        p->latest_cmd = cmd;
        p->last_rx_ms = now_ms;
        p->valid_cnt++;
      }
    }
    offset += frame_len;
  }

  if (offset > 0) {
    memmove(p->buf, p->buf + offset, p->size - offset);
    p->size -= offset;
  }
}
```

---

## 8. 写完下位机后的 4 步联调验收清单

1. **CRC 自检**：在 STM32 上确认 `rm_crc16_ccitt_false((const uint8_t *)"123456789", 9) == 0x29B1`。
2. **只读不动（验证 `0x81` 上行与角度方向）**：
   - 插上串口（如 `/dev/ttyACM0`），**电控保持云台失能/手动**；
   - 上位机启动：
     ```bash
     cd /home/iceandwatersoul/RM/云台控制上位机/vision_validation_ws
     source /opt/ros/jazzy/setup.bash
     source install/local_setup.bash
     ros2 launch vision_bringup auto_aim.launch.py \
       source:=mvs serial_mock:=false serial_port:=/dev/ttyACM0 debug:=true
     ```
   - 终端执行 `ros2 topic echo /serial/gimbal_state --qos-profile sensor_data`，确认：
     - 频率稳定在 200~500 Hz，终端 1 无 `crc_err` 警告；
     - 手扳云台**向左转 → `yaw` 增大**；
     - 手扳云台**向下低头 → `pitch` 增大**。
3. **验证 `0x01` 下行与解算方向**：
   - 终端执行 `ros2 topic echo /vision/gimbal_command --qos-profile sensor_data`，把大装甲板放正前方：
     - `tracking` 变为 `true`；
     - 板子**左移 → `yaw` 增大**；板子**抬高 → `pitch` 减小（更负）**；
     - STM32 调试器里观察 `parser.valid_cnt` 持续递增、`crc_err_cnt == 0`。
4. **开启电机闭环追踪**：
   - 上述方向 100% 核对正确后，切入自瞄模式，先追静止板子、再慢速移动板子，验证云台丝滑跟踪无反向发散。

---

> **底盘雷达自主导航扩展**：同一条 USB-C 链路现已扩展支持底盘导航控制帧（`0x02`）与 `100 Hz` 底盘里程计状态帧（`0x83`），在遥控器 **`CL + 右下档 ATTI`** 下激活。详见 [RADAR_NAV_PROTOCOL.md](RADAR_NAV_PROTOCOL.md)。
