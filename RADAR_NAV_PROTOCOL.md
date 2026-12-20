# 雷达自主导航上下位机 USB 通信协议规范

本文档定义上位机（雷达 SLAM / 路径规划 / ROS 2 Nav2 等）与本仓库 STM32H723 下位机之间的 **USB-C 虚拟串口二进制通信协议**。协议与下位机 [stm32_protocol.h](Core/Inc/stm32_protocol.h)、[vision_link.c](Core/Src/vision_link.c) 及 [chassis_control.c](Core/Src/chassis_control.c) 严格一致，并与原有视觉自瞄协议（`0x01 / 0x81`，详见 [STM32_PROTOCOL_SPEC.md](STM32_PROTOCOL_SPEC.md)）**共用同一条 USB-C 链路、互不冲突**。

---

## 1. 遥控器档位与进入条件

| 左拨杆 | 右拨杆 | 模式下位机行为 |
| --- | --- | --- |
| **`HL`** (`HIGH=2`) | 任意 | **最高优先级硬件急停**：立即切断板载两路 XT30 动力并停机 |
| **`CL`** (`HIGH=3`) | 最上档 (`LOW=1`) | 人工普通行走 + IMU 大 Yaw 稳像 |
| **`CL`** (`HIGH=3`) | 中档 (`LOW=3`) | 人工全速小陀螺 + IMU 大 Yaw 稳像 |
| **`CL`** (`HIGH=3`) | **最下档 `ATTI` (`LOW=2`)** | **雷达自主控制模式（`robot_mode = 5`）**：下位机按 USB 收到的 `0x02` 底盘速度指令正常行走（复用三层 `LQR + PID + 1kHz MIT` 底盘控制），大 Yaw 保持 IMU 稳像 |
| **`OFF`** (`HIGH=1`) | 任意 | 视觉追踪档（底盘停机，云台由 `0x01` 接管） |

### 安全保护约定（上位机必读）
1. **200 ms 通信看门狗**：在 `CL + 下档 ATTI` 下，若超过 **`200 ms`** 未收到合法 `0x02` 帧，或收到的帧中 `flags` 未置 `RM_NAV_FLAG_ENABLE (bit0)`，下位机自动执行 **MIT 主动平滑制动**直至停稳归零。
2. **心跳发送频率**：建议上位机以 **`50 ~ 100 Hz`**（每 `10 ~ 20 ms` 一帧）持续发送 `0x02` 帧；不需要移动时请发送 `vx=0, vy=0, wz=0, flags=0`（安全停止心跳帧）。
3. **反馈互锁**：若 4 个底盘轮（`0x201~0x204`）或大 Yaw（`0x005`）任一 CAN 反馈离线，下位机强制零电流保护，并在 `0x83` 反馈帧中将 `RM_CHASSIS_STATUS_CAN_OK` 置 `0`。

---

## 2. 物理接口与坐标系规范

| 项目 | 规格 |
| --- | --- |
| 物理接口 | 主控板载 **USB-C 虚拟串口（CDC-ACM）**，设备 ID：`VID_0483&PID_5740`（Linux 下通常为 `/dev/ttyACM0`） |
| 串口参数 | **`921600` bps，8N1，无硬件流控**（USB CDC 下波特率仅作端口打开配置，实际走 USB HS 传输） |
| 字节序与对齐 | **小端（Little-Endian）**，IEEE 754 `float`，**1 字节紧密打包**（`#pragma pack(push, 1)`） |
| 坐标系标准 | **ROS REP 103 右手坐标系**：**`+X` 向前（m/s）、`+Y` 向左（m/s）、`+Z` 向上（俯视逆时针左转为正，rad/s / rad）** |

### 速度上限与物理换算
下位机直接接收**物理单位**（`m/s` 与 `rad/s`），内部自动换算到三层底盘控制器的转子 RPM 并进行平滑限幅：
- **平移线速度 `vx_mps / vy_mps`**：基于 X 型 `45°` 全向轮运动学（含 $\sqrt{2}$ 投影因子），当前默认满速约 **`±1.58 m/s`**（超出会被平滑限幅到满速；超过 `±5.0 m/s` 或出现 `NaN/Inf` 视为异常帧直接拒收并触发停机）。
- **底盘自转角速度 `wz_rads`**：当前默认满速约 **`±4.86 rad/s`**（超出平滑限幅；超过 `±15.0 rad/s` 或 `NaN/Inf` 视为异常帧拒收）。
- **直线自动锁航向**：普通模式下当 `|wz_rads| ≈ 0` 且存在 `vx/vy` 平移指令时，底盘顶层 LQR 自动锁定航向角防止跑偏。

---

## 3. 通用帧结构与 CRC-16 校验

所有 USB 上下行帧均采用统一封装：

| 字节偏移 | 字段 | 类型 | 字节 | 说明 |
| --- | --- | --- | --- | --- |
| `0` | `sof` | `uint8_t` | 1 | 固定帧头 **`0xA5`** |
| `1` | `cmd_id` | `uint8_t` | 1 | 命令字：`0x02` 上位机→下位机底盘导航；`0x83` 下位机→上位机底盘状态/里程计（同线共存 `0x01`/`0x81` 云台帧） |
| `2` | `len` | `uint8_t` | 1 | `payload` 字节数（最大 `64`） |
| `3` | `seq` | `uint8_t` | 1 | 8 位循环递增序号（`0~255`） |
| `4 .. 4+len-1` | `payload` | 结构体 | `len` | 紧密打包小端数据 |
| `4+len .. 5+len` | `crc16` | `uint16_t` | 2 | **小端** `CRC-16/CCITT-FALSE`，覆盖字节 `0 .. 4+len-1` |

### CRC-16/CCITT-FALSE 参数与自检向量
- 参数：`Poly = 0x1021`，`Init = 0xFFFF`，`RefIn = false`，`RefOut = false`，`XorOut = 0x0000`
- **自检测试向量**：对 9 字节 ASCII `"123456789"` 计算必须得到 **`0x29B1`**（小端线序为 `0xB1, 0x29`）。

---

## 4. 上位机 → 下位机：底盘雷达控制帧（`cmd_id = 0x02`）

- **发送频率**：推荐 **`50 ~ 100 Hz`**（最大间隔 `< 200 ms`）
- **帧长度**：`len = 14`，总帧长 **`20` 字节**

| Payload 偏移 | 字段 | 类型 | 字节 | 单位 / 说明 |
| --- | --- | --- | --- | --- |
| `0..3` | `vx_mps` | `float` | 4 | 前进线速度（`m/s`，前正后负） |
| `4..7` | `vy_mps` | `float` | 4 | 横移线速度（`m/s`，**左正右负**） |
| `8..11` | `wz_rads` | `float` | 4 | 自转角速度（`rad/s`，**逆时针左转为正**；小陀螺模式下忽略此项） |
| `12` | `flags` | `uint8_t` | 1 | 控制标志位掩码（见下表） |
| `13` | `reserved` | `uint8_t` | 1 | 保留字节，固定填 `0` |

### `flags` 位掩码定义

| Bit | 宏定义 | 值 | 含义 |
| --- | --- | --- | --- |
| `bit0` | `RM_NAV_FLAG_ENABLE` | `0x01` | `1` = 允许底盘按 `vx/vy/wz` 行走；`0` = 请求 MIT 主动制动停稳 |
| `bit1` | `RM_NAV_FLAG_SPINTOP` | `0x02` | `1` = 开启全速小陀螺边转边走（自动启用小陀螺相位超前）；`0` = 普通全向模式 |
| `bit2` | `RM_NAV_FLAG_FRAME_CHASSIS` | `0x04` | `0` = **云台正方向坐标系**（默认，与人工遥控一致，按大 Yaw 朝向解算）；`1` = **底盘固定系 `base_link`**（直接对应装在底盘上的雷达 & ROS 2 Nav2 默认 `cmd_vel`） |

> 提示：若开启了 `RM_NAV_FLAG_SPINTOP (0x02)`，底盘高速自转时下位机始终按**云台世界稳定正方向**分解 `(vx_mps, vy_mps)`，保证上位机给“前进”时车体仍沿稳定直线平移。

---

## 5. 下位机 → 上位机：底盘里程计与状态反馈帧（`cmd_id = 0x83`）

- **上报频率**：下位机自动以 **`100 Hz`**（每 `10 ms` 一帧）持续上报（与 `250 Hz` 的 `0x81` 云台姿态帧错峰发送）
- **帧长度**：`len = 34`，总帧长 **`40` 字节**

| Payload 偏移 | 字段 | 类型 | 字节 | 单位 / 说明 |
| --- | --- | --- | --- | --- |
| `0..3` | `mcu_time_ms` | `uint32_t` | 4 | 下位机毫秒时间戳（`HAL_GetTick()`） |
| `4..7` | `vx_mps` | `float` | 4 | 轮式实测前进速度（`m/s`，前正后负，底盘系） |
| `8..11` | `vy_mps` | `float` | 4 | 轮式实测横移速度（`m/s`，**左正右负**，底盘系） |
| `12..15` | `wz_rads` | `float` | 4 | 融合估计底盘自转角速度（`rad/s`，**左转正**） |
| `16..19` | `odom_x_m` | `float` | 4 | 世界系轮式里程计 X（`m`） |
| `20..23` | `odom_y_m` | `float` | 4 | 世界系轮式里程计 Y（`m`，**左正**） |
| `24..27` | `chassis_yaw_rad` | `float` | 4 | 世界系底盘航向角（`rad`，`[-π, π]`，左转正） |
| `28..31` | `gimbal_rel_yaw_rad` | `float` | 4 | 大 Yaw 相对底盘的转角（`rad`，`[-π, π]`，左转正，用于 `base_link -> gimbal_link` TF） |
| `32` | `robot_mode` | `uint8_t` | 1 | `0`=HL 急停，`1`=人工普通，`2`=人工小陀螺，`3`=待机，`4`=视觉追踪，`5`=**雷达控制 (`CL+ATTI`)** |
| `33` | `status_flags` | `uint8_t` | 1 | 状态位掩码（见下表） |

### `status_flags` 位掩码定义

| Bit | 宏定义 | 值 | 含义 |
| --- | --- | --- | --- |
| `bit0` | `RM_CHASSIS_STATUS_NAV_MODE` | `0x01` | `1` = 遥控器已拨入 `CL + 下档 ATTI` 雷达控制模式 |
| `bit1` | `RM_CHASSIS_STATUS_NAV_ACTIVE` | `0x02` | `1` = 下位机正在执行有效的 `0x02` 导航指令 |
| `bit2` | `RM_CHASSIS_STATUS_SPINTOP` | `0x04` | `1` = 当前处于小陀螺自转状态 |
| `bit3` | `RM_CHASSIS_STATUS_IMU_ONLINE` | `0x08` | `1` = HI14R2 陀螺仪在线 |
| `bit4` | `RM_CHASSIS_STATUS_CAN_OK` | `0x10` | `1` = 四轮 + 大 Yaw CAN1 反馈全部正常 |
| `bit5` | `RM_CHASSIS_STATUS_RC_ONLINE` | `0x20` | `1` = DBUS 遥控器在线 |

---

## 6. 上位机参考代码

### 6.1 C / C++（直接包含 `Core/Inc/stm32_protocol.h`）

```c
#include "stm32_protocol.h"

/* 发送雷达底盘速度指令 (cmd_id = 0x02, 20 bytes) */
size_t pack_radar_nav(uint8_t out[20], uint8_t seq,
                      float vx_mps, float vy_mps, float wz_rads,
                      uint8_t enable, uint8_t spintop, uint8_t frame_chassis)
{
    rm_chassis_nav_command_payload_t p;
    p.vx_mps   = vx_mps;
    p.vy_mps   = vy_mps;
    p.wz_rads  = wz_rads;
    p.flags    = (uint8_t)((enable ? RM_NAV_FLAG_ENABLE : 0U) |
                           (spintop ? RM_NAV_FLAG_SPINTOP : 0U) |
                           (frame_chassis ? RM_NAV_FLAG_FRAME_CHASSIS : 0U));
    p.reserved = 0U;
    return rm_pack_frame(out, 20U, RM_PROTO_CMD_CHASSIS_NAV, seq, &p, (uint8_t)sizeof(p));
}
```

### 6.2 Python（可直接用于 ROS 2 `rclpy` 桥接节点或联调脚本）

```python
import struct

SOF = 0xA5
CMD_CHASSIS_NAV = 0x02
CMD_CHASSIS_STATE = 0x83

NAV_FLAG_ENABLE = 0x01
NAV_FLAG_SPINTOP = 0x02
NAV_FLAG_FRAME_CHASSIS = 0x04

def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc

def pack_chassis_nav(seq: int, vx: float, vy: float, wz: float, flags: int) -> bytes:
    payload = struct.pack("<fffBB", vx, vy, wz, flags & 0xFF, 0)
    header = struct.pack("<BBBB", SOF, CMD_CHASSIS_NAV, len(payload), seq & 0xFF)
    body = header + payload
    return body + struct.pack("<H", crc16_ccitt_false(body))

def unpack_chassis_state(payload: bytes) -> dict:
    # 对应 cmd_id = 0x83, len = 34
    t_ms, vx, vy, wz, x, y, ch_yaw, g_rel, mode, flags = struct.unpack("<IfffffffBB", payload)
    return {
        "mcu_time_ms": t_ms,
        "vx_mps": vx, "vy_mps": vy, "wz_rads": wz,
        "odom_x_m": x, "odom_y_m": y,
        "chassis_yaw_rad": ch_yaw,
        "gimbal_rel_yaw_rad": g_rel,
        "robot_mode": mode,
        "status_flags": flags,
    }
```

---

## 7. 上下位机联调验证步骤

1. **离线自测**：运行仓库自带测试工具 `_tools/mock_radar_nav_host.py --self-test` 验证打包、流式解包与 CRC-16（`0x29B1`）。
2. **只读监听**：用 USB-C 线连接上位机与板载 USB-C 口，先保持遥控器在 `HL`，上位机应能以 `100 Hz` 收到 `0x83` 帧（`robot_mode = 0`，`status_flags` 中 `IMU_ONLINE`、`CAN_OK`、`RC_ONLINE` 均为 `1`）。
3. **空载低速测试**：遥控器切入 **`CL + 下档 ATTI`**，确认 `0x83` 中 `robot_mode == 5` 且 `NAV_MODE == 1`；上位机以 `50 Hz` 发送低速 `vx = 0.25 m/s, flags = 0x01`（或 `0x05` 底盘系），确认车体平稳前进、停止发帧超过 `200 ms` 后自动平滑刹停。
