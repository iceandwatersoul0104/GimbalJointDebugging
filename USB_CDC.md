# STM32 USB-C 诊断接口 v1

控制板通过 USB-C 提供 CDC 虚拟串口。Windows 上选择控制板枚举出的 COM 口。上位机可按 `115200, 8N1` 打开串口，数据经 USB 传输。

## 帧格式

- 请求和响应为 ASCII，使用 `LF`（`0x0A`）结束。请求也接受 `CRLF`，响应统一使用 `LF`。
- 请求区分大小写。固件按字节流解析，一行可跨 USB 包，一个包也可包含多行。空行用于重新同步，不产生响应。无法识别的非空行返回 `ERR\n`。
- 上位机可以逐条发请求并读一整行响应。USB 重新枚举时固件会清除未完成的请求。

| 请求 | 响应 | 含义 |
| --- | --- | --- |
| `PING\n` | `PONG 1\n` | 连通性与协议版本 |
| `STATUS\n` | `STATUS 1 XX\n` | CAN2 台架状态。底盘构建关闭 CAN2 台架，返回 `00` |
| `RC\n` | `RC 1 READY ONLINE HIGH LOW CH0 CH1 CH2 CH3 OK BAD\n` | PD02 上的 DBUS 状态 |
| `CAN1\n` | `CAN1 1 READY BUSOFF [ID:COUNT:AGE:DATA ...]\n` | CAN1 上最多 16 个标准数据帧 ID 的最近记录 |
| `YAW\n` | `YAW 1 1 ID STATE POS\n` 或 `YAW 1 0\n` | 大 Yaw 的新鲜达妙位置反馈 |

`RC` 的字段均为十进制。`READY` 表示串口初始化成功，`ONLINE` 表示最近收到有效帧且未超时。`HIGH` 和 `LOW` 是遥控帧内两个拨杆的原始值，`CH0` 至 `CH3` 是以 0 为中心的摇杆值。`OK` 和 `BAD` 是自启动以来的有效帧及接收错误计数。掉线时保留最后一次有效读数，以 `ONLINE` 判断其是否可用。

`CAN1` 的 `READY` 表示 CAN1 初始化成功，`BUSOFF` 为 1 表示 CAN1 初始化失败或总线处于 Bus-Off。`ID` 和 `DATA` 用大写十六进制表示，`COUNT` 为该 ID 的接收次数，`AGE` 为距最近一帧的毫秒数。收到的帧为空时，响应只含 `CAN1 1 READY BUSOFF`。

`YAW` 的 `ID` 是十六进制反馈帧 ID。`STATE` 和 `POS` 是十进制驱动状态及原始 16 位位置值。反馈 ID 未配置时，只在识别出一个匹配的候选帧时报告读数。

| 位掩码 | 含义 |
| --- | --- |
| `01` | Pitch（CAN2 `0x206`）在最近 50 ms 内有已解析的反馈 |
| `02` | Yaw（CAN2 `0x205`）在最近 50 ms 内有已解析的反馈 |
| `04` | 台架测试中某轴反馈超时，停机已锁定 |
| `08` | 台架测试中误差或行程超限，停机已锁定 |

例如 `STATUS 1 03\n` 表示两轴都有新反馈且没有锁定故障。`STATUS 1 07\n` 表示两轴反馈已恢复，但停机仍处于锁定状态。锁定在控制板复位时解除。

```python
import serial

with serial.Serial("COM5", 115200, timeout=1, write_timeout=1) as port:
    port.write(b"PING\n")
    if port.readline() != b"PONG 1\n":
        raise RuntimeError("USB CDC 握手失败")

    port.write(b"STATUS\n")
    version_prefix = b"STATUS 1 "
    reply = port.readline()
    if (len(reply) != len(version_prefix) + 3
            or not reply.startswith(version_prefix)
            or not reply.endswith(b"\n")):
        raise RuntimeError(f"控制板返回异常: {reply!r}")
    flags = int(reply[len(version_prefix):-1], 16)
```

USB 接口提供握手和状态查询。底盘的输出权限由本地遥控模式和电机反馈决定。底盘配置见 [CAN1 底盘联调](CHASSIS.md)。
