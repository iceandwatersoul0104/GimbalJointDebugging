# STM32 USB-C 诊断接口 v1

控制板通过 USB-C 提供 CDC 虚拟串口。Windows 上选择控制板枚举出的 COM 口。上位机可按 `115200, 8N1` 打开串口，数据经 USB 传输。

## 帧格式

- 请求和响应为 ASCII，使用 `LF`（`0x0A`）结束。请求也接受 `CRLF`，响应统一使用 `LF`。
- 请求区分大小写。固件按字节流解析，一行可跨 USB 包，一个包也可包含多行。空行用于重新同步，不产生响应。无法识别的非空行返回 `ERR\n`。
- 上位机可以逐条发请求并读一整行响应。USB 重新枚举时固件会清除未完成的请求。

| 请求 | 响应 | 含义 |
| --- | --- | --- |
| `PING\n` | `PONG 1\n` | 连通性与协议版本 |
| `STATUS\n` | `STATUS 1 XX\n` | `XX` 是两位大写十六进制状态字 |

| 位掩码 | 含义 |
| --- | --- |
| `01` | Pitch（CAN2 `0x206`）在最近 50 ms 内有已解析的反馈 |
| `02` | Yaw（CAN2 `0x205`）在最近 50 ms 内有已解析的反馈 |
| `04` | 台架扫动中某轴反馈超时，停机已锁定 |
| `08` | 台架扫动中某轴误差超过阈值，停机已锁定 |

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

默认构建关闭台架扫动，控制任务持续发送零指令。USB 接口只提供握手和状态查询。状态表示 STM32 侧收到反馈或请求零输出，实机停转取决于驱动器和总线状态。
