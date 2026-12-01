# DAP_WL 下位机调试 MCP

这是用于 CtrBoard-H7 V1.0 与 STM32H723 的本地 stdio MCP。适合用 AI 协助区分电脑、DAP_WL、SWD 目标及板载 USB-C 这几段链路，也可以读故障线索、审查当前源码和烧录固定的无动力诊断镜像。

## 安装与注册

Windows 上需要 Python 3.11 和 Codex CLI。在仓库根目录运行以下命令。

```powershell
& '.\_tools\dap_wl_mcp\setup.ps1' -RegisterCodex
codex mcp get dap-wl
```

脚本在仓库的同级运行目录中创建专用虚拟环境，并只在该环境应用仓库已有的 Horco 复位兼容补丁。配置生成后，重新打开 Codex 会话即可使用 `dap-wl`。不带 `-RegisterCodex` 只建立环境。其他支持 stdio 的客户端可以用安装脚本最后打印的 Python 路径作 `command`，并传入 `-B` 与 `server.py` 的绝对路径作为参数。[Codex MCP 配置](https://learn.chatgpt.com/docs/extend/mcp?surface=cli)

安装脚本为 Codex 的 `dap-wl` 设置 300 秒调用超时，保留该项已有的自定义值。Flash 写入开始后，应让后台操作完成并检查报告，再拔线或关闭客户端。

## 工具及使用顺序

| MCP 工具 | 返回内容或行为 |
| --- | --- |
| `hardware_inventory` | 枚举调试探针与 STM32 板载 USB-C，区分 COM6 一类的探针串口与主控串口 |
| `read_board_health` | SWD 读取两次芯片身份、启动向量，以及复位标志与两路 XT30、外设 5 V 的 GPIO 锁存值。使用 attach，不主动复位或暂停 |
| `review_firmware_safety` | 标出动力默认状态、HL 联锁、看门狗、CAN2 缓冲、热保护和机械限位相关的源码位置 |
| `preview_diagnostic_flash` | 返回待写入镜像的哈希、芯片 UID、探针编号和首扇区范围 |
| `flash_no_motion_diagnostic` | 客户端请求现场确认后，再核对同一芯片，读取两次备份，写入并逐字节校验 |
| `read_diagnostic_usb` | 先通过 SWD 比对诊断镜像，再匹配板载 USB 芯片序列号，只查询诊断固件的 PING、遥控、CAN1 和 IMU 状态 |

多只 Horco 在场时传入工具枚举的精确 `probe_id`。默认 SWD 为 100 kHz，可选 50、100、250、500 或 1000 kHz。SWD 无法稳定读取时先查目标板电源、探针与板端共地、排线及接头。仅看到探针时，AI 会将状态留在“探针已枚举”，不会报告板子正常。

可以直接在聊天中这样使用。

> 用 dap-wl 看电脑是否收到探针和板载 USB，分开报告 SWD 是否能识别芯片。先别烧录。

> 审查下位机安全联锁，列出有疑问的代码位置。对照当前工作区判断，不用操作板子。

> 我的电机动力已物理断开、遥控在 HL。先预览无动力诊断镜像，告诉我会覆盖哪个扇区，然后在我确认后烧录和读回。

## 烧录范围和结果

- 固定镜像是 `assets/no-motion-v1.hex`，用 Keil 从本项目的安全联锁版本构建。编译时禁用了底盘驱动、Yaw 手动驱动、视觉电机输出、运动自检和 PI 调参驱动，USB 使用诊断协议。
- 工具核对内置镜像 SHA-256。只访问 STM32H723 从 `0x08000000` 开始的首个 128 KiB Flash 扇区，保留该扇区内镜像范围以外的原字节。写入前和写入后都核对芯片身份。
- 两路板载 XT30 和外接动力须由现场人员物理隔离，机构停止，遥控在 HL。应使用会把 MCP elicitation 提示显示给操作者的客户端。工具只能检查客户端返回的确认结果，现场隔离状态由操作者核实。客户端缺少此功能或取消确认时，工具在写入前退出。[MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk)
- 备份和报告默认保存在仓库的 `artifacts/dap-wl-mcp` 下。若报告停在 `write_started` 或 `verify_failed`，先保持动力隔离，保留备份，重新检查连接与读回。工具不会自动重试擦除。
- `gpio_output_latches` 表示 MCU 写出的电平。板载开关、实际动力电压、过流和回灌仍需现场确认。源码结果 `pattern_found` 只表示匹配到对应代码路径，保护时限需要另外验证。复位标志可能累计自多次复位。

## 离线测试

安装完成后，用脚本打印的虚拟环境 Python 运行以下测试。

```powershell
& 'E:\RM\.codex-runtime\dap-wl-mcp\venv\Scripts\python.exe' -B -m unittest discover -s _tools/dap_wl_mcp -p test_server.py -v
```

测试使用模拟芯片和 Flash，不操作实板。
