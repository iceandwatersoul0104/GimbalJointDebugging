# RM 底盘与云台 LQR + PID + MIT 三层控制实车自动调参 MCP (`rm-autotune`)

基于 `UART7`（`DAP_WL` 无线串口 `921600 8N1` + 零暂停 SWD 内存邮箱双冗余链路）的 RoboMaster 麦轮底盘 + 双轴云台实车闭环自动调参 **stdio MCP 服务**。任何支持 MCP 的 AI 客户端（Claude Desktop、Codex、Cursor、Antigravity 等）均可调用本工具完成在线物理辨识、离散黎卡提方程（DARE）三层增益分解、多目标代价函数 $J(\theta)$ 实测评估与自动寻优。

---

## 1. 三层控制架构（顶层 LQR + 中层 PID + 底层 MIT 阻抗）

1. **底层电机 MIT 阻抗控制层（1kHz M3508 软件 MIT + 20kHz 达妙 J8006 硬件 MIT）**：
   - **M3508 四轮底层（1kHz）**：解缠绕 `0..8191` 转子机械角 $\theta_i$，构建带弹性窗口限幅的虚拟同步参考角 $\theta_{\text{des},i}$，执行 $\tau_i = K_p^{\text{mit}}(\theta_{\text{des},i}-\theta_i) + K_d^{\text{mit}}(\Omega_{\text{des},i}-\Omega_i) + \tau_{\text{ff},i}$，将四轮锁相为“虚拟同步带”抵抗地面局部打滑跑偏，并在松杆制动时提供零滞后粘滞阻尼与弹簧驻车。
   - **达妙大 Yaw 底层（20kHz FOC 原生五参数 MIT + 时延对齐解耦）**：直接向驱动器下发 `(0, v_des, 0, Kd_mit=3.35, t_ff)`（锁定 `Kp_mit=0` 避免 `100Hz` CAN 位置阶梯激励 FOC 啸叫），外环采用四轮运动学 + `50~58ms` 环形缓冲时延对齐观测器与 Smith 参考延迟匹配，实现普通模式与小陀螺自转下 360° 无抖动丝滑转向。
2. **中层扰动观测与静差消除 PID 层**：
   - 仅承担未知地面阻力、重心偏置和电压跌落的残差力矩补偿 `(wheel_kp, wheel_ki, wheel_kd)` 与 `(imu_yaw_ki)`，大幅降低积分饱和与换向滞后。
3. **顶层整车状态空间 LQR 与小陀螺旋转相位超前解耦层**：
   - 车体直行状态反馈 `(lqr_yaw_kp, lqr_omega_kd)` 锁死底盘航向；
   - 小陀螺平移角速度闭环保速 + 实测偏航角解析求解旋转超前时间 `spintop_lead_s`（$\psi_{\text{eff}} = \psi - t_{\text{lead}}\omega_{\text{ch}}$），消除高速自转平移走弧线与掉速问题。

---

## 2. 评价函数 $J(\theta)$ 设计（越小越优）

- **直行往返试验 $J_{\text{straight}}$**：综合四轮转子转速跟踪 RMSE（`0.30`）、左右轮对称误差（`0.12`）、车体航向漂移角 RMS/峰值（`0.28`）、横向侧偏距离（`0.18`）与电流平滑度（`0.12`）。
- **原地转向与云台抗扰试验 $J_{\text{turn}}$**：综合底盘旋转扰动下云台 IMU 世界航向 RMSE/峰值（`0.55`）、四轮转速跟踪误差（`0.25`）与达妙力矩平滑度（`0.20`）。
- **小陀螺边转边走往返试验 $J_{\text{spintop}}$**：综合平移期间自转保速比（`0.30`）、前进达速比（`0.28`）、世界系直线偏角与侧偏（`0.24`）及云台锁死误差（`0.18`）。
- **总代价函数**：
  $$J_{\text{total}} = 0.35\,J_{\text{straight}} + 0.25\,J_{\text{turn}} + 0.40\,J_{\text{spintop}}$$

所有实车试验均采用**往返零净位移轨迹 + 板端里程计电子围栏 (`fence_m`) + 板端毫秒级硬超时 + 遥控 `HL` 最高优先级急停**。

---

## 3. 安装与 MCP 客户端配置

```powershell
& '.\_tools\autotune_mcp\setup.ps1'
```

在 MCP 客户端配置文件（如 `mcp_config.json`）中添加：

```json
{
  "mcpServers": {
    "rm-autotune": {
      "command": "E:\\RM\\.codex-runtime\\dap-wl-mcp\\venv\\Scripts\\python.exe",
      "args": ["-B", "E:\\RM\\GimbalJointDebugging\\_tools\\autotune_mcp\\server.py"]
    }
  }
}
```

---

## 4. MCP 工具列表

| 工具名 | 类型 | 说明 |
| --- | --- | --- |
| `uart7_check_link` | 只读 | 检查 `UART7` 无线往返延迟 RTT、IMU/电机在线状态及遥控器安全档位 |
| `get_current_params` | 只读 | 查看当前 19 项三层控制（顶层 LQR + 中层 PID + 底层 MIT）参数 |
| `set_tuning_params` | 控制 | 通过 `UART7`/SWD 热更新 STM32 RAM 中的任意三层控制参数（免重烧录） |
| `compute_lqr_from_model` | 只读 | 基于辨识模型与 $(Q, R)$ 权重求解离散代数黎卡提方程（DARE）生成最优增益 |
| `run_evaluated_maneuver` | 动作 | 执行单次带电子围栏的往返地面试验并返回评价函数 $J$ 明细与在线辨识模型 |
| `run_full_autotune` | 动作 | 一键运行完整四阶段实车自动调参（基线 -> 辨识+DARE -> 普通PID寻优 -> 小陀螺LQR寻优 -> 终验） |
| `emergency_stop` | 安全 | 立即向板端发送中止指令，主动制动并关断动力 |

---

## 5. 离线单元测试

```powershell
& 'E:\RM\.codex-runtime\dap-wl-mcp\venv\Scripts\python.exe' -B -m unittest discover -s _tools/autotune_mcp -p test_server.py -v
```
