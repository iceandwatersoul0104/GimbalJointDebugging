"""UART7 Chassis & Gimbal PID + LQR Auto-Tuning MCP Server (stdio)."""

from __future__ import annotations

import asyncio
from dataclasses import replace
from typing import Any, Literal, Optional

from mcp.server.fastmcp import FastMCP
from mcp.server.fastmcp.exceptions import ToolError
from mcp.types import ToolAnnotations

from evaluator import (
    evaluate_spintop_trial,
    evaluate_straight_trial,
    evaluate_turn_gimbal_trial,
)
from lqr_designer import (
    identify_chassis_yaw_plant,
    identify_wheel_plant,
    synthesize_lqr_gains,
)
from tuner import check_safety_ready, run_auto_tuning_pipeline
from uart7_client import (
    MANEUVER_PULSE,
    MANEUVER_SPINTOP_ROUNDTRIP,
    MANEUVER_STRAFE_ROUNDTRIP,
    MANEUVER_STRAIGHT_ROUNDTRIP,
    MANEUVER_TURN_ROUNDTRIP,
    MPS_PER_ROTOR_RPM,
    TuneParams,
    Uart7Client,
)

mcp = FastMCP(
    "RM Chassis PID & LQR AutoTuner",
    instructions=(
        "通过 DAP_WL / UART7 全双工高速协议对 RoboMaster 麦轮底盘与云台执行实车自动调参。"
        "支持普通模式四轮速度 PID、大 Yaw IMU 增稳 PID、直线抗跑偏控制及小陀螺 LQR + 旋转相位超前自动整定。"
        "调参前请先调用 uart7_check_link 确认车辆位于空地且链路健康；任何时刻可调用 emergency_stop 立即断电停机。"
    ),
)

READ_ONLY = ToolAnnotations(readOnlyHint=True, openWorldHint=False)
ACTUATING = ToolAnnotations(
    readOnlyHint=False, destructiveHint=False, idempotentHint=False, openWorldHint=False
)

_ACTIVE_PARAMS = TuneParams()


async def _in_thread(fn, *args, **kwargs):
    try:
        return await asyncio.to_thread(fn, *args, **kwargs)
    except Exception as exc:
        raise ToolError(str(exc) or f"{type(exc).__name__}: 操作失败") from exc


@mcp.tool(annotations=READ_ONLY, structured_output=True)
async def uart7_check_link(port: str = "COM6", baud: int = 921600) -> dict[str, Any]:
    """检查 UART7 (DAP_WL) 双向通信延迟、IMU/电机在线状态及遥控安全档位，不驱动电机。"""

    def _job():
        with Uart7Client(port=port, baud=baud) as cli:
            return check_safety_ready(cli)

    return await _in_thread(_job)


@mcp.tool(annotations=READ_ONLY, structured_output=True)
async def get_current_params() -> dict[str, Any]:
    """读取当前会话维护的 19 项三层架构（顶层 LQR + 中层 PID + 底层 MIT 阻抗）控制参数。"""
    return {"params": _ACTIVE_PARAMS.to_dict()}


@mcp.tool(annotations=ACTUATING, structured_output=True)
async def set_tuning_params(
    port: str = "COM6",
    baud: int = 921600,
    wheel_kp: Optional[float] = None,
    wheel_ki: Optional[float] = None,
    wheel_kd: Optional[float] = None,
    wheel_ff_current: Optional[float] = None,
    wheel_max_current: Optional[float] = None,
    imu_yaw_kp: Optional[float] = None,
    imu_yaw_ki: Optional[float] = None,
    imu_yaw_kd: Optional[float] = None,
    lqr_yaw_kp: Optional[float] = None,
    lqr_omega_kd: Optional[float] = None,
    spintop_lead_s: Optional[float] = None,
    max_wheel_rpm: Optional[float] = None,
    max_translate_rpm: Optional[float] = None,
    spintop_base_rpm: Optional[float] = None,
    spintop_target_rads: Optional[float] = None,
    wheel_mit_kp: Optional[float] = None,
    wheel_mit_kd: Optional[float] = None,
    yaw_mit_kp: Optional[float] = None,
    yaw_mit_kd: Optional[float] = None,
) -> dict[str, Any]:
    """通过 UART7/SWD 在线热更新 STM32 RAM 中的三层控制参数（顶层 LQR + 中层 PID + 底层 MIT，无需重烧录）。"""
    global _ACTIVE_PARAMS
    updates = {
        k: v
        for k, v in {
            "wheel_kp": wheel_kp,
            "wheel_ki": wheel_ki,
            "wheel_kd": wheel_kd,
            "wheel_ff_current": wheel_ff_current,
            "wheel_max_current": wheel_max_current,
            "imu_yaw_kp": imu_yaw_kp,
            "imu_yaw_ki": imu_yaw_ki,
            "imu_yaw_kd": imu_yaw_kd,
            "lqr_yaw_kp": lqr_yaw_kp,
            "lqr_omega_kd": lqr_omega_kd,
            "spintop_lead_s": spintop_lead_s,
            "max_wheel_rpm": max_wheel_rpm,
            "max_translate_rpm": max_translate_rpm,
            "spintop_base_rpm": spintop_base_rpm,
            "spintop_target_rads": spintop_target_rads,
            "wheel_mit_kp": wheel_mit_kp,
            "wheel_mit_kd": wheel_mit_kd,
            "yaw_mit_kp": yaw_mit_kp,
            "yaw_mit_kd": yaw_mit_kd,
        }.items()
        if v is not None
    }
    cand = replace(_ACTIVE_PARAMS, **updates)

    def _job():
        with Uart7Client(port=port, baud=baud) as cli:
            if not cli.set_tune_params(cand):
                raise RuntimeError("下发调参结构体未收到 STM32 ACK")
        return cand

    _ACTIVE_PARAMS = await _in_thread(_job)
    return {"applied": True, "params": _ACTIVE_PARAMS.to_dict()}


@mcp.tool(annotations=READ_ONLY, structured_output=True)
async def compute_lqr_from_model(
    tau_wheel_s: float = 0.085,
    b_wheel_rpm_s_per_unit: float = 2.40,
    tau_yaw_s: float = 0.095,
    rads_per_turn_rpm: float = 0.0027,
    q_wheel_err: float = 1.0,
    q_wheel_int: float = 180.0,
    r_wheel_cur: float = 0.032,
    q_yaw_rad: float = 38.0,
    q_omega_rads: float = 1.2,
    r_turn_rpm: float = 1.8e-5,
) -> dict[str, Any]:
    """根据被控对象时间常数/增益及二次型权重 (Q, R) 求解离散代数黎卡提方程 (DARE)，返回最优 LQI/LQR 增益。"""
    res = await _in_thread(
        synthesize_lqr_gains,
        {"tau_s": tau_wheel_s, "b_rpm_s_per_unit": b_wheel_rpm_s_per_unit},
        {"tau_yaw_s": tau_yaw_s, "rads_per_turn_rpm": rads_per_turn_rpm},
        q_wheel_err,
        q_wheel_int,
        r_wheel_cur,
        q_yaw_rad,
        q_omega_rads,
        r_turn_rpm,
    )
    return {"synthesized_gains": res}


@mcp.tool(annotations=ACTUATING, structured_output=True)
async def run_evaluated_maneuver(
    maneuver: Literal[
        "straight_roundtrip",
        "strafe_roundtrip",
        "turn_roundtrip",
        "spintop_roundtrip",
        "pulse",
    ] = "straight_roundtrip",
    port: str = "COM6",
    baud: int = 921600,
    leg_ms: int = 550,
    vx_norm: float = 0.50,
    vy_norm: float = 0.0,
    wz_norm: float = 0.50,
    spintop: bool = False,
    fence_m: float = 0.85,
) -> dict[str, Any]:
    """执行一次带电子围栏与自动归位的空地动作试验，并用评价函数 J 量化打分与辨识对象模型。"""
    type_map = {
        "straight_roundtrip": MANEUVER_STRAIGHT_ROUNDTRIP,
        "strafe_roundtrip": MANEUVER_STRAFE_ROUNDTRIP,
        "turn_roundtrip": MANEUVER_TURN_ROUNDTRIP,
        "spintop_roundtrip": MANEUVER_SPINTOP_ROUNDTRIP,
        "pulse": MANEUVER_PULSE,
    }
    m_type = type_map[maneuver]

    def _job():
        with Uart7Client(port=port, baud=baud) as cli:
            check_safety_ready(cli)
            cli.set_report_rate(100)
            samples = cli.execute_maneuver(
                m_type,
                leg_ms=leg_ms,
                vx_norm=vx_norm,
                vy_norm=vy_norm,
                wz_norm=wz_norm,
                spintop=spintop,
                fence_m=fence_m,
            )
        if m_type in (MANEUVER_STRAIGHT_ROUNDTRIP, MANEUVER_STRAFE_ROUNDTRIP):
            metrics = evaluate_straight_trial(samples)
        elif m_type == MANEUVER_TURN_ROUNDTRIP:
            metrics = evaluate_turn_gimbal_trial(samples)
        elif m_type == MANEUVER_SPINTOP_ROUNDTRIP:
            exp_v = max(0.35, vx_norm * _ACTIVE_PARAMS.max_translate_rpm * MPS_PER_ROTOR_RPM * 0.80)
            metrics = evaluate_spintop_trial(samples, expected_spin_rads=5.5, expected_fwd_mps=exp_v)
        else:
            metrics = evaluate_straight_trial(samples)
        return {
            "maneuver": maneuver,
            "samples_collected": len(samples),
            "evaluation": metrics,
            "identified_wheel_plant": identify_wheel_plant(samples),
            "identified_yaw_plant": identify_chassis_yaw_plant(samples),
        }

    return await _in_thread(_job)


@mcp.tool(annotations=ACTUATING, structured_output=True)
async def run_full_autotune(
    port: str = "COM6",
    baud: int = 921600,
    out_dir: str = "artifacts/lqr-pid-autotune",
    leg_ms: int = 550,
    vx_norm: float = 0.52,
    wz_norm: float = 0.52,
    fence_m: float = 0.85,
) -> dict[str, Any]:
    """执行完整四阶段实车自动调参（基线采集 -> 系统辨识与 DARE 综合 -> 普通模式 PID 寻优 -> 小陀螺 LQR 与相位超前寻优 -> 终验）。"""
    global _ACTIVE_PARAMS
    summary = await _in_thread(
        run_auto_tuning_pipeline, port, baud, out_dir, leg_ms, vx_norm, wz_norm, fence_m
    )
    _ACTIVE_PARAMS = TuneParams(**summary["best_params"])
    return {
        "elapsed_s": summary["elapsed_s"],
        "identified_wheel_plant": summary["identified_wheel_plant"],
        "identified_yaw_plant": summary["identified_yaw_plant"],
        "improvement": summary["improvement"],
        "best_params": summary["best_params"],
        "report_path": f"{out_dir}/autotune_result.json",
    }


@mcp.tool(annotations=ACTUATING, structured_output=True)
async def emergency_stop(port: str = "COM6", baud: int = 921600) -> dict[str, Any]:
    """立即向 UART7 下发中止指令，触发主动制动并切断动力。"""

    def _job():
        with Uart7Client(port=port, baud=baud) as cli:
            ack = cli.emergency_stop()
            return {"stopped": True, "ack": ack}

    return await _in_thread(_job)


if __name__ == "__main__":
    mcp.run(transport="stdio")
