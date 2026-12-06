"""Multi-objective quantitative evaluation functions J(theta) for Normal PID & Spintop LQR."""

from __future__ import annotations

import math
from typing import Dict, List

from uart7_client import TelemetrySample, wrap_pi


def _rms(vals: List[float]) -> float:
    if not vals:
        return 0.0
    return math.sqrt(sum(v * v for v in vals) / len(vals))


def _gimbal_locked_vel(s: TelemetrySample, target_world_yaw: float) -> tuple[float, float]:
    """Exact velocity (v_along_cmd_fwd, v_cross_right) along the locked command world heading."""
    v_ch_fwd = s.forward_mps
    v_ch_left = -s.right_mps
    # Angle of target command axis relative to chassis front:
    h = wrap_pi(target_world_yaw - s.chassis_heading_rad)
    v_fwd = math.cos(h) * v_ch_fwd + math.sin(h) * v_ch_left
    v_left = -math.sin(h) * v_ch_fwd + math.cos(h) * v_ch_left
    return v_fwd, -v_left


def evaluate_straight_trial(samples: List[TelemetrySample]) -> Dict[str, float]:
    """Evaluate Normal-Mode forward/backward straight-line & 4-wheel velocity PID performance."""
    active = [
        s
        for s in samples
        if max(abs(x) for x in s.wheel_target_rotor_rpm) > 80.0
        or max(abs(x) for x in s.wheel_actual_rotor_rpm) > 80.0
    ]
    if len(active) < 15:
        return {"valid": 0.0, "cost_j": 10.0, "reason": -1.0}

    psi0 = active[0].chassis_heading_rad
    cmd_yaw0 = active[0].yaw_target_rad
    yaw_drifts_deg = [
        abs(math.degrees(wrap_pi(s.chassis_heading_rad - psi0))) for s in active
    ]

    # Integrate exact along-track & cross-track trajectory in command frame
    x_along = 0.0
    y_cross = 0.0
    lat_cm = []
    along_cm = []
    fwd_speeds = []
    for k, s in enumerate(samples):
        vf, vr = _gimbal_locked_vel(s, cmd_yaw0)
        dt = ((s.tick_ms - samples[k - 1].tick_ms) * 0.001) if k > 0 else 0.01
        if 0.0 < dt <= 0.1:
            x_along += vf * dt
            y_cross += vr * dt
        if max(abs(x) for x in s.wheel_actual_rotor_rpm) > 80.0:
            lat_cm.append(abs(y_cross) * 100.0)
            along_cm.append(abs(x_along) * 100.0)
            fwd_speeds.append(abs(vf))

    peak_fwd_mps = max(fwd_speeds, default=0.0)
    peak_x_cm = max(along_cm, default=0.0)

    wheel_errs = []
    asym_errs = []
    target_peaks = []
    for s in active:
        t = s.wheel_target_rotor_rpm
        a = s.wheel_actual_rotor_rpm
        target_peaks.append(max(abs(x) for x in t))
        errs = [t[i] - a[i] for i in range(4)]
        wheel_errs.extend(errs)
        # ID1(0)=RF, ID2(1)=LF, ID3(2)=LR, ID4(3)=RR; compare magnitudes of left vs right
        left_mag = 0.5 * (abs(a[1]) + abs(a[2]))
        right_mag = 0.5 * (abs(a[0]) + abs(a[3]))
        asym_errs.append(left_mag - right_mag)

    ref_rpm = max(400.0, max(target_peaks))
    wheel_rmse_rpm = _rms(wheel_errs)
    asym_rms_rpm = _rms(asym_errs)
    yaw_drift_rms_deg = _rms(yaw_drifts_deg)
    yaw_drift_max_deg = max(yaw_drifts_deg)
    max_lat_cm = max(lat_cm, default=0.0)
    return_err_cm = math.hypot(x_along, y_cross) * 100.0

    # Current smoothness (adjacent sample diff at ~100 Hz)
    curr_diffs = []
    for k in range(1, len(active)):
        for i in range(4):
            curr_diffs.append(
                abs(active[k].wheel_cmd_current[i] - active[k - 1].wheel_cmd_current[i])
            )
    mean_curr_step = sum(curr_diffs) / max(1, len(curr_diffs))

    # Normalized sub-costs (around ~[0..1] for typical parameters)
    c_track = wheel_rmse_rpm / (0.35 * ref_rpm)
    c_asym = asym_rms_rpm / (0.20 * ref_rpm)
    c_yaw = (0.65 * yaw_drift_rms_deg + 0.35 * yaw_drift_max_deg) / 4.0
    c_lat = max_lat_cm / 6.0
    c_smooth = mean_curr_step / 900.0

    cost_j = (
        0.30 * c_track
        + 0.12 * c_asym
        + 0.28 * c_yaw
        + 0.18 * c_lat
        + 0.12 * c_smooth
    )

    return {
        "valid": 1.0,
        "cost_j": round(cost_j, 4),
        "wheel_rmse_rpm": round(wheel_rmse_rpm, 2),
        "asym_rms_rpm": round(asym_rms_rpm, 2),
        "yaw_drift_rms_deg": round(yaw_drift_rms_deg, 3),
        "yaw_drift_max_deg": round(yaw_drift_max_deg, 3),
        "max_lateral_drift_cm": round(max_lat_cm, 2),
        "return_err_cm": round(return_err_cm, 2),
        "peak_forward_mps": round(peak_fwd_mps, 3),
        "peak_travel_cm": round(peak_x_cm, 2),
        "mean_current_step": round(mean_curr_step, 1),
    }


def evaluate_turn_gimbal_trial(samples: List[TelemetrySample]) -> Dict[str, float]:
    """Evaluate Normal-Mode chassis rotation + Big Yaw IMU stabilization PID."""
    active = [
        s
        for s in samples
        if max(abs(x) for x in s.wheel_target_rotor_rpm) > 80.0
        or abs(s.chassis_omega_rads) > 0.25
    ]
    if len(active) < 15:
        return {"valid": 0.0, "cost_j": 10.0}

    gimbal_errs_deg = [
        abs(math.degrees(wrap_pi(s.yaw_target_rad - s.yaw_world_rad))) for s in active
    ]
    wheel_errs = []
    target_peaks = []
    torque_steps = []
    for idx, s in enumerate(active):
        target_peaks.append(max(abs(x) for x in s.wheel_target_rotor_rpm))
        for i in range(4):
            wheel_errs.append(s.wheel_target_rotor_rpm[i] - s.wheel_actual_rotor_rpm[i])
        if idx > 0:
            torque_steps.append(abs(s.yaw_torque_nm - active[idx - 1].yaw_torque_nm))

    ref_rpm = max(400.0, max(target_peaks))
    gimbal_rmse_deg = _rms(gimbal_errs_deg)
    gimbal_max_deg = max(gimbal_errs_deg)
    wheel_rmse_rpm = _rms(wheel_errs)
    peak_omega_rads = max(abs(s.chassis_omega_rads) for s in active)
    mean_torque_step = sum(torque_steps) / max(1, len(torque_steps))

    c_gimbal = (0.65 * gimbal_rmse_deg + 0.35 * gimbal_max_deg) / 5.0
    c_wheel = wheel_rmse_rpm / (0.35 * ref_rpm)
    c_smooth = mean_torque_step / 0.8

    cost_j = 0.55 * c_gimbal + 0.25 * c_wheel + 0.20 * c_smooth
    return {
        "valid": 1.0,
        "cost_j": round(cost_j, 4),
        "gimbal_yaw_rmse_deg": round(gimbal_rmse_deg, 3),
        "gimbal_yaw_max_deg": round(gimbal_max_deg, 3),
        "wheel_rmse_rpm": round(wheel_rmse_rpm, 2),
        "peak_chassis_omega_rads": round(peak_omega_rads, 3),
        "mean_yaw_torque_step_nm": round(mean_torque_step, 4),
    }


def evaluate_spintop_trial(
    samples: List[TelemetrySample],
    expected_spin_rads: float = 5.5,
    expected_fwd_mps: float = 0.55,
) -> Dict[str, float]:
    """Evaluate Spintop + Forward/Backward roundtrip (LQR spin hold + speed + phase-lead straightness).

    Directly measures the user's core complaints:
      1. Does spintop slow down when translating forward? (spin_retention_ratio)
      2. Is forward translation fast during spintop? (fwd_speed_mps / expected_fwd_mps)
      3. Does spintop translation go straight along world X instead of curving into Y? (veer_angle_deg)
      4. Does Big Yaw stay locked via IMU? (gimbal_yaw_rmse_deg)
    """
    spinning = [s for s in samples if s.robot_mode == 2]
    if len(spinning) < 25:
        return {"valid": 0.0, "cost_j": 10.0}

    # Compute world-frame velocity components (vx_world along locked gimbal heading, vy_world right)
    vx_w_list = []
    vy_w_list = []
    omega_trans = []
    omega_spinup = []
    gimbal_errs_deg = []

    # Separate pure spin-up (first ~300 ms) vs active translation along locked target_world_yaw
    cmd_yaw0 = spinning[0].yaw_target_rad
    x_along = 0.0
    y_cross = 0.0
    lat_cm_list = []
    along_cm_list = []
    for idx, s in enumerate(spinning):
        vx_w, vy_w = _gimbal_locked_vel(s, cmd_yaw0)
        dt = ((s.tick_ms - spinning[idx - 1].tick_ms) * 0.001) if idx > 0 else 0.01
        if 0.0 < dt <= 0.1:
            x_along += vx_w * dt
            y_cross += vy_w * dt
        lat_cm_list.append(abs(y_cross) * 100.0)
        along_cm_list.append(abs(x_along) * 100.0)
        spd = math.hypot(vx_w, vy_w)
        gimbal_errs_deg.append(
            abs(math.degrees(wrap_pi(s.yaw_target_rad - s.yaw_world_rad)))
        )
        if idx < min(25, len(spinning) // 4) and spd < 0.12:
            omega_spinup.append(abs(s.chassis_omega_rads))
        elif spd > 0.08 or idx >= 25:
            vx_w_list.append(vx_w)
            vy_w_list.append(vy_w)
            omega_trans.append(abs(s.chassis_omega_rads))

    mean_spin_trans = (
        sum(omega_trans) / len(omega_trans)
        if omega_trans
        else sum(abs(s.chassis_omega_rads) for s in spinning) / len(spinning)
    )
    ref_spin = (
        max(expected_spin_rads, sum(omega_spinup) / len(omega_spinup))
        if omega_spinup
        else expected_spin_rads
    )
    spin_retention = mean_spin_trans / max(1.0, ref_spin)

    # Forward speed during peak half of leg 1 & leg 2
    abs_vx = sorted([abs(v) for v in vx_w_list], reverse=True)
    top_half_vx = abs_vx[: max(1, len(abs_vx) // 2)] if abs_vx else [0.0]
    achieved_fwd_mps = sum(top_half_vx) / len(top_half_vx)
    fwd_ratio = achieved_fwd_mps / max(0.15, expected_fwd_mps)

    # World-frame straightness during forward leg (where vx_w > 0.12 m/s):
    # veer_angle_deg = signed angle atan2(mean(vy_w), mean(vx_w)) -> tells exact phase-lead error sign!
    fwd_leg = [(vx, vy) for vx, vy in zip(vx_w_list, vy_w_list) if vx > 0.10]
    if len(fwd_leg) >= 5:
        mean_vx_leg = sum(p[0] for p in fwd_leg) / len(fwd_leg)
        mean_vy_leg = sum(p[1] for p in fwd_leg) / len(fwd_leg)
        signed_veer_deg = math.degrees(math.atan2(mean_vy_leg, mean_vx_leg))
    else:
        peak_x = max((abs(s.x_m) for s in spinning), default=0.01)
        peak_y = max((abs(s.y_m) for s in spinning), default=0.0)
        signed_veer_deg = math.degrees(math.atan2(peak_y, max(0.02, peak_x)))

    max_lat_cm = max(lat_cm_list, default=0.0)
    peak_x_cm = max(along_cm_list, default=0.0)
    gimbal_rmse_deg = _rms(gimbal_errs_deg)

    # Sub-costs: lower is better
    c_spin = max(0.0, 1.15 - min(1.15, spin_retention)) / 0.55
    c_fwd = max(0.0, 1.15 - min(1.15, fwd_ratio)) / 0.55
    c_veer = abs(signed_veer_deg) / 12.0 + (max_lat_cm / 15.0) * 0.4
    c_gimbal = gimbal_rmse_deg / 6.0

    cost_j = 0.30 * c_spin + 0.28 * c_fwd + 0.24 * c_veer + 0.18 * c_gimbal
    return {
        "valid": 1.0,
        "cost_j": round(cost_j, 4),
        "mean_spin_omega_rads": round(mean_spin_trans, 3),
        "spin_retention_ratio": round(spin_retention, 3),
        "achieved_fwd_mps": round(achieved_fwd_mps, 3),
        "fwd_speed_ratio": round(fwd_ratio, 3),
        "signed_veer_deg": round(signed_veer_deg, 2),
        "max_lateral_drift_cm": round(max_lat_cm, 2),
        "peak_forward_travel_cm": round(peak_x_cm, 2),
        "gimbal_yaw_rmse_deg": round(gimbal_rmse_deg, 3),
    }
