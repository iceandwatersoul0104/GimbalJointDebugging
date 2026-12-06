"""Pure-Python System Identification & Discrete Algebraic Riccati Equation (DARE) LQR+PID+MIT synthesis."""

from __future__ import annotations

import math
from statistics import median
from typing import Dict, List, Sequence, Tuple

from uart7_client import TelemetrySample

Mat2 = Tuple[Tuple[float, float], Tuple[float, float]]
Vec2 = Tuple[float, float]


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _solve_2x2(m: Mat2, rhs: Vec2) -> Vec2:
    a, b = m[0]
    c, d = m[1]
    det = a * d - b * c
    if abs(det) < 1e-12:
        return (0.0, 0.0)
    return ((rhs[0] * d - b * rhs[1]) / det, (a * rhs[1] - rhs[0] * c) / det)


def solve_dare(
    A: Sequence[Sequence[float]],
    B: Sequence[Sequence[float]],
    Q: Sequence[Sequence[float]],
    R: Sequence[Sequence[float]],
    max_iter: int = 300,
    tol: float = 1e-9,
) -> tuple[list[list[float]], list[list[float]]]:
    """Solve 2-state, 1-input Discrete Algebraic Riccati Equation (P, K) in pure Python:
       P = A^T P A - A^T P B (R + B^T P B)^-1 B^T P A + Q
       K = (R + B^T P B)^-1 B^T P A
    """
    a00, a01 = float(A[0][0]), float(A[0][1])
    a10, a11 = float(A[1][0]), float(A[1][1])
    b0, b1 = float(B[0][0]), float(B[1][0])
    q00, q01 = float(Q[0][0]), float(Q[0][1])
    q10, q11 = float(Q[1][0]), float(Q[1][1])
    r0 = float(R[0][0])

    p00, p01, p11 = q00, 0.5 * (q01 + q10), q11
    k0, k1 = 0.0, 0.0

    for _ in range(max_iter):
        # BtP = B^T @ P -> [btp0, btp1]
        btp0 = b0 * p00 + b1 * p01
        btp1 = b0 * p01 + b1 * p11
        s = r0 + btp0 * b0 + btp1 * b1
        if abs(s) < 1e-15:
            break
        # K = (BtP @ A) / s
        k0 = (btp0 * a00 + btp1 * a10) / s
        k1 = (btp0 * a01 + btp1 * a11) / s
        # Closed-loop A_cl = A - B @ K
        c00 = a00 - b0 * k0
        c01 = a01 - b0 * k1
        c10 = a10 - b1 * k0
        c11 = a11 - b1 * k1
        # M = A^T @ P
        m00 = a00 * p00 + a10 * p01
        m01 = a00 * p01 + a10 * p11
        m10 = a01 * p00 + a11 * p01
        m11 = a01 * p01 + a11 * p11
        # P_next = M @ A_cl + Q
        pn00 = m00 * c00 + m01 * c10 + q00
        pn01 = 0.5 * ((m00 * c01 + m01 * c11 + q01) + (m10 * c00 + m11 * c10 + q10))
        pn11 = m10 * c01 + m11 * c11 + q11
        diff = max(abs(pn00 - p00), abs(pn01 - p01), abs(pn11 - p11))
        p00, p01, p11 = pn00, pn01, pn11
        if diff < tol:
            break

    btp0 = b0 * p00 + b1 * p01
    btp1 = b0 * p01 + b1 * p11
    s = r0 + btp0 * b0 + btp1 * b1
    if abs(s) >= 1e-15:
        k0 = (btp0 * a00 + btp1 * a10) / s
        k1 = (btp0 * a01 + btp1 * a11) / s
    return [[p00, p01], [p01, p11]], [[k0, k1]]


def identify_wheel_plant(samples: List[TelemetrySample]) -> Dict[str, float]:
    """Identify first-order M3508 ground-loaded rotor model:
       dw/dt = -(1/tau)*w + b*(I_net)
       from 100 Hz UART7 telemetry samples.
    """
    xx00, xx01, xx11 = 0.0, 0.0, 0.0
    xy0, xy1 = 0.0, 0.0
    n_used = 0

    for k in range(1, len(samples)):
        s0, s1 = samples[k - 1], samples[k]
        dt = (s1.tick_ms - s0.tick_ms) * 0.001
        if not (0.003 <= dt <= 0.050):
            continue
        for i in range(4):
            w0 = s0.wheel_actual_rotor_rpm[i]
            w1 = s1.wheel_actual_rotor_rpm[i]
            u0 = float(s0.wheel_cmd_current[i])
            if abs(u0) < 150.0 and abs(w0) < 40.0:
                continue
            sgn = math.tanh(w0 / 80.0) if abs(w0) > 20.0 else math.tanh(u0 / 400.0)
            u_eff = u0 - 520.0 * sgn
            dw_dt = (w1 - w0) / dt
            x0, x1 = -w0, u_eff
            xx00 += x0 * x0
            xx01 += x0 * x1
            xx11 += x1 * x1
            xy0 += x0 * dw_dt
            xy1 += x1 * dw_dt
            n_used += 1

    if n_used < 30:
        return {"tau_s": 0.085, "b_rpm_s_per_unit": 2.40, "dc_gain_rpm_per_unit": 0.204, "samples_used": n_used}

    # Ridge-regularized normal equations around physical prior [1/tau=11.0, b=2.4]
    reg0, reg1 = 50.0, 50.0
    th0, th1 = _solve_2x2(
        ((xx00 + reg0, xx01), (xx01, xx11 + reg1)),
        (xy0 + reg0 * 11.0, xy1 + reg1 * 2.4),
    )
    inv_tau = _clamp(th0, 3.0, 35.0)
    b_gain = _clamp(th1, 0.8, 6.5)
    return {
        "tau_s": round(1.0 / inv_tau, 4),
        "b_rpm_s_per_unit": round(b_gain, 4),
        "dc_gain_rpm_per_unit": round(b_gain / inv_tau, 4),
        "samples_used": n_used,
    }


def identify_chassis_yaw_plant(samples: List[TelemetrySample]) -> Dict[str, float]:
    """Identify chassis yaw rotational response omega_ch vs wheel turn RPM."""
    ratios: List[float] = []
    xx00, xx01, xx11 = 0.0, 0.0, 0.0
    xy0, xy1 = 0.0, 0.0
    n_rows = 0

    for k in range(1, len(samples)):
        s0, s1 = samples[k - 1], samples[k]
        dt = (s1.tick_ms - s0.tick_ms) * 0.001
        if not (0.003 <= dt <= 0.050):
            continue
        turn_rpm0 = -0.25 * sum(s0.wheel_actual_rotor_rpm)
        w0 = s0.chassis_omega_rads
        w1 = s1.chassis_omega_rads
        dw_dt = (w1 - w0) / dt
        if abs(turn_rpm0) > 600.0 and abs(w0) > 0.8 and abs(dw_dt) < 6.0:
            ratios.append(w0 / turn_rpm0)
        if abs(turn_rpm0) > 150.0 or abs(w0) > 0.2:
            x0, x1 = -w0, turn_rpm0
            xx00 += x0 * x0
            xx01 += x0 * x1
            xx11 += x1 * x1
            xy0 += x0 * dw_dt
            xy1 += x1 * dw_dt
            n_rows += 1

    rads_per_rpm = float(median(ratios)) if len(ratios) >= 8 else 0.0023
    rads_per_rpm = _clamp(rads_per_rpm, 0.0018, 0.0045)

    if n_rows >= 20:
        reg0, reg1 = 25.0, 25.0
        th0, _ = _solve_2x2(
            ((xx00 + reg0, xx01), (xx01, xx11 + reg1)),
            (xy0 + reg0 * 10.0, xy1 + reg1 * (10.0 * rads_per_rpm)),
        )
        inv_tau = _clamp(th0, 3.5, 28.0)
        tau_yaw = 1.0 / inv_tau
    else:
        tau_yaw = 0.095

    return {
        "rads_per_turn_rpm": round(rads_per_rpm, 6),
        "turn_rpm_per_rads": round(1.0 / rads_per_rpm, 2),
        "tau_yaw_s": round(tau_yaw, 4),
    }


def synthesize_lqr_gains(
    wheel_plant: Dict[str, float],
    yaw_plant: Dict[str, float],
    q_wheel_err: float = 1.0,
    q_wheel_int: float = 180.0,
    r_wheel_cur: float = 0.030,
    q_yaw_rad: float = 65.0,
    q_omega_rads: float = 1.6,
    r_turn_rpm: float = 1.4e-5,
    mit_vel_share: float = 0.72,
    dt: float = 0.001,
) -> Dict[str, float]:
    """Synthesize 3-Layer (Outer LQR + Middle PID + Inner MIT Impedance) gains via DARE."""
    tau_w = wheel_plant.get("tau_s", 0.085)
    b_w = wheel_plant.get("b_rpm_s_per_unit", 2.40)
    rpm_to_rads = (2.0 * math.pi) / 60.0

    # 1. Wheel augmented discrete LQI model: x = [w_rpm, z_int]^T, u = I_cmd
    a_d = math.exp(-dt / tau_w)
    b_d = b_w * tau_w * (1.0 - a_d)
    A_w = [[a_d, 0.0], [-dt, 1.0]]
    B_w = [[b_d], [0.0]]
    Q_w = [[q_wheel_err, 0.0], [0.0, q_wheel_int]]
    R_w = [[r_wheel_cur]]
    _Pw, K_w = solve_dare(A_w, B_w, Q_w, R_w)
    total_k_rpm = _clamp(K_w[0][0], 4.5, 14.5)
    wheel_ki = _clamp(-K_w[0][1], 8.0, 38.0)

    # Split proportional velocity feedback cleanly between zero-lag Inner MIT Kd and Middle PID trim:
    mit_share = _clamp(mit_vel_share, 0.40, 0.88)
    wheel_mit_kd = _clamp((mit_share * total_k_rpm) / rpm_to_rads, 20.0, 125.0)
    wheel_kp = _clamp((1.0 - mit_share) * total_k_rpm, 1.0, 6.0)

    # Synthesize overdamped Inner MIT rotor phase-locking spring stiffness Kp_mit (zeta >= 1.15):
    cl_bw_rads = max(12.0, total_k_rpm * b_w)
    wheel_mit_kp = _clamp(0.28 * wheel_mit_kd * cl_bw_rads, 140.0, 520.0)

    # 2. Outer Chassis rotational state-space LQR: x = [psi_ch, omega_ch]^T, u = turn_rpm
    tau_y = yaw_plant.get("tau_yaw_s", 0.095)
    k_rads_per_rpm = yaw_plant.get("rads_per_turn_rpm", 0.0023)
    ay_d = math.exp(-dt / tau_y)
    by_d = k_rads_per_rpm * (1.0 - ay_d)
    A_c = [[1.0, dt], [0.0, ay_d]]
    B_c = [[0.5 * dt * by_d], [by_d]]
    Q_c = [[q_yaw_rad, 0.0], [0.0, q_omega_rads]]
    R_c = [[r_turn_rpm]]
    _Pc, K_c = solve_dare(A_c, B_c, Q_c, R_c)
    lqr_yaw_kp = _clamp(K_c[0][0], 650.0, 3600.0)
    lqr_omega_kd = _clamp(K_c[0][1], 90.0, 800.0)

    est_lead_s = _clamp(1.0 / cl_bw_rads + 0.012, 0.015, 0.065)

    return {
        "total_vel_gain_rpm": round(total_k_rpm, 3),
        "wheel_mit_kp": round(wheel_mit_kp, 1),
        "wheel_mit_kd": round(wheel_mit_kd, 2),
        "wheel_kp": round(wheel_kp, 3),
        "wheel_ki": round(wheel_ki, 3),
        "wheel_kd": 0.035,
        "lqr_yaw_kp": round(lqr_yaw_kp, 1),
        "lqr_omega_kd": round(lqr_omega_kd, 1),
        "yaw_mit_kp": 0.0,
        "yaw_mit_kd": 2.8,
        "spintop_lead_s": round(est_lead_s, 4),
        "spintop_rpm_for_6rads": round(6.0 / max(0.0018, k_rads_per_rpm), 0),
    }
