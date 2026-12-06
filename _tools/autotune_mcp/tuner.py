"""End-to-end automated tuning engine for Normal-mode PID & Spintop LQR over UART7."""

from __future__ import annotations

from dataclasses import replace
import json
import math
from pathlib import Path
import time
from typing import Any, Dict, List, Optional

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
from uart7_client import (
    LEGACY_UNTUNED_PARAMS,
    MANEUVER_SPINTOP_ROUNDTRIP,
    MANEUVER_STRAIGHT_ROUNDTRIP,
    MANEUVER_TURN_ROUNDTRIP,
    MPS_PER_ROTOR_RPM,
    TuneParams,
    Uart7Client,
)


def check_safety_ready(client: Uart7Client) -> Dict[str, Any]:
    ok, rtt_ms, sample = client.ping()
    if not ok or sample is None:
        raise RuntimeError(f"UART7 ({client.port}) 未响应 Ping，请确认 DAP_WL 与车辆上电在线。")
    if sample.rc_online != 0 and sample.rc_sw0 == 2:
        raise RuntimeError("遥控器当前处于开启且左拨杆为 HL 急停档；请关闭遥控器或切至 CL+下档待机以允许自动调参。")
    if sample.imu_online == 0:
        raise RuntimeError("板载 USART10 IMU 离线，无法执行闭环调参。")
    return {
        "connected": True,
        "port": client.port,
        "rtt_ms": round(rtt_ms, 2),
        "imu_online": sample.imu_online,
        "yaw_online": sample.yaw_online,
        "rc_online": sample.rc_online,
        "robot_mode": sample.robot_mode,
    }


def evaluate_full_suite(
    client: Uart7Client,
    params: TuneParams,
    leg_ms: int = 600,
    vx_norm: float = 0.55,
    wz_norm: float = 0.55,
    fence_m: float = 0.85,
) -> Dict[str, Any]:
    """Apply `params` in RAM and run all 3 zero-net-displacement real-ground maneuvers:
      1. Normal Straight Roundtrip (Wheel PID + Straight-line LQR/PID)
      2. Normal Turn Roundtrip     (Turn PID + Big Yaw IMU Stabilization PID)
      3. Spintop + Fwd/Back        (Spintop LQR spin retention + fwd speed + phase lead)
    """
    if not client.set_tune_params(params):
        raise RuntimeError("UART7 下发调参结构体未收到板端 ACK")
    time.sleep(0.15)

    s_straight = client.execute_maneuver(
        MANEUVER_STRAIGHT_ROUNDTRIP, leg_ms=leg_ms, vx_norm=vx_norm, fence_m=fence_m
    )
    time.sleep(0.35)

    s_turn = client.execute_maneuver(
        MANEUVER_TURN_ROUNDTRIP, leg_ms=max(450, leg_ms - 100), wz_norm=wz_norm, fence_m=fence_m
    )
    time.sleep(0.35)

    s_spintop = client.execute_maneuver(
        MANEUVER_SPINTOP_ROUNDTRIP, leg_ms=leg_ms + 100, vx_norm=vx_norm, fence_m=fence_m
    )
    time.sleep(0.40)

    exp_fwd_mps = vx_norm * params.max_translate_rpm * MPS_PER_ROTOR_RPM * 0.80
    m_straight = evaluate_straight_trial(s_straight)
    m_turn = evaluate_turn_gimbal_trial(s_turn)
    m_spintop = evaluate_spintop_trial(
        s_spintop,
        expected_spin_rads=min(params.spintop_target_rads, 5.5),
        expected_fwd_mps=max(0.35, exp_fwd_mps),
    )

    total_j = (
        0.35 * m_straight["cost_j"]
        + 0.25 * m_turn["cost_j"]
        + 0.40 * m_spintop["cost_j"]
    )

    return {
        "total_cost_j": round(total_j, 4),
        "params": params.to_dict(),
        "straight": m_straight,
        "turn_gimbal": m_turn,
        "spintop": m_spintop,
        "_raw_straight": s_straight,
        "_raw_turn": s_turn,
        "_raw_spintop": s_spintop,
    }


def strip_raw(entry: Dict[str, Any]) -> Dict[str, Any]:
    return {k: v for k, v in entry.items() if not k.startswith("_raw_")}


def run_auto_tuning_pipeline(
    port: str = "COM6",
    baud: int = 921600,
    out_dir: Optional[str] = None,
    leg_ms: int = 550,
    vx_norm: float = 0.52,
    wz_norm: float = 0.52,
    fence_m: float = 0.85,
) -> Dict[str, Any]:
    """Complete 4-Stage Real-Ground Closed-Loop PID + LQR Auto-Tuning Pipeline:
      Stage 0: Measure Legacy Pre-Tuning Baseline (proves 'slow spintop+fwd' & 'veer')
      Stage 1: Online Plant Identification (M3508 wheel tau/gain + Chassis rotational plant)
               & Discrete Algebraic Riccati Equation (DARE) LQR/LQI Gain Synthesis
      Stage 2: Normal-Mode Wheel PID + Straight-Line Hold + Gimbal IMU Yaw PID Refinement
      Stage 3: Spintop LQR Spin-Rate & Rotational Phase-Lead (`spintop_lead_s`) Closed-Loop Refinement
      Stage 4: Final Full-Suite Verification & Artifact Persistence
    """
    trials: List[Dict[str, Any]] = []
    t_start = time.time()

    with Uart7Client(port=port, baud=baud) as client:
        health = check_safety_ready(client)
        client.set_report_rate(100)

        # ---- Stage 0: Legacy Baseline Evaluation ----
        legacy_eval = evaluate_full_suite(
            client, LEGACY_UNTUNED_PARAMS, leg_ms=leg_ms, vx_norm=vx_norm, wz_norm=wz_norm, fence_m=fence_m
        )
        legacy_record = {"stage": "0_legacy_baseline", **strip_raw(legacy_eval)}
        trials.append(legacy_record)

        # ---- Stage 1: System ID from real ground telemetry + DARE LQR Synthesis ----
        id_Params = TuneParams()
        id_eval = evaluate_full_suite(
            client, id_Params, leg_ms=leg_ms, vx_norm=vx_norm, wz_norm=wz_norm, fence_m=fence_m
        )
        wheel_plant = identify_wheel_plant(
            id_eval["_raw_straight"] + id_eval["_raw_turn"]
        )
        yaw_plant = identify_chassis_yaw_plant(
            id_eval["_raw_turn"] + id_eval["_raw_spintop"]
        )
        trials.append({"stage": "1_initial_seed", **strip_raw(id_eval)})

        best_params = id_Params
        best_straight_j = id_eval["straight"]["cost_j"]
        best_turn_j = id_eval["turn_gimbal"]["cost_j"]
        best_spintop_j = id_eval["spintop"]["cost_j"]
        best_total_j = id_eval["total_cost_j"]

        # Test 3 LQR+PID+MIT profiles synthesized via DARE from identified plant
        lqr_profiles = [
            ("1b_dare_mit_balanced", 1.0, 190.0, 0.030, 68.0, 1.6, 1.4e-5, 0.72),
            ("1c_dare_mit_stiff",    1.6, 280.0, 0.022, 95.0, 2.2, 1.1e-5, 0.78),
            ("1d_dare_mit_compliant",0.75,130.0, 0.042, 48.0, 1.2, 1.9e-5, 0.65),
        ]
        for label, qw, qi, rw, qy, qo, rt, mit_share in lqr_profiles:
            syn = synthesize_lqr_gains(
                wheel_plant, yaw_plant,
                q_wheel_err=qw, q_wheel_int=qi, r_wheel_cur=rw,
                q_yaw_rad=qy, q_omega_rads=qo, r_turn_rpm=rt,
                mit_vel_share=mit_share,
            )
            cand = replace(
                best_params,
                wheel_mit_kp=syn["wheel_mit_kp"],
                wheel_mit_kd=syn["wheel_mit_kd"],
                wheel_kp=syn["wheel_kp"],
                wheel_ki=syn["wheel_ki"],
                wheel_kd=syn["wheel_kd"],
                lqr_yaw_kp=syn["lqr_yaw_kp"],
                lqr_omega_kd=syn["lqr_omega_kd"],
                spintop_lead_s=syn["spintop_lead_s"],
                spintop_base_rpm=float(min(3000.0, max(2300.0, syn["spintop_rpm_for_6rads"] * 0.94))),
            )
            client.set_tune_params(cand)
            time.sleep(0.10)
            s_st = client.execute_maneuver(
                MANEUVER_STRAIGHT_ROUNDTRIP, leg_ms=leg_ms, vx_norm=vx_norm, fence_m=fence_m
            )
            time.sleep(0.25)
            m_st = evaluate_straight_trial(s_st)
            trials.append({"stage": label, "params": cand.to_dict(), "straight": m_st})
            if m_st["valid"] > 0 and m_st["cost_j"] < best_straight_j:
                best_straight_j = m_st["cost_j"]
                best_params = cand

        # ---- Stage 2A: Normal-Mode Wheel MIT Impedance + PID + LQR Cumulative Refinement ----
        for label, mod_fn in [
            ("2a_mit_phase_spring_up", lambda p: replace(p, wheel_mit_kp=min(600.0, round(p.wheel_mit_kp * 1.35, 1)))),
            ("2b_mit_damping_up",      lambda p: replace(p, wheel_mit_kd=min(130.0, round(p.wheel_mit_kd * 1.22, 2)))),
            ("2c_lqr_yaw_hold_up",     lambda p: replace(p, lqr_yaw_kp=min(3600.0, max(1450.0, round(p.lqr_yaw_kp * 1.35, 1))),
                                                            lqr_omega_kd=min(700.0, max(210.0, round(p.lqr_omega_kd * 1.25, 1))))),
        ]:
            cand = mod_fn(best_params)
            client.set_tune_params(cand)
            time.sleep(0.10)
            s_st = client.execute_maneuver(
                MANEUVER_STRAIGHT_ROUNDTRIP, leg_ms=leg_ms, vx_norm=vx_norm, fence_m=fence_m
            )
            time.sleep(0.25)
            m_st = evaluate_straight_trial(s_st)
            trials.append({"stage": label, "params": cand.to_dict(), "straight": m_st})
            if m_st["valid"] > 0 and m_st["cost_j"] < best_straight_j:
                best_straight_j = m_st["cost_j"]
                best_params = cand

        # ---- Stage 2B: Gimbal Big-Yaw LQR + PID + Quiet Damiao 20kHz Hardware MIT Tuning ----
        # Bounded below Nyquist limit of HI91 50-58ms sensor group delay (>60 deg phase margin)
        gimbal_candidates = [
            ("2d_gimbal_mit_base",  replace(best_params, imu_yaw_kp=4.6, imu_yaw_ki=1.0, imu_yaw_kd=0.06, yaw_mit_kp=0.0, yaw_mit_kd=3.35)),
            ("2e_gimbal_mit_crisp", replace(best_params, imu_yaw_kp=5.2, imu_yaw_ki=1.2, imu_yaw_kd=0.08, yaw_mit_kp=0.0, yaw_mit_kd=3.45)),
            ("2f_gimbal_mit_soft",  replace(best_params, imu_yaw_kp=4.0, imu_yaw_ki=0.8, imu_yaw_kd=0.05, yaw_mit_kp=0.0, yaw_mit_kd=3.15)),
        ]
        best_gimbal_j = 999.0
        best_gimbal_params = best_params
        for label, cand in gimbal_candidates:
            client.set_tune_params(cand)
            time.sleep(0.10)
            s_tn = client.execute_maneuver(
                MANEUVER_TURN_ROUNDTRIP, leg_ms=max(450, leg_ms - 80), wz_norm=wz_norm, fence_m=fence_m
            )
            time.sleep(0.25)
            m_tn = evaluate_turn_gimbal_trial(s_tn)
            trials.append({"stage": label, "params": cand.to_dict(), "turn_gimbal": m_tn})
            if m_tn["valid"] > 0 and m_tn["cost_j"] < best_gimbal_j:
                best_gimbal_j = m_tn["cost_j"]
                best_gimbal_params = cand
        best_params = best_gimbal_params

        # ---- Stage 3: Spintop LQR + Phase-Lead (`spintop_lead_s`) Closed-Loop Tuning ----
        # Measure signed veer angle first, then analytically compute exact delta_lead_s = veer_rad / omega_ch!
        exp_fwd_mps = max(0.35, vx_norm * best_params.max_translate_rpm * MPS_PER_ROTOR_RPM * 0.80)
        client.set_tune_params(best_params)
        time.sleep(0.06)
        s_sp0 = client.execute_maneuver(
            MANEUVER_SPINTOP_ROUNDTRIP, leg_ms=leg_ms + 100, vx_norm=vx_norm, fence_m=fence_m
        )
        m_sp0 = evaluate_spintop_trial(s_sp0, expected_spin_rads=5.5, expected_fwd_mps=exp_fwd_mps)
        trials.append({"stage": "3a_spintop_probe0", "params": best_params.to_dict(), "spintop": m_sp0})
        best_spintop_j = m_sp0["cost_j"]

        # Analytical phase-lead correction from measured signed veer angle & spin rate!
        omega_meas = max(2.5, m_sp0.get("mean_spin_omega_rads", 5.0))
        veer_rad = math.radians(m_sp0.get("signed_veer_deg", 0.0))
        lead_corr_a = float(max(-0.10, min(0.14, best_params.spintop_lead_s + 0.85 * (veer_rad / omega_meas))))
        lead_corr_b = float(max(-0.10, min(0.14, best_params.spintop_lead_s - 0.85 * (veer_rad / omega_meas))))

        spintop_candidates = [
            ("3b_spintop_lead_pos", replace(best_params, spintop_lead_s=round(lead_corr_a, 4), spintop_base_rpm=2500.0, spintop_target_rads=6.5)),
            ("3c_spintop_lead_neg", replace(best_params, spintop_lead_s=round(lead_corr_b, 4), spintop_base_rpm=2500.0, spintop_target_rads=6.5)),
            ("3d_spintop_high_pwr", replace(best_params, spintop_base_rpm=2750.0, spintop_target_rads=7.2, max_wheel_rpm=5200.0, max_translate_rpm=2700.0)),
        ]
        for label, cand in spintop_candidates:
            # Keep winning spintop_lead_s as we progress!
            if label == "3d_spintop_high_pwr":
                cand = replace(cand, spintop_lead_s=best_params.spintop_lead_s)
            client.set_tune_params(cand)
            time.sleep(0.06)
            exp_v = max(0.35, vx_norm * cand.max_translate_rpm * MPS_PER_ROTOR_RPM * 0.80)
            s_sp = client.execute_maneuver(
                MANEUVER_SPINTOP_ROUNDTRIP, leg_ms=leg_ms + 100, vx_norm=vx_norm, fence_m=fence_m
            )
            m_sp = evaluate_spintop_trial(s_sp, expected_spin_rads=min(cand.spintop_target_rads, 6.0), expected_fwd_mps=exp_v)
            time.sleep(0.35)
            trials.append({"stage": label, "params": cand.to_dict(), "spintop": m_sp})
            if m_sp["valid"] > 0 and m_sp["cost_j"] < best_spintop_j:
                best_spintop_j = m_sp["cost_j"]
                best_params = cand

        # ---- Stage 4: Final Full-Suite Verification with Winning Parameters ----
        time.sleep(0.45)
        final_eval = evaluate_full_suite(
            client, best_params, leg_ms=leg_ms, vx_norm=vx_norm, wz_norm=wz_norm, fence_m=fence_m
        )
        final_record = {"stage": "4_final_verified_best", **strip_raw(final_eval)}
        trials.append(final_record)
        if id_eval["total_cost_j"] < final_record["total_cost_j"]:
            best_params = id_Params
            final_record = {"stage": "4_final_verified_best_seed", **strip_raw(id_eval)}

        # Leave winning parameters active in RAM and ensure stopped safely
        client.set_tune_params(best_params)
        client.emergency_stop()

    summary = {
        "elapsed_s": round(time.time() - t_start, 2),
        "link_health": health,
        "identified_wheel_plant": wheel_plant,
        "identified_yaw_plant": yaw_plant,
        "legacy_baseline": legacy_record,
        "final_best": final_record,
        "best_params": best_params.to_dict(),
        "improvement": {
            "total_cost_j_before": legacy_record["total_cost_j"],
            "total_cost_j_after": final_record["total_cost_j"],
            "straight_yaw_drift_max_deg_before": legacy_record["straight"]["yaw_drift_max_deg"],
            "straight_yaw_drift_max_deg_after": final_record["straight"]["yaw_drift_max_deg"],
            "spintop_omega_rads_before": legacy_record["spintop"]["mean_spin_omega_rads"],
            "spintop_omega_rads_after": final_record["spintop"]["mean_spin_omega_rads"],
            "spintop_fwd_mps_before": legacy_record["spintop"]["achieved_fwd_mps"],
            "spintop_fwd_mps_after": final_record["spintop"]["achieved_fwd_mps"],
            "gimbal_yaw_rmse_deg_before": legacy_record["turn_gimbal"]["gimbal_yaw_rmse_deg"],
            "gimbal_yaw_rmse_deg_after": final_record["turn_gimbal"]["gimbal_yaw_rmse_deg"],
        },
        "trials": trials,
    }

    if out_dir:
        out_path = Path(out_dir)
        out_path.mkdir(parents=True, exist_ok=True)
        (out_path / "autotune_result.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
        )

    return summary


if __name__ == "__main__":
    import argparse
    import math

    ap = argparse.ArgumentParser(description="Run real-ground PID + LQR autotuning over UART7")
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--out", default="artifacts/lqr-pid-autotune")
    ap.add_argument("--leg-ms", type=int, default=550)
    ap.add_argument("--vx", type=float, default=0.52)
    ap.add_argument("--wz", type=float, default=0.52)
    args = ap.parse_args()

    res = run_auto_tuning_pipeline(
        port=args.port,
        baud=args.baud,
        out_dir=args.out,
        leg_ms=args.leg_ms,
        vx_norm=args.vx,
        wz_norm=args.wz,
    )
    print(json.dumps(res["improvement"], ensure_ascii=False, indent=2))
    print("Best Params:", json.dumps(res["best_params"], ensure_ascii=False, indent=2))
