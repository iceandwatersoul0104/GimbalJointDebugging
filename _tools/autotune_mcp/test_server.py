"""Unit tests for the UART7 PID + LQR Auto-Tuning protocol, DARE solver, evaluator, and MCP server."""

import asyncio
import math
import struct
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from evaluator import (
    evaluate_spintop_trial,
    evaluate_straight_trial,
    evaluate_turn_gimbal_trial,
)
from lqr_designer import (
    identify_chassis_yaw_plant,
    identify_wheel_plant,
    solve_dare,
    synthesize_lqr_gains,
)
import server
from uart7_client import (
    FRAME_SIZE_V4,
    MAGIC,
    M3508_GEAR_RATIO,
    MPS_PER_ROTOR_RPM,
    TelemetrySample,
    TuneParams,
    VERSION_V4,
    crc16_mcrf4xx,
    parse_v4_frame,
)


def _make_mock_sample(idx: int, vx_mps: float = 0.5, omega_ch: float = 0.0, mode: int = 1) -> TelemetrySample:
    r_rpm = vx_mps / MPS_PER_ROTOR_RPM
    return TelemetrySample(
        host_time_s=idx * 0.01,
        sequence=idx + 1,
        tick_ms=idx * 10,
        wheel_target_rotor_rpm=[-r_rpm, r_rpm, r_rpm, -r_rpm],
        wheel_actual_rotor_rpm=[-r_rpm * 0.95, r_rpm * 0.95, r_rpm * 0.95, -r_rpm * 0.95],
        wheel_cmd_current=[-1200, 1200, 1200, -1200],
        wheel_torque_current=[-1150, 1150, 1150, -1150],
        wheel_online=[1, 1, 1, 1],
        imu_online=1,
        imu_yaw_deg=0.1,
        imu_yaw_rate_dps=0.0,
        imu_gyro_dps=[0.0, 0.0, 0.0],
        imu_accel_mps2=[0.0, 0.0, 9.81],
        yaw_online=1,
        yaw_enabled=1,
        yaw_rel_rad=-omega_ch * idx * 0.01,
        yaw_vel_rads=-omega_ch,
        yaw_torque_nm=0.1,
        yaw_target_rad=0.0,
        yaw_world_rad=0.002,
        forward_mps=vx_mps * math.cos(omega_ch * idx * 0.01),
        right_mps=-vx_mps * math.sin(omega_ch * idx * 0.01),
        x_m=vx_mps * idx * 0.01,
        y_m=0.002,
        chassis_heading_rad=omega_ch * idx * 0.01,
        distance_m=abs(vx_mps) * idx * 0.01,
        speed_scale=1.0,
        heading_error_deg=0.1,
        heading_correction_rpm=5.0,
        rc_online=0,
        rc_sw0=2,
        rc_sw1=2,
        world_pitch_rad=0.0,
        enc_pitch_rad=0.0,
        report_rate_hz=100,
        rx_cmd_count=1,
        last_rx_seq=1,
        rx_crc_errors=0,
        robot_mode=mode,
    )


class AutoTuneMcpTests(unittest.TestCase):
    def test_crc16_and_tune_pack_size(self):
        self.assertEqual(crc16_mcrf4xx(b"123456789"), 0x6F91)
        p = TuneParams()
        self.assertEqual(len(p.pack()), 76)

    def test_v4_frame_roundtrip(self):
        buf = bytearray(FRAME_SIZE_V4)
        struct.pack_into("<HBHII", buf, 0, MAGIC, VERSION_V4, FRAME_SIZE_V4, 77, 1230)
        struct.pack_into("<H", buf, 318 + 40, 100)
        struct.pack_into("<H", buf, 318 + 44, 0x1234)
        crc = crc16_mcrf4xx(bytes(buf[:-2]))
        struct.pack_into("<H", buf, FRAME_SIZE_V4 - 2, crc)
        parsed = parse_v4_frame(bytes(buf), 1.23)
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed.sequence, 77)
        self.assertEqual(parsed.last_rx_seq, 0x1234)

    def test_dare_and_lqr_synthesis(self):
        A = [[1.0, 0.01], [0.0, 0.90]]
        B = [[0.0], [0.05]]
        Q = [[10.0, 0.0], [0.0, 1.0]]
        R = [[0.1]]
        P, K = solve_dare(A, B, Q, R)
        # Closed-loop A_cl = A - B @ K Jury stability test: |det| < 1 and |tr| < 1 + det
        c00, c01 = A[0][0] - B[0][0] * K[0][0], A[0][1] - B[0][0] * K[0][1]
        c10, c11 = A[1][0] - B[1][0] * K[0][0], A[1][1] - B[1][0] * K[0][1]
        tr = c00 + c11
        det = c00 * c11 - c01 * c10
        self.assertLess(abs(det), 1.0)
        self.assertLess(abs(tr), 1.0 + det)

        syn = synthesize_lqr_gains(
            {"tau_s": 0.08, "b_rpm_s_per_unit": 2.5},
            {"tau_yaw_s": 0.09, "rads_per_turn_rpm": 0.0028},
        )
        self.assertGreater(syn["wheel_mit_kd"], 20.0)
        self.assertGreater(syn["wheel_mit_kp"], 140.0)
        self.assertGreater(syn["wheel_kp"], 1.0)
        self.assertGreater(syn["lqr_yaw_kp"], 600.0)

    def test_evaluators_and_mcp_tools(self):
        straight_samples = [_make_mock_sample(i, vx_mps=0.55, omega_ch=0.0, mode=1) for i in range(60)]
        m_st = evaluate_straight_trial(straight_samples)
        self.assertEqual(m_st["valid"], 1.0)
        self.assertLess(m_st["cost_j"], 0.5)

        spintop_samples = [_make_mock_sample(i, vx_mps=0.55, omega_ch=6.0, mode=2) for i in range(60)]
        m_sp = evaluate_spintop_trial(spintop_samples, expected_spin_rads=6.0, expected_fwd_mps=0.55)
        self.assertEqual(m_sp["valid"], 1.0)
        self.assertGreater(m_sp["spin_retention_ratio"], 0.9)

        # Verify MCP server exposes all 7 expected tools and read-only tools execute cleanly
        tools = asyncio.run(server.mcp.list_tools())
        names = {t.name for t in tools}
        self.assertEqual(
            names,
            {
                "uart7_check_link",
                "get_current_params",
                "set_tuning_params",
                "compute_lqr_from_model",
                "run_evaluated_maneuver",
                "run_full_autotune",
                "emergency_stop",
            },
        )
        lqr_out = asyncio.run(server.compute_lqr_from_model())
        self.assertIn("synthesized_gains", lqr_out)


if __name__ == "__main__":
    unittest.main()
