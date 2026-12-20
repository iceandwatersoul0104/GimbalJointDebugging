"""Full-duplex UART7 V4 telemetry & online PID/LQR tuning client for CtrBoard-H7."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from pathlib import Path
import re
import struct
import time
from typing import List, Optional

import serial

MAGIC = 0x5AA5
VERSION_V4 = 4
CMD_VERSION_FIXED = 0x81
CMD_VERSION_PAYLOAD = 0x82
FRAME_SIZE_V4 = 372

CMD_PING = 1
CMD_SET_RATE_HZ = 2
CMD_RESET_ODOM = 3
CMD_RESET_STATS = 4

PCMD_STOP_ABORT = 0x10
PCMD_SET_TUNE_PARAMS = 0x11
PCMD_RESET_DEFAULT = 0x12
PCMD_RUN_MANEUVER = 0x13

MANEUVER_STOP = 0
MANEUVER_STRAIGHT_ROUNDTRIP = 1
MANEUVER_TURN_ROUNDTRIP = 2
MANEUVER_SPINTOP_ROUNDTRIP = 3
MANEUVER_PULSE = 4
MANEUVER_STRAFE_ROUNDTRIP = 5

M3508_GEAR_RATIO = 3591.0 / 187.0
WHEEL_RADIUS_M = 0.076
# X-type 45-deg omni-wheel chassis translation speed (m/s) per axis-component rotor RPM
MPS_PER_ROTOR_RPM = math.sqrt(2.0) * (2.0 * math.pi * WHEEL_RADIUS_M) / (60.0 * M3508_GEAR_RATIO)


def crc16_mcrf4xx(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x8408) if (crc & 1) else (crc >> 1)
    return crc


def wrap_pi(rad: float) -> float:
    while rad > math.pi:
        rad -= 2.0 * math.pi
    while rad < -math.pi:
        rad += 2.0 * math.pi
    return rad


@dataclass
class TuneParams:
    # 1. Middle Layer: 4x M3508 Residual Disturbance-Rejection PID
    wheel_kp: float = 2.30
    wheel_ki: float = 34.0
    wheel_kd: float = 0.035
    wheel_ff_current: float = 650.0
    wheel_max_current: float = 8000.0
    # 2. Outer + Middle Gimbal Big-Yaw IMU Stabilization LQR/PID
    # 2. Outer + Middle Gimbal Big-Yaw (LQR + PID -> 20kHz Damiao MIT, delay-matched to HI91)
    imu_yaw_kp: float = 4.6
    imu_yaw_ki: float = 1.0
    imu_yaw_kd: float = 0.06
    # 3. Outer Layer: Chassis Straight-Line & Spintop State-Space LQR + Phase Lead
    lqr_yaw_kp: float = 1950.0
    lqr_omega_kd: float = 225.0
    spintop_lead_s: float = 0.0185
    # 4. Dynamic Speed & Spin Allocation
    max_wheel_rpm: float = 5200.0
    max_translate_rpm: float = 2700.0
    spintop_base_rpm: float = 2750.0
    spintop_target_rads: float = 7.0
    # 5. Bottom Layer: Inner 1kHz M3508 MIT & 20kHz Damiao Hardware MIT Impedance
    wheel_mit_kp: float = 380.0
    wheel_mit_kd: float = 56.4
    yaw_mit_kp: float = 0.0
    yaw_mit_kd: float = 3.35

    def pack(self) -> bytes:
        return struct.pack(
            "<19f",
            self.wheel_kp,
            self.wheel_ki,
            self.wheel_kd,
            self.wheel_ff_current,
            self.wheel_max_current,
            self.imu_yaw_kp,
            self.imu_yaw_ki,
            self.imu_yaw_kd,
            self.lqr_yaw_kp,
            self.lqr_omega_kd,
            self.spintop_lead_s,
            self.max_wheel_rpm,
            self.max_translate_rpm,
            self.spintop_base_rpm,
            self.spintop_target_rads,
            self.wheel_mit_kp,
            self.wheel_mit_kd,
            self.yaw_mit_kp,
            self.yaw_mit_kd,
        )

    def to_dict(self) -> dict:
        return {k: round(float(v), 5) for k, v in asdict(self).items()}


# Reproduces the legacy pre-tuning behavior (no MIT impedance, no LQR) for before/after comparison
LEGACY_UNTUNED_PARAMS = TuneParams(
    wheel_kp=2.1,
    wheel_ki=1.8,
    wheel_kd=0.0,
    wheel_ff_current=700.0,
    wheel_max_current=3400.0,
    imu_yaw_kp=8.0,
    imu_yaw_ki=2.5,
    imu_yaw_kd=0.15,
    lqr_yaw_kp=0.0,
    lqr_omega_kd=0.0,
    spintop_lead_s=0.0,
    max_wheel_rpm=1800.0,
    max_translate_rpm=1800.0,
    spintop_base_rpm=1800.0,
    spintop_target_rads=4.5,
    wheel_mit_kp=0.0,
    wheel_mit_kd=0.0,
    yaw_mit_kp=0.0,
    yaw_mit_kd=3.5,
)


@dataclass
class TelemetrySample:
    host_time_s: float
    sequence: int
    tick_ms: int
    # 4 wheels (ID1 RF, ID2 LF, ID3 LR, ID4 RR) in rotor RPM & raw C620 current
    wheel_target_rotor_rpm: List[float]
    wheel_actual_rotor_rpm: List[float]
    wheel_cmd_current: List[int]
    wheel_torque_current: List[int]
    wheel_online: List[int]
    # IMU & Big Yaw
    imu_online: int
    imu_yaw_deg: float
    imu_yaw_rate_dps: float
    imu_gyro_dps: List[float]
    imu_accel_mps2: List[float]
    yaw_online: int
    yaw_enabled: int
    yaw_rel_rad: float
    yaw_vel_rads: float
    yaw_torque_nm: float
    yaw_target_rad: float
    yaw_world_rad: float
    # Chassis & Odometry
    forward_mps: float
    right_mps: float
    x_m: float
    y_m: float
    chassis_heading_rad: float
    distance_m: float
    speed_scale: float
    heading_error_deg: float
    heading_correction_rpm: float
    # RC & ExtV4
    rc_online: int
    rc_sw0: int
    rc_sw1: int
    world_pitch_rad: float
    enc_pitch_rad: float
    report_rate_hz: int
    rx_cmd_count: int
    last_rx_seq: int
    rx_crc_errors: int
    robot_mode: int

    @property
    def chassis_omega_rads(self) -> float:
        # World gimbal gyro Z (rad/s) minus relative gimbal-to-chassis rate (rad/s)
        return math.radians(self.imu_yaw_rate_dps) - self.yaw_vel_rads


def parse_v4_frame(raw: bytes, host_time_s: float) -> Optional[TelemetrySample]:
    if len(raw) != FRAME_SIZE_V4:
        return None
    magic, ver, sz, seq, tick_ms = struct.unpack_from("<HBHII", raw, 0)
    if magic != MAGIC or ver != VERSION_V4 or sz != FRAME_SIZE_V4:
        return None
    exp_crc = struct.unpack_from("<H", raw, FRAME_SIZE_V4 - 2)[0]
    if crc16_mcrf4xx(raw[:-2]) != exp_crc:
        return None

    wt_rpm, wa_rpm, w_cmd, w_tor, w_on = [], [], [], [], []
    for i in range(4):
        t_w, a_w, r_rpm, out_c, tor_c, _ang, _tmp, on = struct.unpack_from(
            "<ffhhhHBB", raw, 13 + i * 18
        )
        wt_rpm.append(t_w * M3508_GEAR_RATIO)
        wa_rpm.append(float(r_rpm))
        w_cmd.append(int(out_c))
        w_tor.append(int(tor_c))
        w_on.append(int(on))

    gx, gy, gz, ax, ay, az, yaw_deg, yaw_rate_dps, _itemp, _scnt, _ecnt, imu_on, _cal = (
        struct.unpack_from("<9fIIBB", raw, 85)
    )
    (
        yaw_rel,
        _yaw_pos,
        yaw_vel,
        yaw_tor,
        yaw_tgt,
        _yaw_trate,
        _yaw_rrate,
        yaw_wld,
        _mos,
        _coil,
        _fmask,
        _mstate,
        _cstate,
        yaw_en,
        yaw_on,
        _pval,
    ) = struct.unpack_from("<8f4I4B", raw, 131)

    _ch0, _ch1, _ch2, _ch3, _ch4, _rfc, _rinv, _ruerr, sw0, sw1, rc_on = (
        struct.unpack_from("<5h3I3B", raw, 183)
    )
    (
        fwd_mps,
        right_mps,
        x_m,
        y_m,
        ch_heading,
        dist_m,
        spd_scale,
        herr_deg,
        hcorr_rpm,
        _amask,
        _cmode,
    ) = struct.unpack_from("<9fII", raw, 208)

    (
        wp,
        ep,
        _tp,
        _wr,
        _vy,
        _vp,
        _vd,
        _vrx,
        _vtx,
        _pcmd,
        _vcrc,
        rate_hz,
        rx_cmds,
        last_seq,
        rx_crc_err,
        _von,
        _vtrk,
        _vact,
        r_mode,
    ) = struct.unpack_from("<7fIIh5H4B", raw, 318)

    return TelemetrySample(
        host_time_s=host_time_s,
        sequence=seq,
        tick_ms=tick_ms,
        wheel_target_rotor_rpm=wt_rpm,
        wheel_actual_rotor_rpm=wa_rpm,
        wheel_cmd_current=w_cmd,
        wheel_torque_current=w_tor,
        wheel_online=w_on,
        imu_online=imu_on,
        imu_yaw_deg=yaw_deg,
        imu_yaw_rate_dps=yaw_rate_dps,
        imu_gyro_dps=[gx, gy, gz],
        imu_accel_mps2=[ax, ay, az],
        yaw_online=yaw_on,
        yaw_enabled=yaw_en,
        yaw_rel_rad=yaw_rel,
        yaw_vel_rads=yaw_vel,
        yaw_torque_nm=yaw_tor,
        yaw_target_rad=yaw_tgt,
        yaw_world_rad=yaw_wld,
        forward_mps=fwd_mps,
        right_mps=right_mps,
        x_m=x_m,
        y_m=y_m,
        chassis_heading_rad=ch_heading,
        distance_m=dist_m,
        speed_scale=spd_scale,
        heading_error_deg=herr_deg,
        heading_correction_rpm=hcorr_rpm,
        rc_online=rc_on,
        rc_sw0=sw0,
        rc_sw1=sw1,
        world_pitch_rad=wp,
        enc_pitch_rad=ep,
        report_rate_hz=rate_hz,
        rx_cmd_count=rx_cmds,
        last_rx_seq=last_seq,
        rx_crc_errors=rx_crc_err,
        robot_mode=r_mode,
    )


SWD_MAILBOX_MAGIC = 0x5AA5BEEF


class _SwdMailboxBridge:
    """Zero-halt live SWD AHB-AP fallback when wireless UART7 RX wire is disconnected."""

    def __init__(self, probe_uid: str = "b6e84c58") -> None:
        self.probe_uid = probe_uid
        self._sess = None
        self._target = None
        self._mbx_addr = self._resolve_mailbox_addr()

    @staticmethod
    def _resolve_mailbox_addr() -> int:
        repo_root = Path(__file__).resolve().parents[2]
        map_path = repo_root / "MDK-ARM" / "GimbalJointDebugging" / "GimbalJointDebugging.map"
        if map_path.exists():
            txt = map_path.read_text(encoding="utf-8", errors="ignore")
            m = re.search(r"\bg_dbg_mailbox\s+(0x[0-9a-fA-F]+)\s+Data\b", txt)
            if m:
                return int(m.group(1), 16)
        return 0

    def ensure_open(self) -> bool:
        if self._target is not None and self._mbx_addr:
            return True
        if not self._mbx_addr:
            self._mbx_addr = self._resolve_mailbox_addr()
        if not self._mbx_addr:
            return False
        try:
            from pyocd.core.helpers import ConnectHelper
            from pyocd.core.session import Session
            from pyocd.probe.pydapaccess.interface.hidapi_backend import HidApiUSB

            _orig_open = HidApiUSB.open

            def _safe_open(inst):
                try:
                    _orig_open(inst)
                except RuntimeError as exc:
                    if "already open" not in str(exc).lower():
                        raise

            HidApiUSB.open = _safe_open
            opts = {
                "cmsis_dap.prefer_v1": True,
                "frequency": 1000000,
                "target_override": "stm32h723xx",
                "connect_mode": "attach",
            }
            _ = Session(None, no_config=True, options=opts)
            self._sess = ConnectHelper.session_with_chosen_probe(
                unique_id=self.probe_uid, options=opts
            )
            self._sess.open()
            self._target = self._sess.board.target
            magic = self._target.read32(self._mbx_addr)
            return magic == SWD_MAILBOX_MAGIC
        except Exception:
            self.close()
            return False

    def send_cmd(self, seq: int, cmd_id: int, payload: bytes = b"") -> bool:
        if not self.ensure_open():
            return False
        try:
            assert self._target is not None
            if cmd_id == PCMD_SET_TUNE_PARAMS and len(payload) == 76:
                self._target.write_memory_block8(self._mbx_addr + 16, list(payload))
            elif cmd_id == PCMD_RUN_MANEUVER and len(payload) == 20:
                self._target.write_memory_block8(self._mbx_addr + 92, list(payload))
            self._target.write32(self._mbx_addr + 12, int(cmd_id))
            self._target.write32(self._mbx_addr + 4, int(seq))
            t_end = time.perf_counter() + 0.12
            while time.perf_counter() < t_end:
                if self._target.read32(self._mbx_addr + 8) == int(seq):
                    return True
                time.sleep(0.004)
            return False
        except Exception:
            self.close()
            return False

    def close(self) -> None:
        if self._sess is not None:
            try:
                self._sess.close()
            except Exception:
                pass
        self._sess = None
        self._target = None


class Uart7Client:
    def __init__(self, port: str = "COM6", baud: int = 921600, timeout: float = 0.04):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self._ser: Optional[serial.Serial] = None
        self._buf = bytearray()
        self._seq = 1
        self._swd: Optional[_SwdMailboxBridge] = None
        self._prefer_swd_tx = False

    def __enter__(self) -> "Uart7Client":
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def open(self) -> None:
        if self._ser is None or not self._ser.is_open:
            self._ser = serial.Serial(
                self.port, self.baud, timeout=self.timeout, write_timeout=0.5
            )
            self._ser.reset_input_buffer()
            self._buf.clear()

    def close(self) -> None:
        if self._swd is not None:
            self._swd.close()
            self._swd = None
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    def _next_seq(self) -> int:
        s = self._seq
        self._seq = 1 if s >= 0xFFFE else (s + 1)
        return s

    def build_fixed_cmd(self, cmd_id: int, param: int = 0) -> tuple[int, int, bytes, bytes]:
        seq = self._next_seq()
        hdr = struct.pack("<HBBHI", MAGIC, CMD_VERSION_FIXED, cmd_id, seq, param)
        return seq, cmd_id, b"", hdr + struct.pack("<H", crc16_mcrf4xx(hdr))

    def build_payload_cmd(self, cmd_id: int, payload: bytes = b"") -> tuple[int, int, bytes, bytes]:
        seq = self._next_seq()
        total_size = 8 + len(payload) + 2
        hdr = struct.pack(
            "<HBBHH", MAGIC, CMD_VERSION_PAYLOAD, cmd_id, total_size, seq
        ) + payload
        return seq, cmd_id, payload, hdr + struct.pack("<H", crc16_mcrf4xx(hdr))

    def read_samples(self, duration_s: float) -> List[TelemetrySample]:
        assert self._ser is not None
        out: List[TelemetrySample] = []
        t_end = time.perf_counter() + duration_s
        while time.perf_counter() < t_end:
            chunk = self._ser.read(4096)
            now_s = time.perf_counter()
            if chunk:
                self._buf.extend(chunk)
            i = 0
            n = len(self._buf)
            while i + FRAME_SIZE_V4 <= n:
                if (
                    self._buf[i] != 0xA5
                    or self._buf[i + 1] != 0x5A
                    or self._buf[i + 2] != VERSION_V4
                ):
                    i += 1
                    continue
                sz = struct.unpack_from("<H", self._buf, i + 3)[0]
                if sz != FRAME_SIZE_V4:
                    i += 1
                    continue
                sample = parse_v4_frame(bytes(self._buf[i : i + FRAME_SIZE_V4]), now_s)
                if sample is not None:
                    out.append(sample)
                    i += FRAME_SIZE_V4
                else:
                    i += 1
            if i > 0:
                del self._buf[:i]
        return out

    def _swd_send(self, seq: int, cmd_id: int, payload: bytes) -> tuple[bool, float, Optional[TelemetrySample]]:
        t0 = time.perf_counter()
        if self._swd is None:
            self._swd = _SwdMailboxBridge()
        if not self._swd.send_cmd(seq, cmd_id, payload):
            return False, -1.0, None
        rtt_ms = (time.perf_counter() - t0) * 1000.0
        batch = self.read_samples(0.06)
        return True, rtt_ms, (batch[-1] if batch else None)

    def send_and_wait_ack(
        self, frame_tuple: tuple[int, int, bytes, bytes], timeout_s: float = 0.22, retries: int = 1
    ) -> tuple[bool, float, Optional[TelemetrySample]]:
        assert self._ser is not None
        seq, cmd_id, payload, pkt = frame_tuple
        if not self._prefer_swd_tx:
            for _ in range(retries + 1):
                t0 = time.perf_counter()
                self._ser.write(pkt)
                self._ser.flush()
                deadline = t0 + timeout_s
                while time.perf_counter() < deadline:
                    batch = self.read_samples(0.03)
                    for s in batch:
                        if s.last_rx_seq == seq:
                            return True, (time.perf_counter() - t0) * 1000.0, s
        # Automatic zero-halt SWD RAM mailbox fallback when UART7 RX wire is open
        ok, rtt, sample = self._swd_send(seq, cmd_id, payload)
        if ok:
            self._prefer_swd_tx = True
        return ok, rtt, sample

    def ping(self) -> tuple[bool, float, Optional[TelemetrySample]]:
        return self.send_and_wait_ack(self.build_fixed_cmd(CMD_PING, 0))

    def set_report_rate(self, hz: int) -> bool:
        if self._prefer_swd_tx:
            return True
        ok, _, _ = self.send_and_wait_ack(self.build_fixed_cmd(CMD_SET_RATE_HZ, int(hz)))
        return ok

    def reset_odometry(self) -> bool:
        ok, _, _ = self.send_and_wait_ack(self.build_fixed_cmd(CMD_RESET_ODOM, 0))
        return ok

    def set_tune_params(self, params: TuneParams) -> bool:
        ok, _, _ = self.send_and_wait_ack(
            self.build_payload_cmd(PCMD_SET_TUNE_PARAMS, params.pack())
        )
        return ok

    def reset_default_params(self) -> bool:
        ok, _, _ = self.send_and_wait_ack(
            self.build_payload_cmd(PCMD_RESET_DEFAULT, b"")
        )
        return ok

    def emergency_stop(self) -> bool:
        ok, _, _ = self.send_and_wait_ack(
            self.build_payload_cmd(PCMD_STOP_ABORT, b""), timeout_s=0.18, retries=1
        )
        return ok

    def execute_maneuver(
        self,
        maneuver_type: int,
        leg_ms: int = 650,
        vx_norm: float = 0.0,
        vy_norm: float = 0.0,
        wz_norm: float = 0.0,
        spintop: bool = False,
        fence_m: float = 0.90,
    ) -> List[TelemetrySample]:
        """Run a bounded autonomous ground test and collect 100 Hz telemetry until settled."""
        assert self._ser is not None
        leg_ms = max(100, min(2000, int(leg_ms)))
        payload = struct.pack(
            "<BBH4f",
            int(maneuver_type),
            1 if spintop else 0,
            leg_ms,
            float(vx_norm),
            float(vy_norm),
            float(wz_norm),
            float(fence_m),
        )
        if maneuver_type == MANEUVER_PULSE:
            total_s = 0.35 + (leg_ms / 1000.0) + 0.55
        elif maneuver_type == MANEUVER_SPINTOP_ROUNDTRIP:
            total_s = 0.35 + 0.35 + 2.0 * (leg_ms / 1000.0) + 0.65
        else:
            total_s = 0.35 + 2.0 * (leg_ms / 1000.0) + 0.35 + 0.60

        self._ser.reset_input_buffer()
        self._buf.clear()
        seq, cmd_id, pay, pkt = self.build_payload_cmd(PCMD_RUN_MANEUVER, payload)
        if self._prefer_swd_tx:
            self._swd_send(seq, cmd_id, pay)
        else:
            self._ser.write(pkt)
            self._ser.flush()
            # Verify start ACK within 150ms, else dispatch via SWD mailbox immediately
            early = self.read_samples(0.12)
            if not any(s.last_rx_seq == seq for s in early):
                ok, _, _ = self._swd_send(seq, cmd_id, pay)
                if ok:
                    self._prefer_swd_tx = True
                early = []
            samples = early + self.read_samples(max(0.1, total_s - 0.12))
            self.emergency_stop()
            return samples

        samples = self.read_samples(total_s)
        self.emergency_stop()
        return samples
