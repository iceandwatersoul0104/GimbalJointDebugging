"""Host-side reference client & self-test for STM32 USB-C Radar Navigation Protocol (0x02 / 0x83).

Usage:
  python _tools/mock_radar_nav_host.py --self-test
  python _tools/mock_radar_nav_host.py --port COM7 --vx 0.25 --vy 0.0 --wz 0.0 --seconds 2.0
"""

import argparse
import math
import struct
import sys
import time
from typing import List, Tuple

SOF = 0xA5
CMD_GIMBAL_COMMAND = 0x01
CMD_CHASSIS_NAV = 0x02
CMD_SPIN_NAV = 0x03
CMD_GIMBAL_STATE_EULER = 0x81
CMD_CHASSIS_STATE = 0x83
CMD_SPIN_STATE = 0x84

NAV_FLAG_ENABLE = 1 << 0
NAV_FLAG_SPINTOP = 1 << 1
NAV_FLAG_FRAME_CHASSIS = 1 << 2

SPIN_PROTO_VERSION = 2
SPIN_CMD_ENABLE = 1 << 0
SPIN_CMD_CHASSIS_SPIN_REQ = 1 << 1
SPIN_MODE_STOP = 0
SPIN_MODE_HOLD = 1
SPIN_MODE_PATROL = 2
SPIN_MODE_TRACKING = 3
SPIN_CAPS_REQUIRED = 0x0F


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_frame(cmd_id: int, seq: int, payload: bytes) -> bytes:
    header = struct.pack("<BBBB", SOF, cmd_id & 0xFF, len(payload) & 0xFF, seq & 0xFF)
    body = header + payload
    return body + struct.pack("<H", crc16_ccitt_false(body))


def pack_chassis_nav(seq: int, vx_mps: float, vy_mps: float, wz_rads: float, flags: int) -> bytes:
    payload = struct.pack("<fffBB", float(vx_mps), float(vy_mps), float(wz_rads), flags & 0xFF, 0)
    return pack_frame(CMD_CHASSIS_NAV, seq, payload)


def pack_spin_nav(
    seq: int,
    flags: int,
    mode: int,
    ttl_ms: int,
    vx_gimbal: float,
    vy_gimbal: float,
    chassis_rate: float,
    patrol_rate: float,
    version: int = SPIN_PROTO_VERSION,
) -> bytes:
    payload = struct.pack(
        "<BBBBffff",
        version & 0xFF,
        flags & 0xFF,
        mode & 0xFF,
        ttl_ms & 0xFF,
        float(vx_gimbal),
        float(vy_gimbal),
        float(chassis_rate),
        float(patrol_rate),
    )
    return pack_frame(CMD_SPIN_NAV, seq, payload)


def pack_spin_state(
    seq: int,
    caps: int,
    mode: int,
    echo_seq: int,
    mcu_time_us: int,
    theta_rel: float,
    omega_rel: float,
    gimbal_w: float,
    chassis_w: float,
    faults: int,
    version: int = SPIN_PROTO_VERSION,
) -> bytes:
    payload = struct.pack(
        "<BBBBIffffH",
        version & 0xFF,
        caps & 0xFF,
        mode & 0xFF,
        echo_seq & 0xFF,
        mcu_time_us & 0xFFFFFFFF,
        float(theta_rel),
        float(omega_rel),
        float(gimbal_w),
        float(chassis_w),
        faults & 0xFFFF,
    )
    return pack_frame(CMD_SPIN_STATE, seq, payload)


def unpack_spin_state(payload: bytes) -> dict:
    ver, caps, mode, echo_seq, t_us, th, om, gw, cw, faults = struct.unpack("<BBBBIffffH", payload)
    return {
        "version": ver,
        "caps": caps,
        "mode": mode,
        "echo_seq": echo_seq,
        "mcu_time_us": t_us,
        "theta_rel_rad": th,
        "omega_rel_rads": om,
        "gimbal_w_rads": gw,
        "chassis_w_rads": cw,
        "faults": faults,
    }


def unpack_chassis_state(payload: bytes) -> dict:
    t_ms, vx, vy, wz, x, y, ch_yaw, g_rel, mode, flags = struct.unpack("<IfffffffBB", payload)
    return {
        "mcu_time_ms": t_ms,
        "vx_mps": vx,
        "vy_mps": vy,
        "wz_rads": wz,
        "odom_x_m": x,
        "odom_y_m": y,
        "chassis_yaw_rad": ch_yaw,
        "gimbal_rel_yaw_rad": g_rel,
        "robot_mode": mode,
        "status_flags": flags,
    }


class StreamParser:
    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes) -> List[Tuple[int, int, bytes]]:
        self._buf.extend(data)
        frames: List[Tuple[int, int, bytes]] = []
        offset = 0
        n = len(self._buf)
        while offset < n:
            if self._buf[offset] != SOF:
                offset += 1
                continue
            if n - offset < 4:
                break
            cmd_id = self._buf[offset + 1]
            plen = self._buf[offset + 2]
            seq = self._buf[offset + 3]
            if plen > 64:
                offset += 1
                continue
            flen = 4 + plen + 2
            if n - offset < flen:
                break
            body = bytes(self._buf[offset : offset + 4 + plen])
            actual_crc = struct.unpack_from("<H", self._buf, offset + 4 + plen)[0]
            if actual_crc != crc16_ccitt_false(body):
                self.crc_errors += 1
                offset += 1
                continue
            frames.append((cmd_id, seq, bytes(self._buf[offset + 4 : offset + 4 + plen])))
            offset += flen
        if offset:
            del self._buf[:offset]
        return frames


def run_self_test() -> None:
    assert crc16_ccitt_false(b"123456789") == 0x29B1, "CRC-16/CCITT-FALSE self-test failed"

    nav_frame = pack_chassis_nav(7, 0.50, -0.25, 1.20, NAV_FLAG_ENABLE | NAV_FLAG_FRAME_CHASSIS)
    assert len(nav_frame) == 20, f"Expected 20B nav frame, got {len(nav_frame)}"

    state_payload = struct.pack(
        "<IfffffffBB", 12345, 0.48, -0.24, 1.18, 1.25, -0.40, 0.15, -0.30, 5, 0x3B
    )
    state_frame = pack_frame(CMD_CHASSIS_STATE, 42, state_payload)
    assert len(state_frame) == 40, f"Expected 40B state frame, got {len(state_frame)}"

    # Test stream parser with leading garbage + split chunks + back-to-back frames
    parser = StreamParser()
    wire = b"\x00\xA5\xFF" + nav_frame + state_frame
    got = []
    for i in range(0, len(wire), 7):
        got.extend(parser.feed(wire[i : i + 7]))
    assert len(got) == 2, f"Expected 2 frames, got {len(got)}"
    assert got[0][0] == CMD_CHASSIS_NAV and got[0][1] == 7
    assert got[1][0] == CMD_CHASSIS_STATE and got[1][1] == 42
    st = unpack_chassis_state(got[1][2])
    assert st["mcu_time_ms"] == 12345 and st["robot_mode"] == 5 and st["status_flags"] == 0x3B
    assert math.isclose(st["vx_mps"], 0.48, abs_tol=1e-5)
    assert math.isclose(st["gimbal_rel_yaw_rad"], -0.30, abs_tol=1e-5)

    # Verify ALL 8 byte-exact V2 test vectors A-H from RADAR_NAV_PROTOCOL_V2.md Section 9!
    vec_a = bytes.fromhex("A5 03 14 01  02 00 00 96  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  36 21")
    vec_b = bytes.fromhex("A5 83 22 20  E8 03 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  05 39  12 9F")
    vec_c = bytes.fromhex("A5 84 1A 0F  02 0F 00 01  40 42 0F 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00  00 00  48 F9")
    vec_d = bytes.fromhex("A5 03 14 02  02 01 01 96  00 00 00 3E  00 00 00 00  00 00 00 00  00 00 00 00  CE DE")
    vec_e = bytes.fromhex("A5 03 14 03  02 01 02 96  00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 3F  1B 73")
    vec_f = bytes.fromhex("A5 03 14 2A  02 03 02 96  00 00 00 3F  00 00 80 BE  00 00 20 40  00 00 00 40  5A 45")
    vec_g = bytes.fromhex("A5 84 1A 10  02 0F 02 2A  40 42 0F 00  00 00 00 3F  00 00 C0 BF  00 00 00 40  00 00 60 40  00 00  27 58")
    vec_h = bytes.fromhex("A5 84 1A 11  02 0F 00 2A  E0 51 0F 00  00 00 00 3F  00 00 00 00  00 00 00 00  00 00 00 00  02 00  47 66")

    assert pack_spin_nav(1, 0x00, SPIN_MODE_STOP, 150, 0.0, 0.0, 0.0, 0.0) == vec_a, "Vector A mismatch"
    assert pack_frame(CMD_CHASSIS_STATE, 0x20, struct.pack("<IfffffffBB", 1000, 0, 0, 0, 0, 0, 0, 0, 5, 0x39)) == vec_b, "Vector B mismatch"
    assert pack_spin_state(0x0F, 0x0F, 0, 1, 1000000, 0, 0, 0, 0, 0) == vec_c, "Vector C mismatch"
    assert pack_spin_nav(2, 0x01, SPIN_MODE_HOLD, 150, 0.125, 0.0, 0.0, 0.0) == vec_d, "Vector D mismatch"
    assert pack_spin_nav(3, 0x01, SPIN_MODE_PATROL, 150, 0.0, 0.0, 0.0, 0.5) == vec_e, "Vector E mismatch"
    assert pack_spin_nav(42, 0x03, SPIN_MODE_PATROL, 150, 0.5, -0.25, 2.5, 2.0) == vec_f, "Vector F mismatch"
    assert pack_spin_state(0x10, 0x0F, 2, 42, 1000000, 0.5, -1.5, 2.0, 3.5, 0x0000) == vec_g, "Vector G mismatch"
    assert pack_spin_state(0x11, 0x0F, 0, 42, 1004000, 0.5, 0.0, 0.0, 0.0, 0x0002) == vec_h, "Vector H mismatch"

    # Stream-parse all 8 concatenated vectors with chunking + garbage prefix
    p2 = StreamParser()
    stream_ah = b"\x55\xA5\x99" + vec_a + vec_b + vec_c + vec_d + vec_e + vec_f + vec_g + vec_h
    parsed = []
    for i in range(0, len(stream_ah), 11):
        parsed.extend(p2.feed(stream_ah[i : i + 11]))
    assert len(parsed) == 8, f"Expected 8 V2 frames, got {len(parsed)}"
    sg = unpack_spin_state(parsed[6][2])
    assert sg["echo_seq"] == 42 and sg["mode"] == 2 and sg["faults"] == 0
    sh = unpack_spin_state(parsed[7][2])
    assert sh["mcu_time_us"] == 1004000 and sh["faults"] == 0x0002

    print("SELF_TEST_OK: CRC=0x29B1, V1(0x02/0x83) & V2 Vectors A-H (0x03/0x83/0x84) 100% verified.")


def run_live(port: str, baud: int, vx: float, vy: float, wz: float,
             spintop: bool, frame_chassis: bool, seconds: float, enable: bool) -> None:
    import serial

    flags = (
        (NAV_FLAG_ENABLE if enable else 0)
        | (NAV_FLAG_SPINTOP if spintop else 0)
        | (NAV_FLAG_FRAME_CHASSIS if frame_chassis else 0)
    )
    parser = StreamParser()
    seq = 0
    t0 = time.monotonic()
    last_print = t0
    with serial.Serial(port, baud, timeout=0.01) as ser:
        while time.monotonic() - t0 < seconds:
            ser.write(pack_chassis_nav(seq, vx, vy, wz, flags))
            seq = (seq + 1) & 0xFF
            rx = ser.read(256)
            if rx:
                for cmd_id, _s, pl in parser.feed(rx):
                    if cmd_id == CMD_CHASSIS_STATE and len(pl) == 34:
                        now = time.monotonic()
                        if now - last_print >= 0.2:
                            st = unpack_chassis_state(pl)
                            print(
                                f"t={st['mcu_time_ms']}ms mode={st['robot_mode']} flags=0x{st['status_flags']:02X} "
                                f"v=({st['vx_mps']:+.2f},{st['vy_mps']:+.2f})m/s wz={st['wz_rads']:+.2f} "
                                f"odom=({st['odom_x_m']:+.2f},{st['odom_y_m']:+.2f}) "
                                f"ch_yaw={math.degrees(st['chassis_yaw_rad']):+.1f}deg "
                                f"g_rel={math.degrees(st['gimbal_rel_yaw_rad']):+.1f}deg"
                            )
                            last_print = now
            time.sleep(0.02)
        # Always send explicit stop frame before exit
        for _ in range(3):
            ser.write(pack_chassis_nav(seq, 0.0, 0.0, 0.0, 0))
            seq = (seq + 1) & 0xFF
            time.sleep(0.01)


def main() -> None:
    ap = argparse.ArgumentParser(description="STM32 USB-C Radar Navigation Protocol Host Tool")
    ap.add_argument("--self-test", action="store_true", help="Run offline CRC/pack/unpack test")
    ap.add_argument("--port", type=str, default="", help="STM32 USB-C CDC serial port (e.g. COM7 or /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--vx", type=float, default=0.0, help="Forward velocity m/s")
    ap.add_argument("--vy", type=float, default=0.0, help="Left velocity m/s")
    ap.add_argument("--wz", type=float, default=0.0, help="CCW yaw rate rad/s")
    ap.add_argument("--spintop", action="store_true", help="Enable spintop flag")
    ap.add_argument("--chassis-frame", action="store_true", help="Use chassis base_link frame")
    ap.add_argument("--enable", action="store_true", help="Set RM_NAV_FLAG_ENABLE (otherwise sends safe stop heartbeat)")
    ap.add_argument("--seconds", type=float, default=3.0)
    args = ap.parse_args()

    if args.self_test:
        run_self_test()
        return
    if not args.port:
        ap.error("Specify --self-test or --port <PORT>")
    run_live(args.port, args.baud, args.vx, args.vy, args.wz,
             args.spintop, args.chassis_frame, args.seconds, args.enable)


if __name__ == "__main__":
    main()
