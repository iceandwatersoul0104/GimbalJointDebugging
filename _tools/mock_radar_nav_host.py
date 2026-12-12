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
CMD_GIMBAL_STATE_EULER = 0x81
CMD_CHASSIS_STATE = 0x83

NAV_FLAG_ENABLE = 1 << 0
NAV_FLAG_SPINTOP = 1 << 1
NAV_FLAG_FRAME_CHASSIS = 1 << 2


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
    print("SELF_TEST_OK: CRC=0x29B1, 0x02(20B) & 0x83(40B) pack/unpack/stream-resync verified.")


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
