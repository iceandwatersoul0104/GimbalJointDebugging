"""Read live dbg_vision telemetry from STM32H723 RAM over SWD (attach mode)."""
import argparse
import re
import struct
from pathlib import Path
from pyocd.core.helpers import ConnectHelper

STRUCT_FMT = "<7I6B2H2x5fhH"
FIELDS = [
    "crc_self_test_ok",
    "rx_bytes",
    "rx_valid_cnt",
    "rx_crc_err_cnt",
    "tx_ok_cnt",
    "tx_busy_cnt",
    "tx_fail_cnt",
    "rx_online",
    "rx_tracking",
    "imu_online",
    "pitch_online",
    "yaw_online",
    "track_active",
    "pitch_enc_raw",
    "yaw_enc_raw",
    "state_yaw_rad",
    "state_pitch_rad",
    "state_roll_rad",
    "cmd_yaw_rad",
    "cmd_pitch_rad",
    "pitch_cmd_out",
    "yaw_target_raw",
]


def find_symbol(map_path: Path, name: str):
    text = map_path.read_text(encoding="utf-8", errors="ignore")
    pat = re.compile(rf"^\s*{re.escape(name)}\s+(0x[0-9a-fA-F]+)\s+Data\s+(\d+)", re.M)
    m = pat.search(text)
    if not m:
        raise RuntimeError(f"Symbol {name} not found in {map_path}")
    return int(m.group(1), 16), int(m.group(2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--probe", default="b6e84c58")
    ap.add_argument(
        "--map",
        default="MDK-ARM/GimbalJointDebugging/GimbalJointDebugging.map",
    )
    ap.add_argument("--freq", type=int, default=1000000)
    args = ap.parse_args()

    addr, size = find_symbol(Path(args.map), "dbg_vision")
    print(f"dbg_vision @ 0x{addr:08x} ({size} bytes)")

    with ConnectHelper.session_with_chosen_probe(
        unique_id=args.probe,
        target_override="stm32h723xx",
        frequency=args.freq,
        connect_mode="attach",
    ) as sess:
        raw = bytes(sess.target.read_memory_block8(addr, size))

    vals = struct.unpack(STRUCT_FMT, raw[: struct.calcsize(STRUCT_FMT)])
    for k, v in zip(FIELDS, vals):
        if isinstance(v, float):
            print(f"  {k:18s} = {v:.4f}")
        else:
            print(f"  {k:18s} = {v}")


if __name__ == "__main__":
    main()
