"""Verify the active chassis firmware and record read-only SWD samples."""

import argparse
from contextlib import nullcontext
import csv
import math
from pathlib import Path
import re
import struct
import sys
import time


WHEELS = (0x201, 0x202, 0x203, 0x204)
SYMBOLS = (
    "s_ready", "s_remote", "s_remote_tick", "s_can_count", "s_can_nodes",
    "s_wheels", "s_wheel_target", "dbg_chassis_stop_reason", "uwTick",
)
REMOTE = struct.Struct("<4hBBBxII")
CAN_FRAME = struct.Struct("<HB8sxII")
WHEEL_CONFIG = struct.Struct("<B3xfff")
FDCAN1_TXBC = 0x4000A0C0
SRAMCAN_BASE = 0x4000AC00


def read_symbols(map_file):
    listing = map_file.read_text(encoding="utf-8", errors="replace")
    addresses = {}
    for name in SYMBOLS:
        match = re.search(rf"^\s+{name}\s+(0x[0-9a-f]+)\s+Data\b", listing, re.M | re.I)
        if not match:
            raise ValueError(f"Missing chassis firmware symbol {name} in {map_file}")
        addresses[name] = int(match[1], 16)
    return addresses


def verify_image(target, image):
    boot = target.get_memory_map().get_boot_memory()
    segments = image.segments()
    if not boot or not segments or any(a < boot.start or b > boot.end + 1 for a, b in segments):
        raise ValueError("HEX data falls outside the target application flash")
    count = 0
    for start, end in segments:
        for address in range(start, end, 1024):
            length = min(end - address, 1024)
            expected = bytes(image.tobinarray(start=address, size=length))
            actual = bytes(target.read_memory_block8(address, length))
            if actual != expected:
                offset = next((i for i, (a, b) in enumerate(zip(actual, expected)) if a != b), len(actual))
                raise ValueError(f"Flash differs from the HEX at 0x{address + offset:08X}")
            count += length
    return count


def wheel_order(target, addresses):
    table = bytes(target.read_memory_block8(addresses["s_wheels"], WHEEL_CONFIG.size * len(WHEELS)))
    order = [0x200 + node for node, *_ in WHEEL_CONFIG.iter_unpack(table)]
    if sorted(order) != list(WHEELS):
        raise ValueError(f"Unexpected wheel mapping in the active image: {order}")
    return order


def snapshot(target, addresses, order):
    ready = target.read8(addresses["s_ready"])
    remote = REMOTE.unpack(bytes(target.read_memory_block8(addresses["s_remote"], REMOTE.size)))
    remote_tick = target.read32(addresses["s_remote_tick"])
    stop_reason = target.read8(addresses["dbg_chassis_stop_reason"])
    count = min(target.read8(addresses["s_can_count"]), 16)
    table = bytes(target.read_memory_block8(addresses["s_can_nodes"], count * CAN_FRAME.size)) if count else b""
    can = {can_id: (payload, frames, tick) for can_id, length, payload, frames, tick in CAN_FRAME.iter_unpack(table)
           if length == 8}
    target_data = bytes(target.read_memory_block8(addresses["s_wheel_target"], 4 * len(WHEELS)))
    requests = dict(zip(order, struct.unpack("<4f", target_data)))
    commands = (None,) * len(WHEELS)
    if ready & 1:
        tx = SRAMCAN_BASE + (target.read32(FDCAN1_TXBC) & 0xFFFC)
        header, _, low, high = target.read_memory_block32(tx, 4)
        if ((header >> 18) & 0x7FF) == 0x200:
            commands = struct.unpack(">4h", struct.pack("<II", low, high))
    now = target.read32(addresses["uwTick"])
    remote_age = (now - remote_tick) & 0xFFFFFFFF
    sample = {
        "board_tick_ms": now, "ready": ready, "remote_online": int(bool(remote[6]) and remote_age < 100),
        "remote_age_ms": remote_age, "switch_high": remote[4], "switch_low": remote[5],
        "ch0": remote[0], "ch1": remote[1], "ch2": remote[2], "ch3": remote[3], "stop_reason": stop_reason,
        "yaw_raw": None, "yaw_age_ms": None,
    }
    if 0x005 in can:
        payload, _, tick = can[0x005]
        sample.update(yaw_raw=int.from_bytes(payload[1:3], "big"), yaw_age_ms=(now - tick) & 0xFFFFFFFF)
    for can_id, command in zip(WHEELS, commands):
        payload, frames, tick = can.get(can_id, (None, None, None))
        encoder, rpm, current = struct.unpack_from(">Hhh", payload) if payload else (None, None, None)
        fields = {
            "target_rpm": round(requests[can_id], 2), "rpm": rpm, "encoder": encoder,
            "cmd_raw": command, "feedback_current_raw": current, "frames": frames,
            "age_ms": (now - tick) & 0xFFFFFFFF if tick is not None else None,
        }
        sample.update({f"{key}_{can_id:03x}": value for key, value in fields.items()})
    return sample


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", required=True, help="unique ID shown by pyocd list")
    parser.add_argument("--hex", required=True, type=Path, help="Keil HEX with sibling MAP file")
    parser.add_argument("--seconds", default=20.0, type=float, help="capture duration, or 0 to verify only")
    parser.add_argument("--frequency", default=1_000_000, type=int, help="SWD clock in Hz")
    parser.add_argument("--out", type=Path, help="path for a new CSV file (default: stdout)")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 0 or args.frequency <= 0:
        parser.error("duration must be finite and nonnegative, and frequency must be positive")

    from intelhex import IntelHex
    from pyocd.core.helpers import ConnectHelper

    image = IntelHex(str(args.hex))
    addresses = read_symbols(args.hex.with_suffix(".map")) if args.seconds else None
    session = ConnectHelper.session_with_chosen_probe(
        blocking=False, unique_id=args.probe, target_override="stm32h723xx",
        options={"connect_mode": "attach", "frequency": args.frequency,
                 "resume_on_disconnect": False, "cmsis_dap.prefer_v1": False},
    )
    if session is None:
        parser.error("probe unavailable; check the ID and close other probe clients")
    with session:
        target = session.target
        if target.read32(0x5C001000) & 0xFFF != 0x483:
            raise ValueError("Unexpected STM32 debug device ID")
        print(f"Flash verified: {verify_image(target, image)} HEX bytes", file=sys.stderr, flush=True)
        if not args.seconds:
            return
        order = wheel_order(target, addresses)
        output = args.out.open("x", newline="", encoding="utf-8") if args.out else nullcontext(sys.stdout)
        with output as stream:
            writer = None
            start = time.monotonic()
            print("Recording chassis feedback", file=sys.stderr, flush=True)
            while (elapsed := time.monotonic() - start) < args.seconds:
                row = {"elapsed_ms": round(elapsed * 1000), **snapshot(target, addresses, order)}
                if writer is None:
                    writer = csv.DictWriter(stream, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                stream.flush()
                time.sleep(0.005)


if __name__ == "__main__":
    main()
