#!/usr/bin/env python
"""Dump the 0x1FF slot-scan result that MotorIdTestTask leaves in RAM.

Symbol addresses are resolved from the freshly linked .axf on every run, so a
rebuild that shifts the layout cannot silently make this script read garbage.
"""
import subprocess
import sys
from pathlib import Path

from pyocd.core.helpers import ConnectHelper

ROOT = Path(__file__).resolve().parents[1]
AXF = ROOT / "MDK-ARM" / "GimbalJointDebugging" / "GimbalJointDebugging.axf"
NM = r"C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe"

SLOTS = 4
MOTORS = 4
NAMES = ["FRIC_L", "FRIC_R", "PITCH ", "YAW   "]


def symbols(*want):
    """Return {name: (addr, size)} from the axf symbol table."""
    if not AXF.is_file():
        raise SystemExit("axf not found: %s" % AXF)
    out = subprocess.run(
        [NM, "--print-size", str(AXF)],
        capture_output=True, text=True, check=True,
    ).stdout
    found = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) != 4:
            continue
        addr, size, _typ, name = parts
        if name in want:
            found[name] = (int(addr, 16), int(size, 16))
    missing = [n for n in want if n not in found]
    if missing:
        raise SystemExit("symbol(s) missing: %s" % ", ".join(missing))
    return found


def i16(buf, idx):
    v = buf[idx] | (buf[idx + 1] << 8)
    return v - 0x10000 if v & 0x8000 else v


def main():
    sym = symbols("can2_slot_peak", "can2_slot_delta", "can2_slot_done")
    peak_addr, peak_size = sym["can2_slot_peak"]
    delta_addr, delta_size = sym["can2_slot_delta"]
    done_addr, _ = sym["can2_slot_done"]

    need = SLOTS * MOTORS * 2
    if peak_size < need or delta_size < need:
        raise SystemExit("array too small: peak=%d delta=%d need=%d"
                         % (peak_size, delta_size, need))

    session = ConnectHelper.session_with_chosen_probe(
        target_override="stm32h723xx",
        options={"frequency": 1000000},
    )
    with session:
        target = session.board.target
        target.resume()
        done = target.read_memory_block8(done_addr, 1)[0]
        peak = list(target.read_memory_block8(peak_addr, need))
        delta = list(target.read_memory_block8(delta_addr, need))

    print("can2_slot_done = %d %s" % (done, "(scan finished)" if done else "(still scanning)"))
    print()

    header = "slot | " + " | ".join("%-14s" % n for n in NAMES)
    print(header)
    print("-" * len(header))
    for slot in range(SLOTS):
        cells = []
        for m in range(MOTORS):
            p = i16(peak, (slot * MOTORS + m) * 2)
            d = i16(delta, (slot * MOTORS + m) * 2)
            cells.append("%5d/%+6d" % (p, d))
        print(" %2d  | %s" % (slot, " | ".join("%-14s" % c for c in cells)))
    print()
    print("cells are  peak|current_raw / net angle counts")
    print("a slot that drives a motor shows a clearly larger |delta| on that motor's column")
    return 0


if __name__ == "__main__":
    sys.exit(main())
