"""Dump CAN2 sniff table and the motor feedback structs.

Addresses are resolved from the linked .axf on every run: rebuilds move .bss
symbols around, so hard-coded addresses silently read the wrong memory.
"""

import os
import struct
import subprocess
import sys

from pyocd.core.helpers import ConnectHelper

AXF = r"E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.axf"
NM = r"C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe"

NAMES = ["FRIC_L", "FRIC_R", "PITCH ", "YAW   "]
SLOTS = 24


def symbols(*want):
    out = subprocess.run([NM, "--print-size", AXF],
                         capture_output=True, text=True, check=True).stdout
    found = {}
    for line in out.splitlines():
        p = line.split()
        if len(p) >= 4 and p[3] in want:
            found[p[3]] = (int(p[0], 16), int(p[1], 16))
    missing = [w for w in want if w not in found]
    if missing:
        raise SystemExit("symbols not found in axf: %s" % ", ".join(missing))
    return found


def main():
    s = symbols("can2_sniff_n", "can2_sniff_total", "can2_sniff_id",
                "can2_sniff_hits", "can2_sniff_last", "s_fb")

    session = ConnectHelper.session_with_chosen_probe(
        target_override="stm32h723xx", options={"frequency": 1000000})
    with session:
        t = session.target

        n = t.read32(s["can2_sniff_n"][0]) & 0xFF
        total = t.read32(s["can2_sniff_total"][0])
        ids = t.read_memory_block32(s["can2_sniff_id"][0], SLOTS)
        hits = t.read_memory_block32(s["can2_sniff_hits"][0], SLOTS)
        last = bytes(t.read_memory_block8(s["can2_sniff_last"][0], SLOTS * 8))
        fb = bytes(t.read_memory_block8(s["s_fb"][0], 64))

        print("=== CAN2 raw ===")
        print("distinct=%d total=%d" % (n, total))
        for i in range(min(n, SLOTS)):
            p = last[i * 8:(i + 1) * 8]
            a = struct.unpack(">Hhh", p[0:6])
            print("  id=0x%03X hits=%6d  raw=%s  BE: a=%d v=%d c=%d t=%d r=%d"
                  % (ids[i], hits[i], p.hex(" ").upper(),
                     a[0], a[1], a[2], p[6], p[7]))

        print("=== motor layer ===")
        for i in range(4):
            b = fb[i * 16:(i + 1) * 16]
            angle, speed, current = struct.unpack("<Hhh", b[0:6])
            rx, tick = struct.unpack("<II", b[8:16])
            print("  %s angle=%5d speed=%7d cur=%7d temp=%3d online=%d rx=%6d tick=%d"
                  % (NAMES[i], angle, speed, current, b[6], b[7], rx, tick))


if __name__ == "__main__":
    main()
