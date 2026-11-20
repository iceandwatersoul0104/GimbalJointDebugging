"""Dump the compiled motor descriptor table and the live feedback structs.

s_desc lives in flash, so its bytes prove which CAN node each logical motor was
actually compiled against - no guessing from source text.
"""

import struct
import subprocess

from pyocd.core.helpers import ConnectHelper

AXF = r"E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.axf"
NM = r"C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe"

TYPE = {0: "GM6020", 1: "C620", 2: "C610"}


def symbol(name):
    out = subprocess.run([NM, "--print-size", AXF],
                         capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        p = line.split()
        if len(p) >= 4 and p[3] == name:
            return int(p[0], 16)
    raise SystemExit("symbol not found: " + name)


def main():
    desc_addr = symbol("s_desc")
    fb_addr = symbol("s_fb")
    print("s_desc @ 0x%08X   s_fb @ 0x%08X" % (desc_addr, fb_addr))

    session = ConnectHelper.session_with_chosen_probe(
        target_override="stm32h723xx", options={"frequency": 1000000})
    with session:
        t = session.target
        t.resume()

        raw = bytes(t.read_memory_block8(desc_addr, 8))
        print("s_desc bytes: %s" % raw.hex(" ").upper())
        for i in range(4):
            kind, cid = raw[i * 2], raw[i * 2 + 1]
            print("  [%d] %-7s can_id=%d  -> feedback 0x%03X"
                  % (i, TYPE.get(kind, "?%d" % kind), cid,
                     (0x204 if kind == 0 else 0x200) + cid))

        fb = bytes(t.read_memory_block8(fb_addr, 64))
        print("s_fb:")
        for i in range(4):
            b = fb[i * 16:(i + 1) * 16]
            angle, speed, cur = struct.unpack("<Hhh", b[0:6])
            rx, = struct.unpack("<I", b[8:12])
            print("  [%d] angle=%5d speed=%6d cur=%6d temp=%3d online=%d rx=%d"
                  % (i, angle, speed, cur, b[6], b[7], rx))


if __name__ == "__main__":
    main()
