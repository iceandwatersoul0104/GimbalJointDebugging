"""Watch the four encoder angles over time without halting the target.

A halted core freezes the values, so the session is resumed first and the
memory is read non-intrusively through the AHB-AP while the firmware keeps
running.
"""

import struct
import subprocess
import sys
import time

from pyocd.core.helpers import ConnectHelper

AXF = r"E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.axf"
NM = r"C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe"
PERIOD = 0.5
SAMPLES = 30


def sym(name):
    out = subprocess.run([NM, "--print-size", AXF],
                         capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        p = line.split()
        if len(p) >= 4 and p[3] == name:
            return int(p[0], 16)
    raise SystemExit("symbol not found: " + name)


def main():
    addr = sym("s_fb")

    session = ConnectHelper.session_with_chosen_probe(
        target_override="stm32h723xx", options={"frequency": 1000000})
    with session:
        t = session.target
        t.resume()

        print(" t(s)  FRIC_L FRIC_R  PITCH   YAW")
        for i in range(SAMPLES):
            b = bytes(t.read_memory_block8(addr, 64))
            a = [struct.unpack("<H", b[j * 16:j * 16 + 2])[0] for j in range(4)]
            c = [struct.unpack("<h", b[j * 16 + 4:j * 16 + 6])[0] for j in range(4)]
            print("%5.1f  %6d %6d %6d %6d   cur=%d,%d,%d,%d"
                  % (i * PERIOD, a[0], a[1], a[2], a[3], c[0], c[1], c[2], c[3]))
            sys.stdout.flush()
            time.sleep(PERIOD)


if __name__ == "__main__":
    main()
