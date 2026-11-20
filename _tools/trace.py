"""Fast angle trace for measuring the sweep amplitude.

monitor.py samples every 500 ms, which aliases badly against a 1 s sine. This
one samples at 20 ms so the peak-to-peak can actually be read off the data.
"""

import struct
import subprocess
import sys
import time

from pyocd.core.helpers import ConnectHelper

NM = r'C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe'
AXF = r'E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.axf'

PERIOD = 0.02
SAMPLES = 300
NAMES = ['FRIC_L', 'FRIC_R', 'PITCH ', 'YAW   ']


def symbols():
    out = subprocess.run([NM, '--print-size', AXF], capture_output=True, text=True).stdout
    table = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[2] in 'dDbB':
            table[parts[3]] = (int(parts[0], 16), int(parts[1], 16))
    return table


def main():
    sym = symbols()
    if 's_fb' not in sym:
        raise SystemExit('s_fb not found')
    base = sym['s_fb'][0]

    session = ConnectHelper.session_with_chosen_probe(
        target_override='stm32h723xx',
        # This probe's CMSIS-DAP v2 bulk interface cannot be enumerated on this
        # Windows host (the predicate rejects the device during the libusb walk
        # even though it accepts the same handle afterwards), so use the HID v1
        # interface, which is slower but connects.
        options={'frequency': 1000000, 'cmsis_dap.prefer_v1': True})
    session.open()
    try:
        t = session.board.target
        t.resume()

        rows = []
        for _ in range(SAMPLES):
            buf = bytes(t.read_memory_block8(base, 64))
            row = []
            for i in range(4):
                o = i * 16
                ang = struct.unpack_from('<H', buf, o)[0]
                cur = struct.unpack_from('<h', buf, o + 4)[0]
                row.append((ang, cur))
            rows.append(row)
            time.sleep(PERIOD)

        print('samples=%d period=%.3fs' % (len(rows), PERIOD))
        print('name        min    max    pp   pp_deg   cur_min cur_max')
        for i in range(4):
            angs = [r[i][0] for r in rows]
            curs = [r[i][1] for r in rows]
            pp = max(angs) - min(angs)
            print('%-10s %5d  %5d  %4d  %6.1f   %6d %6d'
                  % (NAMES[i], min(angs), max(angs), pp, pp * 360.0 / 8192.0,
                     min(curs), max(curs)))
    finally:
        session.close()


if __name__ == '__main__':
    sys.exit(main())
