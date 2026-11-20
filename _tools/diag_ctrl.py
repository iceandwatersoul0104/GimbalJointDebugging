"""Dump the control loop's runtime state: task handle, arm flag, latched zero
and both PID state blocks. Symbols are resolved from the .axf so nothing here
depends on hard-coded addresses."""

import struct
import subprocess

from pyocd.core.helpers import ConnectHelper

NM = r'C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe'
AXF = r'E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.axf'

WANT = ['ctrlTaskHandle', 'canRxTaskHandle', 's_armed', 's_zero_pitch',
        's_zero_yaw', 's_t0', 's_pid_pitch', 's_pid_yaw',
        'dbg_ctrl_loops', 'dbg_ctrl_rx_pitch', 'dbg_ctrl_rx_yaw', 'dbg_ctrl_stage']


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
    missing = [w for w in WANT if w not in sym]
    if missing:
        raise SystemExit('symbols not found: ' + ', '.join(missing))

    session = ConnectHelper.session_with_chosen_probe(
        target_override='stm32h723xx', options={'frequency': 1000000})
    session.open()
    try:
        target = session.board.target
        target.resume()  # a halted core freezes every counter below

        def raw(name, size=None):
            addr, sym_size = sym[name]
            return target.read_memory_block8(addr, size if size else sym_size)

        print('ctrlTaskHandle = 0x%08X' % struct.unpack('<I', bytes(raw('ctrlTaskHandle')))[0])
        print('canRxTaskHandle= 0x%08X' % struct.unpack('<I', bytes(raw('canRxTaskHandle')))[0])
        print('s_armed        = %d' % raw('s_armed')[0])
        print('s_zero_pitch   = %d' % struct.unpack('<H', bytes(raw('s_zero_pitch')))[0])
        print('s_zero_yaw     = %d' % struct.unpack('<H', bytes(raw('s_zero_yaw')))[0])
        print('s_t0           = %d' % struct.unpack('<I', bytes(raw('s_t0')))[0])
        print('dbg_stage      = %d   (0=init 2=main loop 3=armed)' % raw('dbg_ctrl_stage')[0])
        print('dbg_loops      = %d' % struct.unpack('<I', bytes(raw('dbg_ctrl_loops')))[0])
        print('dbg_rx_pitch   = %d' % struct.unpack('<I', bytes(raw('dbg_ctrl_rx_pitch')))[0])
        print('dbg_rx_yaw     = %d' % struct.unpack('<I', bytes(raw('dbg_ctrl_rx_yaw')))[0])

        for name in ('s_pid_pitch', 's_pid_yaw'):
            kp, ki, kd, olim, ilim, integ, perr, dstate, seeded = struct.unpack(
                '<8fB', bytes(raw(name)[:33]))
            print('%-11s kp=%g ki=%g kd=%g olim=%g integ=%g prev=%g d=%g seeded=%d'
                  % (name, kp, ki, kd, olim, integ, perr, dstate, seeded))
    finally:
        session.close()


if __name__ == '__main__':
    main()
