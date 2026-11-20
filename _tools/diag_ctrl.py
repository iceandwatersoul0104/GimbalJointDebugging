"""Read control state and PID terms using symbols from the matching AXF."""

import struct
import subprocess

from pyocd.core.helpers import ConnectHelper

NM = r'C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe'
AXF = r'E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.axf'

WANT = ('ctrlTaskHandle', 'canRxTaskHandle', 'dbg_ctrl_stage', 'dbg_ctrl_loops',
        'dbg_ctrl_rx_pitch', 'dbg_ctrl_rx_yaw')


def symbols():
    out = subprocess.run([NM, '--print-size', AXF], capture_output=True,
                         text=True, check=True).stdout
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
        blocking=False, target_override='stm32h723xx',
        options={'frequency': 500000, 'connect_mode': 'attach',
                 'cmsis_dap.prefer_v1': True, 'resume_on_disconnect': False})
    if session is None:
        raise SystemExit('DAP probe not found')

    with session:
        target = session.board.target

        def raw(name):
            addr, sym_size = sym[name]
            return bytes(target.read_memory_block8(addr, sym_size))

        for name in ('ctrlTaskHandle', 'canRxTaskHandle'):
            print('%-17s = 0x%08X' % (name, int.from_bytes(raw(name), 'little')))
        print('dbg_ctrl_stage    = %d (0=init 2=waiting 3=active 4=fault 5=done)'
              % raw('dbg_ctrl_stage')[0])
        for name in ('dbg_ctrl_loops', 'dbg_ctrl_rx_pitch', 'dbg_ctrl_rx_yaw',
                     's_armed', 's_zero', 's_zero_pitch', 's_zero_yaw', 's_t0'):
            if name in sym:
                print('%-17s = %d' % (name, int.from_bytes(raw(name), 'little')))

        for name in ('s_pid', 's_pid_pitch', 's_pid_yaw'):
            if name not in sym:
                continue
            data = raw(name)
            if len(data) == 32:
                kp, ki, kd, olim, ilim, integ, rate, output = struct.unpack('<8f', data)
                print('%s kp=%g ki=%g kd=%g limit=%g i_limit=%g i=%g rate=%g output=%g'
                      % (name, kp, ki, kd, olim, ilim, integ, rate, output))
            elif len(data) == 36:
                kp, ki, kd, olim, ilim, integ, prev, d = struct.unpack('<8f', data[:32])
                print('%s kp=%g ki=%g kd=%g limit=%g i_limit=%g i=%g prev=%g d=%g'
                      % (name, kp, ki, kd, olim, ilim, integ, prev, d))
            else:
                print('%s has an unknown size (%d bytes)' % (name, len(data)))


if __name__ == '__main__':
    main()
