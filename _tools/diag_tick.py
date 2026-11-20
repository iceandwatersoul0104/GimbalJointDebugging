"""Check whether the FreeRTOS tick and the HAL timebase are actually advancing.

If xTickCount is frozen, every osDelay() in the system parks forever, which
explains a control task that never arms even though CAN frames keep arriving.
"""

import struct
import subprocess
import time

from pyocd.core.helpers import ConnectHelper

NM = r'C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe'
AXF = r'E:\RM\GimbalJointDebugging\MDK-ARM\GimbalJointDebugging\GimbalJointDebugging.axf'

SYST_CSR = 0xE000E010
SYST_RVR = 0xE000E014
SYST_CVR = 0xE000E018
TIM6_CR1 = 0x40001000
TIM6_CNT = 0x40001024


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
    print('xTickCount present:', 'xTickCount' in sym, '| uwTick present:', 'uwTick' in sym)

    session = ConnectHelper.session_with_chosen_probe(
        target_override='stm32h723xx', options={'frequency': 1000000})
    session.open()
    try:
        t = session.board.target
        t.resume()

        def u32(addr):
            return struct.unpack('<I', bytes(t.read_memory_block8(addr, 4)))[0]

        tick_addr = sym['xTickCount'][0] if 'xTickCount' in sym else None
        uw_addr = sym['uwTick'][0] if 'uwTick' in sym else None

        print('SysTick CSR=0x%08X RVR=0x%08X CVR=0x%08X'
              % (u32(SYST_CSR), u32(SYST_RVR), u32(SYST_CVR)))

        for n in range(4):
            row = ['t=%d' % n]
            if tick_addr:
                row.append('xTickCount=%d' % u32(tick_addr))
            if uw_addr:
                row.append('uwTick=%d' % u32(uw_addr))
            row.append('SYST_CVR=%d' % u32(SYST_CVR))
            row.append('TIM6_CNT=%d' % u32(TIM6_CNT))
            print('  '.join(row))
            time.sleep(0.4)

        print('TIM6 CR1=0x%08X (bit0 CEN should be 1)' % u32(TIM6_CR1))
    finally:
        session.close()


if __name__ == '__main__':
    main()
