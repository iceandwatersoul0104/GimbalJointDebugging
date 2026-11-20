"""Read FDCAN2 registers and the CAN2 pin mux to explain why TX has no effect.

The core is resumed first so the snapshot reflects a running node rather than a
halted one, and every register is read twice one second apart so counters that
should be advancing can be distinguished from frozen ones.
"""

import time

from pyocd.core.helpers import ConnectHelper

FDCAN2 = 0x4000A400
GPIOB = 0x40020400

REGS = [
    ("CREL", FDCAN2 + 0x00),
    ("ECR", FDCAN2 + 0x08),
    ("PSR", FDCAN2 + 0x0C),
    ("PSR2", FDCAN2 + 0x10),
    ("CCCR", FDCAN2 + 0x44),
    ("NBTP", FDCAN2 + 0x48),
    ("TXFQS", FDCAN2 + 0xD0),
    ("TXBRP", FDCAN2 + 0xE0),
    ("TXBTO", FDCAN2 + 0xE4),
    ("TXBCF", FDCAN2 + 0xE8),
    ("TXBTIE", FDCAN2 + 0xF0),
    ("IR", FDCAN2 + 0x50),
]

LEC = {0: "none", 1: "stuff", 2: "form", 3: "ACK", 4: "bit1",
       5: "bit0", 6: "CRC", 7: "nochange"}
ACT = {0: "sync", 1: "idle", 2: "rx", 3: "tx"}


def main():
    session = ConnectHelper.session_with_chosen_probe(
        target_override="stm32h723xx", options={"frequency": 1000000})
    with session:
        t = session.target
        t.resume()

        first = {}
        for name, addr in REGS:
            first[name] = t.read32(addr)
        moder = t.read32(GPIOB + 0x00)
        afr0 = t.read32(GPIOB + 0x20)

        time.sleep(1.5)

        second = {}
        for name, addr in REGS:
            second[name] = t.read32(addr)

        print("=== FDCAN2 registers (delta over 1.5 s) ===")
        for name, _ in REGS:
            a, b = first[name], second[name]
            mark = " *" if a != b else ""
            print("  %-7s 0x%08X -> 0x%08X%s" % (name, a, b, mark))

        ecr = second["ECR"]
        psr = second["PSR"]
        cccr = second["CCCR"]
        nbtp = second["NBTP"]
        txfqs = second["TXFQS"]

        print("=== decoded ===")
        print("  TXERR=%d RXERR=%d" % ((ecr >> 16) & 0xFF, (ecr >> 8) & 0x7F))
        print("  LEC=%s ACT=%s EP=%d EW=%d BO=%d"
              % (LEC.get(psr & 0x7, "?"), ACT.get((psr >> 3) & 0x3, "?"),
                 (psr >> 5) & 1, (psr >> 6) & 1, (psr >> 7) & 1))
        print("  CCCR: INIT=%d CCE=%d TEST=%d MON=%d" )
        print("        bit0=%d bit1=%d bit2=%d bit3=%d"
              % ((cccr >> 0) & 1, (cccr >> 1) & 1, (cccr >> 7) & 1, (cccr >> 5) & 1))
        nbrp = (nbtp & 0x1FF) + 1
        ntseg1 = ((nbtp >> 8) & 0xFF) + 1
        ntseg2 = ((nbtp >> 16) & 0x7F) + 1
        nsjw = ((nbtp >> 25) & 0x7F) + 1
        total = nbrp * (1 + ntseg1 + ntseg2)
        print("  NBTP: PRESC=%d TS1=%d TS2=%d SJW=%d -> %d tq, %.3f kbps @24MHz"
              % (nbrp, ntseg1, ntseg2, nsjw, total,
                 24000000.0 / total / 1000.0))
        print("  TXFQS: TFFL=%d TFGI=%d TFQPI=%d TFQF=%d"
              % (txfqs & 0x7, (txfqs >> 8) & 0x3, (txfqs >> 16) & 0x3,
                 (txfqs >> 21) & 1))
        print("  TXBRP: 0x%X  (pending Tx buffers)" % (second["TXBRP"] & 0x7))

        print("=== GPIOB ===")
        for pin in (5, 6):
            mode = (moder >> (pin * 2)) & 0x3
            af = (afr0 >> (pin * 4)) & 0xF
            print("  PB%d MODER=%d (%s) AF=%d"
                  % (pin, mode,
                     {0: "input", 1: "output", 2: "AF", 3: "analog"}[mode], af))


if __name__ == "__main__":
    main()
