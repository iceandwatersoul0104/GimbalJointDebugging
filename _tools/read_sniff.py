import sys
from pyocd.core.helpers import ConnectHelper

ADDR_N     = 0x24000008
ADDR_TOTAL = 0x24000010
ADDR_ID    = 0x24000148
ADDR_HITS  = 0x240001A8
SLOTS      = 24

session = ConnectHelper.session_with_chosen_probe(
    target_override="stm32h723xx", options={"frequency": 1000000})
with session:
    t = session.target
    n     = t.read32(ADDR_N) & 0xFF
    total = t.read32(ADDR_TOTAL)
    ids   = t.read_memory_block32(ADDR_ID, SLOTS)
    hits  = t.read_memory_block32(ADDR_HITS, SLOTS)

    print("=== CAN2 sniff ===")
    print("distinct ids : %d" % n)
    print("total frames : %d" % total)
    for i in range(min(n, SLOTS)):
        print("  [%2d] id=0x%03X  hits=%d" % (i, ids[i], hits[i]))
    if n == 0:
        print("  (no frames captured - motors may be powered off)")
