import sys, traceback
from pyocd.core.helpers import ConnectHelper

def main():
    freq = int(sys.argv[1]) if len(sys.argv) > 1 else 1000000
    try:
        session = ConnectHelper.session_with_chosen_probe(
            target_override="stm32h723xx",
            options={"frequency": freq},
        )
        if session is None:
            print("NO SESSION")
            return
        with session:
            t = session.target
            print("part_number :", t.part_number)
            print("svd_device  :", getattr(t, "svd_device", None))
            try:
                fl = t.memory_map.get_regions_of_type("flash")
                print("flash regions:", [(hex(r.start), hex(r.length)) for r in fl])
            except Exception as e:
                print("flash regions ERR:", e)
            t.reset_and_halt()
            print("pc          :", hex(t.read_core_register("pc")))
            print("sp          :", hex(t.read_core_register("sp")))
            print("CPUID       :", hex(t.read32(0xE000ED00)))
            t.resume()
    except Exception:
        traceback.print_exc()

main()
