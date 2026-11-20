import struct
from pyocd.core.helpers import ConnectHelper

S_FB = 0x24000208          # motor_feedback_t s_fb[4], 16 bytes each
NAMES = ["FRIC_L(C620 id1/0x201)", "FRIC_R(C620 id2/0x202)",
         "PITCH (GM6020 id2/0x206)", "YAW   (GM6020 id1/0x205)"]

session = ConnectHelper.session_with_chosen_probe(
    target_override="stm32h723xx", options={"frequency": 1000000})
with session:
    t = session.target
    raw = bytes(t.read_memory_block8(S_FB, 64))
    print("=== raw s_fb ===")
    print(raw.hex())

    print("=== decoded ===")
    for i in range(4):
        b = raw[i * 16:(i + 1) * 16]
        angle, speed, current = struct.unpack("<Hhh", b[0:6])
        temp = b[6]
        online = b[7]
        rx, last_tick = struct.unpack("<II", b[8:16])
        print("%-28s angle=%5d speed=%7d cur=%7d temp=%3d online=%d rx=%8d tick=%d"
              % (NAMES[i], angle, speed, current, temp, online, rx, last_tick))
