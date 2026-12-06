"""Interactive mock vision host for STM32_PROTOCOL_SPEC.md over USB-C CDC.

Usage:
    python _tools/mock_vision_host.py              # auto-detect STM32 CDC COM port
    python _tools/mock_vision_host.py --port COM5  # specify COM port manually

Commands in prompt:
    <yaw_deg> <pitch_deg>     Send absolute world target (deg), e.g. "10 20" or "10, -15"
                              (ROS REP 103: +yaw = left, +pitch = down, -pitch = up)
    r <dyaw_deg> <dpitch_deg> Send target relative to current MCU reported angle
    s                         Print current MCU 0x81 telemetry & RX rate
    stop                      Send tracking=0 idle heartbeat (100 Hz)
    q                         Quit safely (sends tracking=0 before closing)
"""
import argparse
import math
import re
import struct
import sys
import threading
import time

import serial
from serial.tools import list_ports

SOF = 0xA5
CMD_GIMBAL_COMMAND = 0x01
CMD_GIMBAL_STATE_EULER = 0x81
MAX_PAYLOAD = 64

CMD_FMT = "<ffBBf"        # 14 bytes: yaw, pitch, fire, tracking, distance
STATE_FMT = "<IffffBBB"   # 23 bytes: mcu_time_ms, yaw, pitch, roll, bullet_speed, enemy_color, mode, fire_allowed


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_frame(cmd_id: int, seq: int, payload: bytes) -> bytes:
    header = bytes([SOF, cmd_id, len(payload), seq & 0xFF])
    body = header + payload
    crc = crc16_ccitt_false(body)
    return body + struct.pack("<H", crc)


def detect_stm32_port() -> str:
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid == 0x0483 and p.pid == 0x5740:
            return p.device
    desc_list = ", ".join(f"{p.device} ({p.description})" for p in ports) or "none"
    raise RuntimeError(f"STM32 USB CDC (VID_0483&PID_5740) not found. Available ports: {desc_list}")


class MockVisionHost:
    def __init__(self, port: str, baud: int = 921600, tx_hz: float = 100.0):
        self.port_name = port
        self.baud = baud
        self.tx_period = 1.0 / tx_hz
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.02, write_timeout=0.1)

        self.lock = threading.Lock()
        self.running = True
        self.tx_seq = 0
        self.tx_cnt = 0

        # Command state (radians)
        self.cmd_yaw_rad = 0.0
        self.cmd_pitch_rad = 0.0
        self.cmd_tracking = 0
        self.cmd_fire = 0
        self.cmd_distance = 2.0

        # Latest MCU 0x81 state
        self.rx_valid = 0
        self.rx_crc_err = 0
        self.rx_hz = 0.0
        self.mcu_time_ms = 0
        self.mcu_yaw_rad = 0.0
        self.mcu_pitch_rad = 0.0
        self.mcu_roll_rad = 0.0
        self.mcu_enemy_color = 0
        self.mcu_mode = 0
        self.mcu_fire_allowed = 0
        self.last_rx_wall = 0.0

        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.tx_thread = threading.Thread(target=self._tx_loop, daemon=True)

    def start(self):
        self.rx_thread.start()
        self.tx_thread.start()

    def stop(self):
        with self.lock:
            self.cmd_tracking = 0
            self.cmd_fire = 0
        time.sleep(0.05)
        self.running = False
        self.rx_thread.join(timeout=0.5)
        self.tx_thread.join(timeout=0.5)
        self.ser.close()

    def set_target_deg(self, yaw_deg: float, pitch_deg: float, tracking: int = 1):
        with self.lock:
            self.cmd_yaw_rad = math.radians(yaw_deg)
            self.cmd_pitch_rad = math.radians(pitch_deg)
            self.cmd_tracking = 1 if tracking else 0

    def set_idle(self):
        with self.lock:
            self.cmd_tracking = 0
            self.cmd_fire = 0

    def _tx_loop(self):
        next_t = time.monotonic()
        while self.running:
            with self.lock:
                payload = struct.pack(
                    CMD_FMT,
                    self.cmd_yaw_rad,
                    self.cmd_pitch_rad,
                    self.cmd_fire,
                    self.cmd_tracking,
                    self.cmd_distance,
                )
                frame = pack_frame(CMD_GIMBAL_COMMAND, self.tx_seq, payload)
                self.tx_seq = (self.tx_seq + 1) & 0xFF
            try:
                self.ser.write(frame)
                with self.lock:
                    self.tx_cnt += 1
            except serial.SerialException:
                pass
            next_t += self.tx_period
            sleep_s = next_t - time.monotonic()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_t = time.monotonic()

    def _rx_loop(self):
        buf = bytearray()
        rate_t0 = time.monotonic()
        rate_cnt = 0

        while self.running:
            try:
                chunk = self.ser.read(256)
            except serial.SerialException:
                time.sleep(0.02)
                continue
            if not chunk:
                continue
            buf.extend(chunk)

            offset = 0
            n = len(buf)
            while offset < n:
                if buf[offset] != SOF:
                    offset += 1
                    continue
                if n - offset < 4:
                    break
                cmd_id = buf[offset + 1]
                plen = buf[offset + 2]
                if plen > MAX_PAYLOAD:
                    offset += 1
                    continue
                flen = 4 + plen + 2
                if n - offset < flen:
                    break

                expect = crc16_ccitt_false(buf[offset : offset + 4 + plen])
                actual = buf[offset + 4 + plen] | (buf[offset + 4 + plen + 1] << 8)
                if actual != expect:
                    with self.lock:
                        self.rx_crc_err += 1
                    offset += 1
                    continue

                if cmd_id == CMD_GIMBAL_STATE_EULER and plen == struct.calcsize(STATE_FMT):
                    fields = struct.unpack(STATE_FMT, buf[offset + 4 : offset + 4 + plen])
                    now = time.monotonic()
                    rate_cnt += 1
                    dt = now - rate_t0
                    with self.lock:
                        self.mcu_time_ms = fields[0]
                        self.mcu_yaw_rad = fields[1]
                        self.mcu_pitch_rad = fields[2]
                        self.mcu_roll_rad = fields[3]
                        self.mcu_enemy_color = fields[5]
                        self.mcu_mode = fields[6]
                        self.mcu_fire_allowed = fields[7]
                        self.rx_valid += 1
                        self.last_rx_wall = now
                        if dt >= 0.5:
                            self.rx_hz = rate_cnt / dt
                            rate_cnt = 0
                            rate_t0 = now
                offset += flen

            if offset > 0:
                del buf[:offset]

    def format_status(self) -> str:
        with self.lock:
            age_ms = (time.monotonic() - self.last_rx_wall) * 1000.0 if self.last_rx_wall > 0 else -1.0
            return (
                f"[MCU 0x81] rx={self.rx_valid} ({self.rx_hz:.1f} Hz) crc_err={self.rx_crc_err} "
                f"age={age_ms:.0f}ms | "
                f"yaw={math.degrees(self.mcu_yaw_rad):+6.2f} deg ({self.mcu_yaw_rad:+.3f} rad), "
                f"pitch={math.degrees(self.mcu_pitch_rad):+6.2f} deg ({self.mcu_pitch_rad:+.3f} rad), "
                f"roll={math.degrees(self.mcu_roll_rad):+5.2f} deg\n"
                f"[HOST 0x01] tx={self.tx_cnt} tracking={self.cmd_tracking} | "
                f"target yaw={math.degrees(self.cmd_yaw_rad):+6.2f} deg, "
                f"pitch={math.degrees(self.cmd_pitch_rad):+6.2f} deg"
            )


def main():
    assert crc16_ccitt_false(b"123456789") == 0x29B1, "CRC-16 self-test failed"

    ap = argparse.ArgumentParser(description="Interactive mock vision host (STM32_PROTOCOL_SPEC)")
    ap.add_argument("--port", default="", help="Serial port (auto-detects STM32 CDC if omitted)")
    ap.add_argument("--baud", type=int, default=921600)
    args = ap.parse_args()

    port = args.port or detect_stm32_port()
    print(f"Connecting to {port} @ {args.baud} bps (CRC-16 self-test 0x29B1 OK)...")
    host = MockVisionHost(port, baud=args.baud)
    host.start()

    time.sleep(0.6)
    print(host.format_status())
    print("\n输入格式 (单位: 度 deg, ROS REP 103: yaw左正右负, pitch低头正/抬头负):")
    print("  10, -15        -> 发送绝对目标 yaw=+10°, pitch=-15° (tracking=1)")
    print("  r 10 -15       -> 相对当前角偏移 +10°, -15° (tracking=1)")
    print("  s              -> 查看当前下位机 0x81 实时姿态与收发统计")
    print("  stop           -> 切回 tracking=0 安全心跳")
    print("  q              -> 安全退出\n")

    try:
        while True:
            line = input("vision> ").strip()
            if not line:
                print(host.format_status())
                continue
            low = line.lower()
            if low in ("q", "quit", "exit"):
                break
            if low in ("s", "status"):
                print(host.format_status())
                continue
            if low in ("stop", "idle", "0"):
                host.set_idle()
                print("-> tracking=0 (安全心跳，云台请求停止输出)")
                continue

            relative = False
            text = line
            if low.startswith("r "):
                relative = True
                text = line[2:].strip()

            nums = [x for x in re.split(r"[\s,，()（）]+", text) if x]
            if len(nums) != 2:
                print("格式错误，请输入两个数，例如: 10, -15 或 r 10 -15")
                continue
            try:
                y_deg = float(nums[0])
                p_deg = float(nums[1])
            except ValueError:
                print("数值解析失败，请输入数字，例如: 10, -15")
                continue

            if relative:
                with host.lock:
                    base_y = math.degrees(host.mcu_yaw_rad)
                    base_p = math.degrees(host.mcu_pitch_rad)
                y_deg += base_y
                p_deg += base_p

            host.set_target_deg(y_deg, p_deg, tracking=1)
            print(f"-> 已发送 0x01: tracking=1, target yaw={y_deg:+.2f} deg, pitch={p_deg:+.2f} deg")
            time.sleep(0.15)
            print(host.format_status())
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        host.stop()
        print("已发送 tracking=0 并关闭串口。")


if __name__ == "__main__":
    main()
