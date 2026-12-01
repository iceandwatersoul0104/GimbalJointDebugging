"""Build, verify, and measure the temporary CAN1 PI test firmware."""

from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / '.agents/skills/stm32-chassis-bringup/scripts'))
import board_trace as trace

FLASH_BASE = 0x08000000
SECTOR_SIZE = 0x20000
DBG_FREEZE = 0x5C001054
IWDG_FREEZE = 1 << 18
SAMPLE = struct.Struct('<I12h')
SAMPLE_COUNT = 251


def build_firmware(uv4, output):
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    log = output / 'build.log'
    with TemporaryDirectory(prefix='chassis-pi-build-') as directory:
        checkout = Path(directory)
        for name in ('Core', 'Drivers', 'Middlewares', 'USB_DEVICE'):
            shutil.copytree(ROOT / name, checkout / name)
        project = Path('MDK-ARM/GimbalJointDebugging.uvprojx')
        (checkout / project.parent).mkdir()
        shutil.copy2(ROOT / project, checkout / project)
        shutil.copy2(ROOT / 'MDK-ARM/startup_stm32h723xx.s', checkout / 'MDK-ARM/startup_stm32h723xx.s')
        shutil.copytree(ROOT / 'MDK-ARM/RTE', checkout / 'MDK-ARM/RTE')
        header = checkout / 'Core/Inc/chassis_config.h'
        source = header.read_text(encoding='utf-8')
        enabled, count = re.subn(r'^(#define CHASSIS_PI_TUNING_ENABLE )0U$', r'\g<1>1U', source, flags=re.M)
        if count != 1:
            raise ValueError('Expected a disabled test flag in the normal firmware')
        header.write_text(enabled, encoding='utf-8')
        subprocess.run([str(uv4), '-b', str(checkout / project), '-j0', '-o', str(log)],
                       cwd=checkout, timeout=360, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        build_log = log.read_text(encoding='utf-8', errors='replace')
        if '0 Error(s), 0 Warning(s)' not in build_log:
            raise RuntimeError(f'Keil did not produce a clean build, see {log}')
        image = output / 'GimbalJointDebugging.hex'
        binary = checkout / 'MDK-ARM/GimbalJointDebugging/GimbalJointDebugging.hex'
        shutil.copy2(binary, image)
        shutil.copy2(binary.with_suffix('.map'), image.with_suffix('.map'))
        tune_symbol(image, 'dbg_pi_tune')
        tune_symbol(image, 'dbg_pi_tune_samples')
        return image


def tune_symbol(image, name):
    listing = image.with_suffix('.map').read_text(encoding='utf-8', errors='replace')
    match = re.search(rf'^\s+{name}\s+(0x[0-9a-f]+)\s+Data\b', listing, re.M | re.I)
    if not match:
        raise ValueError(f'Tuning symbol {name} absent from {image.with_suffix(".map")}')
    return int(match[1], 16)


def connect(probe, frequency):
    from pyocd.core.helpers import ConnectHelper

    session = ConnectHelper.session_with_chosen_probe(
        blocking=False, unique_id=probe, target_override='stm32h723xx',
        options={'connect_mode': 'attach', 'frequency': frequency, 'resume_on_disconnect': False,
                 'cmsis_dap.prefer_v1': False, 'vector_catch': 'none'},
    )
    if session is None:
        raise RuntimeError('CMSIS-DAP probe is unavailable')
    return session


def sector_image(target):
    words = []
    for address in range(FLASH_BASE, FLASH_BASE + SECTOR_SIZE, 4096):
        words.extend(target.read_memory_block32(address, 1024))
    return struct.pack(f'<{len(words)}I', *words)


def safe_to_flash(target, installed):
    addresses = trace.read_symbols(installed.with_suffix('.map'))
    state = trace.snapshot(target, addresses, trace.wheel_order(target, addresses))
    if (state['ready'] != 3 or state['remote_online'] != 1 or state['switch_high'] not in (1, 2)
            or any(abs(state[f'ch{i}']) > 25 for i in (0, 2, 3))
            or any(state[f'{key}_{wheel:03x}'] != 0 for wheel in trace.WHEELS for key in ('rpm', 'cmd_raw'))):
        raise RuntimeError('Flash requires live HL/OFF, centered sticks, four zero speeds and zero commands')


def flash(probe, frequency, installed, replacement, backup=None, exact_sector=None):
    from intelhex import IntelHex
    from pyocd.flash.file_programmer import FileProgrammer
    from pyocd.flash.loader import FlashLoader

    image = IntelHex(str(replacement))
    if not image.segments() or any(begin < FLASH_BASE or end > FLASH_BASE + SECTOR_SIZE
                                   for begin, end in image.segments()):
        raise ValueError('Replacement image must fit the existing 128 KiB application sector')
    with connect(probe, frequency) as session:
        target = session.target
        boot = target.get_memory_map().get_boot_memory()
        if target.read32(0x5C001000) & 0xFFF != 0x483 or boot.sector_size != SECTOR_SIZE:
            raise RuntimeError('Unexpected STM32 target or flash sector geometry')
        trace.verify_image(target, IntelHex(str(installed)))
        safe_to_flash(target, installed)
        freeze = target.read32(DBG_FREEZE)
        try:
            target.write32(DBG_FREEZE, freeze | IWDG_FREEZE)
            if not target.read32(DBG_FREEZE) & IWDG_FREEZE:
                raise RuntimeError('Cannot freeze IWDG while the debugger halts the core')
            target.halt()
            original = sector_image(target)
            if backup is not None:
                with backup.open('xb') as stream:
                    stream.write(original)
            if exact_sector is None:
                expected = bytearray(original)
                for begin, end in image.segments():
                    expected[begin-FLASH_BASE:end-FLASH_BASE] = image.tobinarray(start=begin, end=end-1).tobytes()
            else:
                expected = exact_sector.read_bytes()
                if len(expected) != SECTOR_SIZE:
                    raise ValueError('Invalid application sector backup size')
            target.reset_and_halt()
            try:
                if exact_sector is None:
                    FileProgrammer(session, chip_erase='sector', trust_crc=False, keep_unwritten=True).program(str(replacement))
                else:
                    program_sector(session, FlashLoader, expected)
                if sector_image(target) != expected:
                    raise RuntimeError('Flash sector readback mismatch')
            except Exception:
                program_sector(session, FlashLoader, original)
                if sector_image(target) != original:
                    raise RuntimeError('Flash error and recovery readback failed')
                raise
            finally:
                target.reset_and_halt()
        finally:
            target.write32(DBG_FREEZE, freeze)
            target.resume()
        time.sleep(0.6)
        safe_to_flash(target, replacement)


def program_sector(session, loader_type, data):
    loader = loader_type(session, chip_erase='sector', keep_unwritten=True)
    loader.add_data(FLASH_BASE, list(data))
    loader.commit()


class Bench:
    def __init__(self, target, image):
        from intelhex import IntelHex

        self.target = target
        self.mailbox = tune_symbol(image, 'dbg_pi_tune')
        self.samples = tune_symbol(image, 'dbg_pi_tune_samples')
        self.addresses = trace.read_symbols(image.with_suffix('.map'))
        trace.verify_image(target, IntelHex(str(image)))
        self.order = trace.wheel_order(target, self.addresses)

    def status(self):
        return self.target.read_memory_block32(self.mailbox, 7)

    def trial(self, kp, ki, ready_timeout):
        for _ in self.wait(ready_timeout):
            request, _, _, accepted, status, _, ready = self.status()
            if ready == 1 and request == accepted and status != 1:
                break
        else:
            raise TimeoutError('Waiting for remote CL, forward hold, valid feedback and wheels at rest')
        if request == 0xFFFFFFFF:
            raise RuntimeError('Mailbox counter exhausted')
        request += 1
        gains = struct.unpack('<2I', struct.pack('<2f', kp, ki))
        self.target.write_memory_block32(self.mailbox + 4, list(gains))
        self.target.write32(self.mailbox, request)
        for _ in self.wait(6.0):
            _, _, _, accepted, status, count, _ = self.status()
            if accepted == request and status in (2, 3, 4):
                if not 0 <= count <= SAMPLE_COUNT:
                    raise RuntimeError('Unexpected sample count in tuning firmware')
                data = bytearray()
                for i in range(0, count, 20):
                    data.extend(self.target.read_memory_block8(self.samples + i*SAMPLE.size,
                                                               min(count - i, 20)*SAMPLE.size))
                reason = self.target.read8(self.addresses['dbg_chassis_stop_reason'])
                return status, reason, list(SAMPLE.iter_unpack(data))
        raise TimeoutError('The board did not complete the bounded pulse')

    @staticmethod
    def wait(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            yield
            time.sleep(0.08)
