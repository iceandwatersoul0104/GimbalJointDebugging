"""Local DAP_WL transport and the diagnostic-only flash transaction."""

from contextlib import contextmanager
from datetime import datetime, timezone
from hashlib import sha256
from io import BytesIO, StringIO
import json
import os
from pathlib import Path
import re
import tempfile

from intelhex import IntelHex
from pyocd.core.helpers import ConnectHelper
from pyocd.core.session import Session
from pyocd.flash.file_programmer import FileProgrammer
import serial
from serial.tools.list_ports import comports


ROOT = Path(__file__).resolve().parents[2]
STATE = Path(os.environ.get("LOCALAPPDATA") or Path.home()) / "GimbalJointDebugging" / "dap-wl-mcp"
IMAGE = Path(__file__).with_name("assets") / "no-motion-v1.hex"
IMAGE_SHA256 = "8c1ab600507c0431b1c3af689702031151923137985ec7f7246bf42954e0d39e"
FIRST_SECTOR = 0x08000000
SECTOR_LENGTH = 128 * 1024
CPUID = 0xE000ED00
DBGMCU_IDCODE = 0x5C001000
UID = 0x1FF1E800
RCC_RSR = 0x580244D0
RCC_AHB4ENR = 0x580244E0
GPIOC_MODER = 0x58020800
GPIOC_ODR = 0x58020814
PORT_VID_PID = (0x0483, 0x5740)
BASE_OPTIONS = {
    "cmsis_dap.prefer_v1": True,
    "resume_on_disconnect": False,
    "cache.enable_memory": False,
    "cache.enable_register": False,
    "hide_programming_progress": True,
    "auto_unlock": False,
}


class BenchError(RuntimeError):
    pass


@contextmanager
def exclusive_transport():
    """Serialize operations across local MCP processes."""
    STATE.mkdir(parents=True, exist_ok=True)
    with (STATE / "probe.lock").open("a+b") as lock:
        lock.seek(0, os.SEEK_END)
        if lock.tell() == 0:
            lock.write(b"\0")
            lock.flush()
        lock.seek(0)
        try:
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise BenchError("另一操作正在使用调试链路，请等它结束。") from exc
        try:
            yield
        finally:
            lock.seek(0)
            if os.name == "nt":
                msvcrt.locking(lock.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(lock.fileno(), fcntl.LOCK_UN)


def probes():
    _probe_session = Session(None, no_config=True, options=BASE_OPTIONS)
    return [{
        "vendor": p.vendor_name, "name": p.product_name, "probe_id": p.unique_id,
    } for p in ConnectHelper.get_all_connected_probes(blocking=False, print_wait_message=False)]


def board_ports():
    return [port for port in comports() if (port.vid, port.pid) == PORT_VID_PID]


def inventory():
    with exclusive_transport():
        return {
            "probes": probes(),
            "board_usb_cdc": [{"port": port.device, "usb_serial": port.serial_number}
                              for port in board_ports()],
            "probe_detected_does_not_imply_target_detected": True,
        }


def select_probe(probe_id):
    matched = [
        item for item in probes()
        if "horco" in (item["vendor"] + " " + item["name"]).lower()
        and (probe_id is None or item["probe_id"].lower() == probe_id.lower())
    ]
    if len(matched) != 1:
        raise BenchError("找不到唯一的 Horco DAP_WL。请检查探针 USB，或从 inventory 指定唯一 probe_id。")
    chosen = matched[0]["probe_id"]
    if not re.fullmatch(r"[A-Za-z0-9_-]{4,80}", chosen):
        raise BenchError("不支持该探针编号格式。")
    return chosen


@contextmanager
def connected(probe_id, clock_khz, *, reset=False):
    options = {
        **BASE_OPTIONS, "connect_mode": "under-reset" if reset else "attach",
        "target_override": "stm32h723xx", "frequency": clock_khz * 1000,
    }
    if select_probe(probe_id) != probe_id:
        raise BenchError("探针标识已变化。")
    if reset:
        from pyocd.target.builtin.target_STM32H723xx import STM32H723xx
        from inspect import getsource
        if "probe did not report reset asserted" not in getsource(STM32H723xx.safe_reset_and_halt):
            raise BenchError("当前 Python 环境缺少本仓库的 DAP_WL 兼容补丁。")
    _probe_session = Session(None, no_config=True, options=options)
    matches = [p for p in ConnectHelper.get_all_connected_probes(blocking=False, print_wait_message=False)
               if p.unique_id == probe_id]
    if len(matches) != 1:
        raise BenchError("调试探针在连接前断开，或编号发生冲突。")
    with Session(matches[0], no_config=True, options=options) as session:
        yield session


def read_identity(target):
    cpuid = target.read32(CPUID)
    idcode = target.read32(DBGMCU_IDCODE)
    unique = tuple(target.read32(UID + i * 4) for i in range(3))
    if cpuid != 0x411FC272 or idcode & 0xFFF != 0x483 or not idcode >> 16:
        raise BenchError(f"芯片身份未核实。CPUID={cpuid:#010x}，IDCODE={idcode:#010x}。")
    if len(set(unique)) == 1 or any(word in (0, 0xFFFFFFFF, cpuid, idcode) for word in unique):
        raise BenchError("芯片唯一标识读值异常，可能是 SWD 返回了重复或过期数据。")
    return cpuid, idcode, *unique


def identity_text(identity):
    return {
        "cpuid": f"{identity[0]:08x}", "idcode": f"{identity[1]:08x}",
        "chip_uid": "".join(f"{value:08x}" for value in identity[2:]),
    }


def inspect_board(probe_id, clock_khz):
    with exclusive_transport():
        chosen = select_probe(probe_id)
        with connected(chosen, clock_khz) as session:
            target = session.target
            identity = read_identity(target)
            boot = (target.read32(FIRST_SECTOR), target.read32(FIRST_SECTOR + 4))
            reset = target.read32(RCC_RSR)
            gpio = None
            if target.read32(RCC_AHB4ENR) & (1 << 2):
                mode = target.read32(GPIOC_MODER)
                pin = target.read32(GPIOC_ODR)
                gpio = {
                    name: bool(pin & (1 << number)) if mode >> (number * 2) & 3 == 1 else None
                    for number, name in ((13, "xt30_can2_enable"),
                                         (14, "xt30_can1_enable"), (15, "external_5v_enable"))
                }
            if identity != read_identity(target) or boot != (
                target.read32(FIRST_SECTOR), target.read32(FIRST_SECTOR + 4)
            ):
                raise BenchError("两次身份或 Flash 启动向量读取不一致。")
    return {
        **identity_text(identity), "probe_id": chosen, "clock_khz": clock_khz,
        "initial_sp": f"{boot[0]:08x}", "reset_vector": f"{boot[1]:08x}",
        "reset_flags": [label for bit, label in (
            (21, "BOR"), (22, "PIN"), (23, "POR"), (24, "SOFTWARE"), (26, "IWDG"), (28, "WWDG")
        ) if reset & (1 << bit)],
        "gpio_output_latches": gpio, "rail_voltage_measured": False,
    }


def diagnostic_image():
    with IMAGE.open("rb") as file:
        raw = file.read()
    if sha256(raw).hexdigest() != IMAGE_SHA256:
        raise BenchError("内置无动力诊断镜像的 SHA-256 不匹配。")
    contents = IntelHex(StringIO(raw.decode("ascii")))
    segments = contents.segments()
    if len(segments) != 1 or segments[0][0] != FIRST_SECTOR or segments[0][1] > FIRST_SECTOR + SECTOR_LENGTH:
        raise BenchError("内置镜像超出 STM32H723 首个 Flash 扇区。")
    return bytes(contents.tobinarray(start=FIRST_SECTOR, end=segments[0][1] - 1))


def flash_plan(probe_id, clock_khz):
    image = diagnostic_image()
    health = inspect_board(probe_id, clock_khz)
    return {
        "firmware": "no-motion-v1", "image_sha256": IMAGE_SHA256, "image_bytes": len(image),
        "sector_start": f"{FIRST_SECTOR:#010x}", "sector_bytes": SECTOR_LENGTH,
        "probe_id": health["probe_id"], "chip_uid": health["chip_uid"], "clock_khz": clock_khz,
        "motor_outputs_enabled": False,
    }


def _read_sector(target):
    content = bytes(target.read_memory_block8(FIRST_SECTOR, SECTOR_LENGTH))
    if len(content) != SECTOR_LENGTH:
        raise BenchError("Flash 扇区读取不完整。")
    return content


def _write_report(path, result):
    staged = path.with_suffix(".tmp")
    staged.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    staged.replace(path)


def program_confirmed(plan):
    image = diagnostic_image()
    if plan["image_sha256"] != IMAGE_SHA256 or plan["image_bytes"] != len(image):
        raise BenchError("镜像与确认时的版本不一致。")
    with exclusive_transport(), connected(plan["probe_id"], plan["clock_khz"], reset=True) as session:
        target = session.target
        identity = read_identity(target)
        if identity_text(identity)["chip_uid"] != plan["chip_uid"]:
            raise BenchError("目标板与确认时的芯片 UID 不一致。")
        original = _read_sector(target)
        if _read_sector(target) != original or read_identity(target) != identity:
            raise BenchError("两次 Flash 备份或芯片身份不一致，已在擦除前停止。")
        before_vector = b"".join(target.read32(FIRST_SECTOR + i).to_bytes(4, "little") for i in (0, 4))
        if original[:8] != before_vector:
            raise BenchError("整段 Flash 读值与单独读出的启动向量不一致。")

        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-")
        archive = ROOT / "artifacts" / "dap-wl-mcp"
        archive.mkdir(parents=True, exist_ok=True)
        folder = Path(tempfile.mkdtemp(prefix=stamp, dir=archive))
        backup = folder / "sector0-before.bin"
        with backup.open("xb") as stream:
            stream.write(original)
            stream.flush()
            os.fsync(stream.fileno())
        if backup.read_bytes() != original:
            raise BenchError("无法校验本地备份文件，已在擦除前停止。")
        result = {
            **plan, "backup_path": str(backup), "backup_sha256": sha256(original).hexdigest(),
        }
        report = folder / "report.json"
        expected = image + original[len(image):]
        result["status"] = "backup_verified"
        _write_report(report, result)
        write_required = expected != original
        try:
            if write_required:
                result["status"] = "write_started"
                _write_report(report, result)
                FileProgrammer(session, progress=lambda _: None, chip_erase="sector",
                               smart_flash=False, trust_crc=False).program(
                    BytesIO(expected), file_format="bin", base_address=FIRST_SECTOR,
                )
            if _read_sector(target) != expected or read_identity(target) != identity:
                raise BenchError("烧录后的首扇区或芯片身份读回校验失败。")
        except Exception as exc:
            result.update(status="verify_failed", detail=str(exc))
            _write_report(report, result)
            raise BenchError(f"写入或读回未完成。保留动力隔离，备份位于 {backup}。{exc}") from exc
        result.update(status="verified" if write_required else "already_verified",
                      readback_sha256=sha256(expected).hexdigest(), reset_requested=False)
        try:
            target.reset()
            result["reset_requested"] = True
        except Exception as exc:
            result["reset_detail"] = str(exc)
        _write_report(report, result)
        return result


def read_diagnostic_usb(probe_id, clock_khz):
    image = diagnostic_image()
    with exclusive_transport():
        chosen = select_probe(probe_id)
        with connected(chosen, clock_khz) as session:
            target = session.target
            identity = read_identity(target)
            if bytes(target.read_memory_block8(FIRST_SECTOR, len(image))) != image:
                raise BenchError("实板未匹配内置诊断固件。未向串口发送任何内容。")
            if read_identity(target) != identity:
                raise BenchError("芯片身份读回发生变化。")
        first, middle, last = identity[2:]
        usb_serial = f"{(first + last) & 0xFFFFFFFF:08X}{middle >> 16:04X}"
        candidates = [p for p in board_ports() if (p.serial_number or "").upper() == usb_serial]
        if len(candidates) != 1:
            raise BenchError("未找到与该芯片 UID 对应的板载 USB-C 串口。")
        port = candidates[0].device
        with serial.Serial(port, baudrate=115200, timeout=1, write_timeout=1) as link:
            link.reset_input_buffer()
            values = {}
            for query in ("PING", "RC", "CAN1", "IMU"):
                link.write((query + "\n").encode("ascii"))
                answer = link.read_until(b"\n", size=2048)
                line = answer.decode("ascii", errors="replace").strip() if answer.endswith(b"\n") else None
                if query == "PING" and line != "PONG 1":
                    raise BenchError("USB 诊断握手失败，已停止后续查询。")
                if query != "PING" and (line is None or not line.startswith(query + " 1 ")):
                    raise BenchError(f"{query} 的 USB 诊断回复不完整，已停止后续查询。")
                values[query] = line
    return {"probe_id": chosen, "port": port, "answers": values}
