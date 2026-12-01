from contextlib import contextmanager
from hashlib import sha256
import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

import board
from server import FlashConfirmation, ToolError, flash_no_motion_diagnostic


class FakeTarget:
    def __init__(self):
        self.flash = bytearray((i % 251 for i in range(board.SECTOR_LENGTH)))
        self.reset_calls = 0
        self.read_calls = 0
        self.diff_at_read = None
        self.identity = {
            board.CPUID: 0x411FC272, board.DBGMCU_IDCODE: 0x10016483,
            board.UID: 0x12345678, board.UID + 4: 0xB5671234, board.UID + 8: 0xAB123567,
        }

    def read32(self, address):
        if address in self.identity:
            return self.identity[address]
        offset = address - board.FIRST_SECTOR
        return int.from_bytes(self.flash[offset:offset + 4], "little")

    def read_memory_block8(self, address, size):
        if address != board.FIRST_SECTOR or size != board.SECTOR_LENGTH:
            raise AssertionError("unexpected flash range")
        self.read_calls += 1
        copy = self.flash.copy()
        if self.read_calls == self.diff_at_read:
            copy[-1] ^= 1
        return copy

    def reset(self):
        self.reset_calls += 1


class TransactionTests(unittest.TestCase):
    def setUp(self):
        root = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(patch.object(board, "ROOT", Path(root)))
        self.enterContext(patch.object(board, "STATE", Path(root) / "state"))
        self.target = FakeTarget()
        self.original = bytes(self.target.flash)
        self.image = board.diagnostic_image()
        self.plan = {
            "image_sha256": board.IMAGE_SHA256, "image_bytes": len(self.image),
            "chip_uid": board.identity_text(board.read_identity(self.target))["chip_uid"],
            "probe_id": "mock-probe", "clock_khz": 100,
        }

        @contextmanager
        def connected(probe, clock, *, reset):
            self.assertEqual((probe, clock, reset), ("mock-probe", 100, True))
            yield SimpleNamespace(target=self.target)

        self.enterContext(patch.object(board, "connected", connected))
        self.writer = self.enterContext(patch.object(board, "FileProgrammer"))

        def write(content, *, file_format, base_address):
            self.assertEqual((file_format, base_address), ("bin", board.FIRST_SECTOR))
            self.target.flash = bytearray(content.read())

        self.writer.return_value.program.side_effect = write

    def test_verified_flash_preserves_other_bytes_and_backs_up(self):
        report = board.program_confirmed(self.plan)
        expected = self.image + self.original[len(self.image):]
        self.assertEqual(report["status"], "verified")
        self.assertEqual(bytes(self.target.flash), expected)
        self.assertEqual(report["readback_sha256"], sha256(expected).hexdigest())
        self.assertEqual(Path(report["backup_path"]).read_bytes(), self.original)
        self.assertEqual(self.target.reset_calls, 1)
        self.assertEqual(self.writer.call_args.kwargs["chip_erase"], "sector")

    def test_backup_read_disagreement_stops_before_program(self):
        self.target.diff_at_read = 2
        with self.assertRaisesRegex(board.BenchError, "擦除前"):
            board.program_confirmed(self.plan)
        self.writer.assert_not_called()
        self.assertEqual(self.target.reset_calls, 0)

    def test_verify_disagreement_retains_backup_and_does_not_reset(self):
        self.target.diff_at_read = 3
        with self.assertRaisesRegex(board.BenchError, "读回未完成"):
            board.program_confirmed(self.plan)
        self.writer.assert_called_once()
        self.assertEqual(self.target.reset_calls, 0)
        archives = list(board.ROOT.rglob("sector0-before.bin"))
        self.assertEqual(len(archives), 1)
        self.assertEqual(archives[0].read_bytes(), self.original)

    def test_uid_swap_cannot_write(self):
        self.target.identity[board.UID] ^= 1
        with self.assertRaisesRegex(board.BenchError, "UID 不一致"):
            board.program_confirmed(self.plan)
        self.writer.assert_not_called()

    def test_hex_with_changed_bytes_is_rejected(self):
        path = board.ROOT / "changed.hex"
        path.write_bytes(board.IMAGE.read_bytes() + b"\n")
        with patch.object(board, "IMAGE", path), self.assertRaisesRegex(board.BenchError, "SHA-256"):
            board.diagnostic_image()


class ConfirmationTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.plan = {
            "probe_id": "mock-probe", "chip_uid": "fake", "firmware": "no-motion-v1",
            "sector_start": "0x08000000",
        }
        self.plan_mock = self.enterContext(patch.object(board, "flash_plan", return_value=self.plan))
        self.write_mock = self.enterContext(patch.object(board, "program_confirmed",
                                                        return_value={"status": "verified"}))

    async def test_rejected_confirmation(self):
        ctx = SimpleNamespace(elicit=AsyncMock(return_value=SimpleNamespace(action="decline")))
        result = await flash_no_motion_diagnostic(ctx)
        self.assertEqual(result, {"status": "not_confirmed", "flash_written": False})
        self.write_mock.assert_not_called()

    async def test_no_elicitation_support(self):
        ctx = SimpleNamespace(elicit=AsyncMock(side_effect=RuntimeError("unsupported")))
        with self.assertRaises(ToolError):
            await flash_no_motion_diagnostic(ctx)
        self.write_mock.assert_not_called()

    async def test_incomplete_and_complete_confirmation(self):
        response = SimpleNamespace(action="accept", data=FlashConfirmation(write_no_motion_diagnostic=True))
        ctx = SimpleNamespace(elicit=AsyncMock(return_value=response))
        self.assertEqual((await flash_no_motion_diagnostic(ctx))["status"], "not_confirmed")
        self.write_mock.assert_not_called()
        response.data.physical_power_isolated_and_hl = True
        self.assertEqual((await flash_no_motion_diagnostic(ctx))["status"], "verified")
        self.write_mock.assert_called_once_with(self.plan)


if __name__ == "__main__":
    unittest.main()
