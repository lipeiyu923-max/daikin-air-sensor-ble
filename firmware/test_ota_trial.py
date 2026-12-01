"""Offline fault injection with pinned esptool; all serial entry points are faked."""
from contextlib import redirect_stderr, redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import random
import struct
import tempfile
import unittest
from unittest import mock

from esptool.bin_image import ESP32FirmwareImage, ImageSegment
from serial import SerialException
import ota_release
import ota_trial as guard

REAL_WRITE_FLASH = guard.cmds.write_flash


def make_stock():
    stock = bytearray(b"\xff" * guard.FLASH_SIZE)
    stock[0x1000:0x1004] = b"\xe9\x01\x02\x20"
    entries = [(1, 2, 0x9000, 0x4000, b"nvs"), (1, 0, 0xD000, 0x2000, b"otadata"),
               (1, 1, 0xF000, 0x1000, b"phy_init"), (0, 0x10, 0x10000, guard.SLOT_SIZE, b"ota_0"),
               (0, 0x11, guard.SLOT, guard.SLOT_SIZE, b"ota_1")]
    table = b"".join(struct.pack("<HBBII16sI", 0x50AA, *entry, 0) for entry in entries)
    table += b"\xeb\xeb" + b"\xff" * 14 + hashlib.md5(table).digest()
    stock[guard.PARTITION:guard.PARTITION + 0xC00] = table.ljust(0xC00, b"\xff")
    stock[0xD000:0xE000] = guard.ota_record(1)
    return bytes(stock)


def make_image(segment_size=64):
    image = ESP32FirmwareImage()
    image.flash_mode = 2
    image.flash_size_freq = 0x20
    image.entrypoint = 0x40080000
    segment = ImageSegment(0x3FFB0000, b"\x5a" * segment_size)
    segment.name = ".dram0.data"
    image.segments = [segment]
    return image.save(None)


def make_files(stock, segment_size=64):
    config = dict(guard.EXPECTED_CONFIG)
    lines = []
    for key, value in config.items():
        if value is False:
            lines.append(f"# CONFIG_{key} is not set")
        elif value is True:
            lines.append(f"CONFIG_{key}=y")
        else:
            lines.append(f"CONFIG_{key}={json.dumps(value)}")
    return {"image": make_image(segment_size), "config": ("\n".join(lines) + "\n").encode(),
            "generated_config": guard.json_bytes(config),
            "partition": stock[guard.PARTITION:guard.PARTITION + 0xC00]}


class FakePort:
    def __init__(self):
        self.closed = False
        self.is_open = False
        self.rts = True
        self.dtr = True
        self.open_calls = 0
        self.close_calls = 0

    def open(self):
        assert not self.rts and not self.dtr, "Reset lines must be deasserted before opening"
        self.open_calls += 1
        self.is_open = True

    def close(self):
        self.close_calls += 1
        self.closed = True
        self.is_open = False


class FakeDevice:
    CHIP_NAME = "ESP32"
    IS_STUB = True
    WRITE_FLASH_ATTEMPTS = 2
    FLASH_WRITE_SIZE = 0x4000
    FLASH_SECTOR_SIZE = guard.SECTOR
    FLASH_32BIT_ADDR_SUPPORTED = False
    BOOTLOADER_FLASH_OFFSET = 0x1000
    secure_download_mode = False

    def __init__(self, stock):
        self.flash = bytearray(stock)
        self._port = FakePort()
        self.events = []
        self.writes = []
        self.faults = {}
        self.on_write = None
        self.on_read = None
        self.baud_error = None
        self.gpio_error = None

    def read_mac(self):
        return guard.DEVICE_MAC

    def get_secure_boot_enabled(self):
        return False

    def get_secure_boot_v1_enabled(self):
        return False

    def get_flash_encryption_enabled(self):
        return False

    def get_encrypted_download_disabled(self):
        return False

    def run_stub(self):
        self.events.append(("run_stub",))
        return self

    def flash_id(self, cache=True):
        return 0x164020

    def flash_set_parameters(self, size):
        self.events.append(("flash_parameters", size))

    def read_reg(self, address):
        if self.gpio_error:
            raise self.gpio_error
        return 1

    def change_baud(self, baud):
        self.events.append(("baud", baud))
        if baud == 460800 and self.baud_error:
            raise self.baud_error

    def hard_reset(self, *args, **kwargs):
        raise AssertionError("No implicit reset allowed")

    def soft_reset(self, *args, **kwargs):
        raise AssertionError("No implicit reset allowed")

    def connect(self, *args, **kwargs):
        raise AssertionError("No implicit reconnect allowed")

    def read_flash(self, address, size, **kwargs):
        self.events.append(("read", address, size))
        if self.on_read:
            result = self.on_read(address, size)
            if result is not None:
                return result
        return bytes(self.flash[address:address + size])

    def write_flash(self, ranges, **kwargs):
        assert self.WRITE_FLASH_ATTEMPTS == 1
        assert kwargs["flash_mode"] == kwargs["flash_freq"] == kwargs["flash_size"] == "keep"
        assert kwargs["compress"] and not kwargs["erase_all"] and not kwargs["encrypt"]
        assert not kwargs["force"] and not kwargs["skip_flashed"]
        assert len(ranges) == 1
        address, data = ranges[0]
        self.events.append(("write", address, len(data)))
        self.writes.append((address, bytes(data)))
        if self.on_write:
            self.on_write(address, data)
        fault = self.faults.get(len(self.writes))
        if fault and fault[0] == "partial":
            self.flash[address:address + fault[1]] = data[:fault[1]]
            raise fault[2]
        if fault and fault[0] == "raise":
            raise fault[1]
        self.flash[address:address + len(data)] = data
        if fault and fault[0] == "corrupt":
            self.flash[address] ^= 1
        if fault and fault[0] == "outside":
            self.flash[fault[1]] ^= 1


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="ota-offline-test-")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.stock = make_stock()
        self.files = make_files(self.stock)
        self.fake = FakeDevice(self.stock)
        self.patches = [
            mock.patch.object(guard, "STOCK_SHA256", guard.sha256(self.stock)),
            mock.patch.object(guard, "DEVICE_MAC", (0x02, 0x11, 0x22, 0x33, 0x44, 0x55)),
            mock.patch.object(guard.cmds, "read_flash", side_effect=lambda esp, address, size, **kw: esp.read_flash(address, size, **kw)),
            mock.patch.object(guard.cmds, "write_flash", side_effect=lambda esp, ranges, **kw: esp.write_flash(ranges, **kw)),
            mock.patch.object(guard.serial, "serial_for_url", side_effect=AssertionError("Real serial forbidden")),
            mock.patch.object(guard.cmds, "detect_chip", side_effect=AssertionError("Real detection forbidden")),
            mock.patch.object(guard.cmds, "attach_flash", return_value=None),
        ]
        for patch in self.patches:
            patch.start()
            self.addCleanup(patch.stop)
        self.output = io.StringIO()
        self.stdout = redirect_stdout(self.output)
        self.stderr = redirect_stderr(self.output)
        self.stdout.__enter__()
        self.stderr.__enter__()
        self.addCleanup(self.stdout.__exit__, None, None, None)
        self.addCleanup(self.stderr.__exit__, None, None, None)
        self.payload = guard.validate_artifacts(self.files, self.stock)
        self.artifacts = guard.Artifacts(self.files, self.payload, "synthetic-offline-build")

    def trial(self, payload=None):
        return guard.trial(self.fake, self.stock, self.payload if payload is None else payload,
                           artifacts=self.artifacts if payload is None else None, backup_root=self.root)

    def state(self, directory):
        return json.loads((directory / "state.json").read_text(encoding="utf-8"))

    def legacy_backup(self, length=None):
        length = len(self.payload) if length is None else length
        directory = self.root / "legacy"
        directory.mkdir()
        guard.save(directory / "restore-ota1.bin", self.stock[guard.SLOT:guard.SLOT + length])
        guard.save(directory / "restore-otadata-sector-e000.bin", self.stock[guard.SELECT:guard.SELECT + guard.SECTOR])
        return directory

    def build(self, files=None):
        files = self.files if files is None else files
        directory = self.root / "build"
        directory.mkdir(exist_ok=True)
        (directory / "config").mkdir(exist_ok=True)
        (directory / "partition_table").mkdir(exist_ok=True)
        paths = {"image": "daikin_air_ble.bin", "config": "sdkconfig", "generated_config": "config/sdkconfig.json",
                 "partition": "partition_table/partition-table.bin"}
        for key, name in paths.items():
            (directory / name).write_bytes(files[key])
        (directory / "project_description.json").write_bytes(guard.json_bytes({
            "git_revision": "v6.0.1", "project_name": "synthetic-test",
            "project_version": "test",
        }))
        compiler = directory / "CMakeFiles" / "4.0.3"
        compiler.mkdir(parents=True, exist_ok=True)
        (compiler / "CMakeCCompiler.cmake").write_text(
            'set(CMAKE_C_COMPILER_ID "GNU")\nset(CMAKE_C_COMPILER_VERSION "15.2.0")\n',
            encoding="utf-8")
        return directory

    def test_full_stock_preflight_rejects_unknown_sectors(self):
        for address in (0, 0xFFF, 0x9000, guard.SLOT + len(self.payload), guard.SLOT + guard.SLOT_SIZE, guard.FLASH_SIZE - 1):
            with self.subTest(address=hex(address)):
                self.fake.flash = bytearray(self.stock)
                self.fake.flash[address] ^= 1
                with self.assertRaisesRegex(RuntimeError, "Full stock preflight"):
                    self.trial()
                self.assertEqual(self.fake.writes, [])
        self.assertEqual(list(self.root.glob("daikin-ota-trial-*")), [])

    def test_existing_trial_cannot_be_overwritten_even_with_same_payload(self):
        directory = self.trial()
        manifest = (directory / "manifest.json").read_bytes()
        before = len(self.fake.writes)
        with self.assertRaisesRegex(RuntimeError, "existing trial"):
            self.trial()
        self.assertEqual(len(self.fake.writes), before)
        self.assertEqual((directory / "manifest.json").read_bytes(), manifest)

    def test_invalid_stock_sha_rejected_before_read(self):
        with mock.patch.object(guard, "STOCK_SHA256", "0" * 64):
            with self.assertRaisesRegex(RuntimeError, "Factory backup mismatch"):
                self.trial()
        self.assertEqual(self.fake.events, [])

    def test_invalid_image_sha_and_format(self):
        damaged = bytearray(self.files["image"])
        damaged[-1] ^= 1
        for image in (b"", b"x" * 24, bytes(damaged), self.files["image"] + b"trailer", b"x" * (guard.SLOT_SIZE + 1)):
            with self.subTest(length=len(image)):
                files = dict(self.files, image=image)
                with self.assertRaises(Exception):
                    guard.validate_artifacts(files, self.stock)
        for offset, value in ((12, 1), (2, 0), (23, 0)):
            image = bytearray(self.files["image"])
            image[offset] = value
            with self.assertRaises(RuntimeError):
                guard.validate_artifacts(dict(self.files, image=bytes(image)), self.stock)

    def test_bad_checksum_is_rejected_even_with_recomputed_digest(self):
        data = bytearray(self.files["image"])
        data[-33] ^= 1
        data[-32:] = hashlib.sha256(data[:-32]).digest()
        with self.assertRaisesRegex(RuntimeError, "checksum or digest"):
            guard.validate_artifacts(dict(self.files, image=bytes(data)), self.stock)

    def test_expected_sha_rejected_before_any_connection(self):
        build = self.build()
        with mock.patch.object(guard, "stock_data", return_value=self.stock):
            for value in ("0" * 64, "123", guard.sha256(self.files["image"]).upper()):
                self.assertEqual(guard.main(["trial", "--build-dir", str(build), "--expected-sha256", value]), 2)
        guard.serial.serial_for_url.assert_not_called()
        guard.cmds.detect_chip.assert_not_called()
        guard.check_expected_sha(self.files["image"], guard.sha256(self.files["image"]))

    def test_config_and_generated_config_must_agree(self):
        generated = json.loads(self.files["generated_config"])
        generated["BT_NIMBLE_MAX_CONNECTIONS"] = 2
        with self.assertRaisesRegex(RuntimeError, "generated sdkconfig.json differ"):
            guard.validate_artifacts(dict(self.files, generated_config=guard.json_bytes(generated)), self.stock)
        generated = json.loads(self.files["generated_config"])
        del generated["BT_NIMBLE_NVS_PERSIST"]
        with self.assertRaisesRegex(RuntimeError, "generated sdkconfig.json differ"):
            guard.validate_artifacts(dict(self.files, generated_config=guard.json_bytes(generated)), self.stock)

    def test_unsafe_config_rejected_even_when_generated_matches(self):
        files = dict(self.files)
        files["config"] = files["config"].replace(b"# CONFIG_BT_NIMBLE_NVS_PERSIST is not set", b"CONFIG_BT_NIMBLE_NVS_PERSIST=y")
        generated = json.loads(files["generated_config"])
        generated["BT_NIMBLE_NVS_PERSIST"] = True
        files["generated_config"] = guard.json_bytes(generated)
        with self.assertRaisesRegex(RuntimeError, "Unexpected trial build configuration"):
            guard.validate_artifacts(files, self.stock)

    def test_idf_deprecated_aliases_are_not_active_generated_keys(self):
        files = dict(self.files)
        files["config"] += b"\n# Deprecated options for backward compatibility\n# CONFIG_NIMBLE_NVS_PERSIST is not set\n# End of deprecated options\n"
        self.assertEqual(guard.validate_artifacts(files, self.stock), self.payload)

    def test_factory_partition_mismatch_and_truncation_rejected(self):
        bad = bytearray(self.files["partition"])
        bad[0] ^= 1
        for partition in (bytes(bad), self.files["partition"][:160], self.files["partition"] + b"\xff"):
            with self.assertRaisesRegex(RuntimeError, "factory partition sector"):
                guard.validate_artifacts(dict(self.files, partition=partition), self.stock)

    def test_sector_padding_growth_and_backup_coverage(self):
        small_files = make_files(self.stock, 3904)
        big_files = make_files(self.stock, 4096)
        small = guard.validate_artifacts(small_files, self.stock)
        big = guard.validate_artifacts(big_files, self.stock)
        self.assertEqual(len(small), guard.SECTOR)
        self.assertEqual(len(big), 2 * guard.SECTOR)
        self.assertEqual(big[len(big_files["image"]):], b"\xff" * (len(big) - len(big_files["image"])))
        directory = self.trial(big)
        self.assertEqual(len((directory / "restore-ota1.bin").read_bytes()), len(big))
        self.assertEqual(json.loads((directory / "manifest.json").read_text())["padded_length"], len(big))
        guard.restore(self.fake, self.stock, directory)
        self.assertEqual(self.fake.flash, self.stock)

    def test_invalid_range_and_length_never_write(self):
        journal = mock.Mock()
        for length in (0, 1, guard.SLOT_SIZE + guard.SECTOR):
            with self.assertRaises(RuntimeError):
                self.trial(b"x" * length)
        for address, data in ((0x1000, self.payload), (guard.SLOT + guard.SECTOR, self.payload),
                              (guard.SELECT, b"\xff" * (2 * guard.SECTOR)),
                              (guard.SLOT, b"\xff" * (2 * len(self.payload))),
                              (guard.SLOT + 1, self.payload)):
            with self.assertRaises(RuntimeError):
                guard.write_checked(self.fake, address, data, coverage=len(self.payload), journal=journal, phase="test")
        self.assertEqual(self.fake.writes, [])
        journal.flush.assert_not_called()

    def test_incompressible_data_cannot_expand_to_stub_block(self):
        data = random.Random(9).randbytes(guard.SECTOR)
        with self.assertRaisesRegex(RuntimeError, "grow beyond backup coverage"):
            guard.write_checked(self.fake, guard.SLOT, data, coverage=len(data), journal=mock.Mock(), phase="test")
        self.assertEqual(self.fake.writes, [])

    def test_unsafe_rollback_serialization_rejected_before_trial_write(self):
        stock = bytearray(self.stock)
        stock[guard.SLOT:guard.SLOT + guard.SECTOR] = random.Random(9).randbytes(guard.SECTOR)
        stock = bytes(stock)
        self.fake.flash = bytearray(stock)
        with mock.patch.object(guard, "STOCK_SHA256", guard.sha256(stock)):
            with self.assertRaisesRegex(RuntimeError, "grow beyond backup coverage"):
                guard.trial(self.fake, stock, self.payload, backup_root=self.root)
        self.assertEqual(self.fake.writes, [])
        self.assertEqual(list(self.root.glob("daikin-ota-trial-*")), [])

    def test_compiler_metadata_survives_package_and_trial_archive(self):
        build = self.build()
        expected = ota_release.read_build_info(build)
        self.assertEqual(expected["esp_idf"], "v6.0.1")
        self.assertEqual(expected["compiler"], {"id": "GNU", "version": "15.2.0"})
        self.artifacts.build_info = expected
        manifest = ota_release.package(self.stock, self.artifacts, self.root)
        loaded = guard.load_artifacts(self.stock, manifest_path=manifest)
        self.assertEqual(loaded.build_info, expected)
        backup = guard.trial(self.fake, self.stock, loaded.payload, artifacts=loaded, backup_root=self.root)
        archived = json.loads((backup / "manifest.json").read_text())
        self.assertEqual(archived["release"]["build_info"], expected)

    def test_app_readback_corruption_rolls_back_only_app(self):
        self.fake.faults[1] = ("corrupt",)
        with self.assertRaises(guard.OperationFailed) as caught:
            self.trial()
        error = caught.exception
        state = self.state(error.journal.directory)
        self.assertEqual(error.status, "rolled_back")
        self.assertEqual([address for address, _ in self.fake.writes], [guard.SLOT, guard.SLOT])
        self.assertFalse(state["steps"][0]["verified"])
        self.assertNotEqual(state["steps"][0]["observed_sha256"], state["steps"][0]["intended_sha256"])
        self.assertTrue(state["full_stock_verified"])
        self.assertEqual(self.fake.flash, self.stock)

    def test_selector_readback_corruption_rollback_order(self):
        self.fake.faults[2] = ("corrupt",)
        with self.assertRaises(guard.OperationFailed) as caught:
            self.trial()
        self.assertEqual([address for address, _ in self.fake.writes], [guard.SLOT, guard.SELECT, guard.SELECT, guard.SLOT])
        state = self.state(caught.exception.journal.directory)
        self.assertTrue(state["steps"][0]["verified"])
        self.assertFalse(state["steps"][1]["verified"])
        self.assertEqual(self.fake.flash, self.stock)

    def test_partial_app_write_keyboardinterrupt_retains_error_and_rolls_back(self):
        interrupt = KeyboardInterrupt("interrupted app")
        self.fake.faults[1] = ("partial", 32, interrupt)
        with self.assertRaises(guard.OperationFailed) as caught:
            self.trial()
        self.assertIs(caught.exception.original_error, interrupt)
        state = self.state(caught.exception.journal.directory)
        self.assertEqual(state["original_error"], {"type": "KeyboardInterrupt", "message": "interrupted app"})
        self.assertTrue(state["steps"][0]["attempted"])
        self.assertFalse(state["steps"][0]["write_completed"])
        self.assertEqual(self.fake.flash, self.stock)

    def test_partial_selector_interrupt_restores_both_backed_ranges(self):
        self.fake.faults[2] = ("partial", 20, KeyboardInterrupt("interrupted selector"))
        with self.assertRaises(guard.OperationFailed) as caught:
            self.trial()
        self.assertEqual(caught.exception.status, "rolled_back")
        self.assertEqual([address for address, _ in self.fake.writes], [guard.SLOT, guard.SELECT, guard.SELECT, guard.SLOT])
        self.assertEqual(self.fake.flash, self.stock)

    def test_rollback_failure_preserves_original_and_rollback_errors(self):
        self.fake.faults[2] = ("partial", 20, RuntimeError("original selection error"))
        self.fake.faults[3] = ("raise", SerialException("rollback selector unavailable"))
        with self.assertRaises(guard.OperationFailed) as caught:
            self.trial()
        state = self.state(caught.exception.journal.directory)
        self.assertEqual(state["status"], "rollback_failed")
        self.assertEqual(state["original_error"]["message"], "original selection error")
        self.assertIn("rollback selector unavailable", str(state["rollback_errors"]))
        self.assertFalse(state["full_stock_verified"])
        self.assertEqual(len(self.fake.writes), 4)  # One attempt per range, continue bounded app rollback.
        self.assertEqual(self.fake.flash[guard.SLOT:guard.SLOT + len(self.payload)], self.stock[guard.SLOT:guard.SLOT + len(self.payload)])

    def test_unknown_postwrite_change_prevents_automatic_rollback_writes(self):
        self.fake.faults[2] = ("outside", guard.FLASH_SIZE - 1)
        with self.assertRaises(guard.OperationFailed) as caught:
            self.trial()
        self.assertEqual(len(self.fake.writes), 2)
        state = self.state(caught.exception.journal.directory)
        self.assertEqual(state["status"], "rollback_failed")
        self.assertEqual(state["rollback_errors"][0]["phase"], "rollback-preflight")
        self.assertFalse(state["full_stock_verified"])

    def test_backups_fsync_and_write_intents_are_durable_before_write(self):
        observed = []
        def before_write(address, data):
            directory = next(self.root.glob("daikin-ota-trial-*"))
            manifest = json.loads((directory / "manifest.json").read_text())
            state = self.state(directory)
            observed.append(address)
            self.assertEqual((directory / "restore-ota1.bin").read_bytes(), self.stock[guard.SLOT:guard.SLOT + len(self.payload)])
            self.assertEqual(manifest["approved_ranges"], guard.approved_ranges(len(self.payload)))
            self.assertTrue(state["steps"][-1]["attempted"])
            self.assertFalse(state["steps"][-1]["write_completed"])
        self.fake.on_write = before_write
        with mock.patch.object(guard.os, "fsync", wraps=guard.os.fsync) as sync:
            directory = self.trial()
            self.assertGreater(sync.call_count, 8)
        self.assertEqual(observed, [guard.SLOT, guard.SELECT])
        state = self.state(directory)
        self.assertTrue(all(step["attempted"] and step["write_completed"] and step["verified"] for step in state["steps"]))
        first_write = next(i for i, event in enumerate(self.fake.events) if event[0] == "write")
        self.assertIn(("read", 0, guard.FLASH_SIZE), self.fake.events[:first_write])

    def test_backup_reread_failure_prevents_all_writes(self):
        real_save = guard.save
        def damaged_save(path, data):
            real_save(path, data)
            if path.name == "restore-ota1.bin":
                raise RuntimeError("Backup verification failed")
        with mock.patch.object(guard, "save", side_effect=damaged_save):
            with self.assertRaisesRegex(RuntimeError, "Backup verification failed"):
                self.trial()
        self.assertEqual(self.fake.writes, [])

    def test_journal_error_retains_original_and_blocks_undurable_rollback(self):
        self.fake.faults[1] = ("partial", 32, RuntimeError("original failure"))
        real_flush = guard.Journal.flush
        def faulty_flush(journal):
            if journal.state["original_error"] is not None:
                raise OSError("journal disk unavailable")
            real_flush(journal)
        with mock.patch.object(guard.Journal, "flush", faulty_flush):
            with self.assertRaises(guard.OperationFailed) as caught:
                self.trial()
        self.assertEqual(str(caught.exception.original_error), "original failure")
        self.assertTrue(caught.exception.journal.state["journal_errors"])
        self.assertTrue(caught.exception.rollback_errors)
        self.assertEqual(caught.exception.status, "rollback_failed")
        # Disk failure must not authorize an unjournaled rollback write.
        self.assertEqual([address for address, _ in self.fake.writes], [guard.SLOT])

    def test_restore_outside_coverage_rejected_before_first_write(self):
        backup = self.legacy_backup()
        for address in (0, 0x1000, 0xD000, guard.SLOT + len(self.payload), guard.SLOT + guard.SLOT_SIZE, guard.FLASH_SIZE - 1):
            with self.subTest(address=hex(address)):
                self.fake.flash = bytearray(self.stock)
                self.fake.flash[address] ^= 1
                with self.assertRaisesRegex(RuntimeError, "outside backup coverage"):
                    guard.restore(self.fake, self.stock, backup)
        self.assertEqual(self.fake.writes, [])
        self.assertEqual([path for path in backup.iterdir() if path.is_dir()], [])

    def test_restore_smaller_backup_cannot_cover_larger_padded_image(self):
        backup = self.legacy_backup(guard.SECTOR)
        self.fake.flash[guard.SLOT:guard.SLOT + 2 * guard.SECTOR] = b"\x00" * (2 * guard.SECTOR)
        with self.assertRaisesRegex(RuntimeError, "outside backup coverage"):
            guard.restore(self.fake, self.stock, backup)
        self.assertEqual(self.fake.writes, [])

    def test_restore_accepts_arbitrary_partial_writes_inside_coverage(self):
        backup = self.legacy_backup()
        self.fake.flash[guard.SLOT:guard.SLOT + 40] = b"\x00" * 40
        self.fake.flash[guard.SELECT:guard.SELECT + 24] = b"\x01" * 24
        directory = guard.restore(self.fake, self.stock, backup)
        self.assertEqual(self.fake.flash, self.stock)
        self.assertEqual(self.state(directory)["status"], "restored")
        self.assertTrue(self.state(directory)["full_stock_verified"])
        first_write = next(i for i, event in enumerate(self.fake.events) if event[0] == "write")
        self.assertIn(("read", 0, guard.FLASH_SIZE), self.fake.events[:first_write])

    def test_restore_invalid_backups_and_manifest_coverage_rejected(self):
        backup = self.trial()
        manifest_path = backup / "manifest.json"
        manifest = json.loads(manifest_path.read_text())
        manifest["padded_length"] += guard.SECTOR
        manifest_path.write_bytes(guard.json_bytes(manifest))
        writes = len(self.fake.writes)
        with self.assertRaisesRegex(RuntimeError, "backup coverage"):
            guard.restore(self.fake, self.stock, backup)
        self.assertEqual(len(self.fake.writes), writes)
        (backup / "restore-ota1.bin").write_bytes(b"\x00" * len(self.payload))
        with self.assertRaisesRegex(RuntimeError, "factory backup"):
            guard.load_restore(self.stock, backup)

    def test_restore_failure_and_interrupt_do_not_retry_or_claim_stock(self):
        for error in (RuntimeError("restore interrupted"), KeyboardInterrupt("restore canceled")):
            with self.subTest(error=type(error).__name__):
                self.fake = FakeDevice(self.stock)
                backup = self.trial()
                self.fake.faults[3] = ("partial", 10, error)
                with self.assertRaises(guard.OperationFailed) as caught:
                    guard.restore(self.fake, self.stock, backup)
                self.assertEqual(caught.exception.status, "restore_failed")
                self.assertIs(caught.exception.original_error, error)
                self.assertEqual(len(self.fake.writes), 3)
                self.assertFalse(self.state(caught.exception.journal.directory)["full_stock_verified"])

    def test_normal_trial_restore_full_stock_roundtrip_and_archiving(self):
        backup = self.trial()
        before = (backup / "manifest.json").read_bytes()
        manifest = json.loads(before)
        self.assertEqual(manifest["original_sha256"], guard.sha256(self.stock))
        self.assertEqual(manifest["current_sha256"], guard.sha256(self.stock))
        self.assertEqual(manifest["new_sha256"], guard.sha256(self.fake.flash))
        self.assertEqual(manifest["image_length"], len(self.files["image"]))
        self.assertEqual(manifest["tools"]["esptool"], "5.7.0")
        self.assertFalse(self.state(backup)["full_stock_verified"])
        restore_dir = guard.restore(self.fake, self.stock, backup)
        self.assertTrue(self.state(restore_dir)["full_stock_verified"])
        self.assertEqual(self.fake.flash, self.stock)
        self.assertEqual((backup / "manifest.json").read_bytes(), before)
        second = self.trial()
        self.assertNotEqual(second, backup)
        self.assertEqual((backup / "manifest.json").read_bytes(), before)

    def test_short_full_read_and_restore_final_compare_fail_closed(self):
        self.fake.on_read = lambda address, size: b"\xff" if address == 0 else None
        with self.assertRaisesRegex(RuntimeError, "Short read"):
            self.trial()
        self.assertEqual(self.fake.writes, [])
        self.fake.on_read = None
        backup = self.trial()
        self.fake.faults[4] = ("outside", guard.FLASH_SIZE - 1)
        with self.assertRaises(guard.OperationFailed) as caught:
            guard.restore(self.fake, self.stock, backup)
        self.assertFalse(self.state(caught.exception.journal.directory)["full_stock_verified"])

    def test_version_pin_fails_before_serial_and_has_verified_instance_retry_api(self):
        with mock.patch.object(guard.esptool, "__version__", "5.6.0"):
            with self.assertRaisesRegex(RuntimeError, "esptool==5.7.0"):
                guard.connect("NEVER-A-REAL-PORT")
        guard.serial.serial_for_url.assert_not_called()
        self.assertEqual(guard.ESPLoader.WRITE_FLASH_ATTEMPTS, 2)
        guard.disable_retries(self.fake)
        self.assertEqual(self.fake.WRITE_FLASH_ATTEMPTS, 1)
        self.assertEqual(guard.ESPLoader.WRITE_FLASH_ATTEMPTS, 2)

    def test_actual_esptool_serialfailure_never_reconnects_or_retries(self):
        guard.disable_retries(self.fake)
        self.fake.flash_defl_begin = mock.Mock(side_effect=SerialException("synthetic disconnect"))
        with self.assertRaises(SerialException):
            REAL_WRITE_FLASH(self.fake, [(guard.SELECT, b"\xff" * guard.SECTOR)], compress=True, no_progress=True)
        self.assertEqual(self.fake.flash_defl_begin.call_count, 1)
        self.assertEqual(self.fake._port.close_calls, 0)
        self.assertEqual(self.fake._port.open_calls, 0)

    def test_actual_esptool_success_finishes_with_reboot_false(self):
        guard.disable_retries(self.fake)
        data = b"\xff" * guard.SECTOR
        self.fake.flash_defl_begin = mock.Mock()
        self.fake.flash_defl_block = mock.Mock()
        self.fake.flash_defl_finish = mock.Mock()
        self.fake.flash_md5sum = mock.Mock(return_value=hashlib.md5(data).hexdigest())
        REAL_WRITE_FLASH(self.fake, [(guard.SELECT, data)], compress=True, no_progress=True)
        self.assertEqual(self.fake.flash_defl_begin.call_count, 1)
        self.assertFalse(self.fake.flash_defl_finish.call_args.kwargs["reboot"])
        self.assertEqual(self.fake._port.open_calls, 0)

    def test_detection_and_identity_errors_close_owned_port(self):
        for error in (RuntimeError("detection failed"), KeyboardInterrupt("detection interrupted")):
            port = FakePort()
            with mock.patch.object(guard.serial, "serial_for_url", return_value=port), \
                    mock.patch.object(guard.cmds, "detect_chip", side_effect=error):
                with self.assertRaises(type(error)):
                    guard.connect("FAKE")
            self.assertTrue(port.closed)
        for wrong in ("mac", "flash", "security"):
            port = FakePort()
            fake = FakeDevice(self.stock)
            fake._port = port
            if wrong == "mac":
                fake.read_mac = lambda: (0,) * 6
            elif wrong == "flash":
                fake.flash_id = lambda: 0
            else:
                fake.get_secure_boot_enabled = lambda: True
            with mock.patch.object(guard.serial, "serial_for_url", return_value=port), \
                    mock.patch.object(guard.cmds, "detect_chip", return_value=fake):
                with self.assertRaises(RuntimeError):
                    guard.connect("FAKE")
            self.assertTrue(port.closed)
            self.assertEqual(fake.writes, [])

    def test_connection_no_reset_and_interrupt_before_baud_always_closes(self):
        port = FakePort()
        self.fake._port = port
        with mock.patch.object(guard.serial, "serial_for_url", return_value=port), \
                mock.patch.object(guard.cmds, "detect_chip", return_value=self.fake) as detect:
            connected = guard.connect("FAKE")
            self.assertIs(connected, self.fake)
            self.assertEqual(detect.call_args.kwargs["connect_mode"], "no-reset")
            self.assertIs(detect.call_args.args[0], port)
        for error in (RuntimeError("gpio failed"), KeyboardInterrupt("gpio interrupted")):
            self.fake._port = FakePort()
            self.fake.gpio_error = error
            with mock.patch.object(guard, "connect", return_value=self.fake):
                with self.assertRaises(type(error)):
                    with guard.device_session("FAKE"):
                        self.fail("must not enter operation")
            self.assertTrue(self.fake._port.closed)
        self.fake.gpio_error = None
        self.fake._port = FakePort()
        self.fake.baud_error = RuntimeError("baud switch failed")
        with mock.patch.object(guard, "connect", return_value=self.fake):
            with self.assertRaisesRegex(RuntimeError, "baud switch failed"):
                with guard.device_session("FAKE"):
                    self.fail("must not enter operation")
        self.assertTrue(self.fake._port.closed)
        self.assertIn(("baud", 115200), self.fake.events)

    def test_cleanup_error_retains_operation_error_and_closes(self):
        self.fake._port = mock.Mock()
        original = RuntimeError("original operation error")
        self.fake.change_baud = mock.Mock(side_effect=[None, RuntimeError("baud cleanup error")])
        with mock.patch.object(guard, "connect", return_value=self.fake):
            with self.assertRaisesRegex(RuntimeError, "original operation error") as caught:
                with guard.device_session("FAKE"):
                    raise original
        self.assertIs(caught.exception, original)
        self.fake._port.close.assert_called_once()
        self.assertIn("baud cleanup error", str(original.__notes__))

    def test_offline_build_release_allowlist_manifest_integrity_and_unique_generations(self):
        build = self.build()
        (build / "bootloader.bin").write_bytes(b"NEVER EXPORT")
        (build / "flash_args").write_text("NEVER EXPORT")
        artifacts = guard.load_artifacts(self.stock, build_dir=build)
        first = ota_release.package(self.stock, artifacts, self.root)
        second = ota_release.package(self.stock, artifacts, self.root)
        self.assertNotEqual(first.parent, second.parent)
        self.assertEqual({p.name for p in first.parent.iterdir()}, set(guard.ARTIFACT_NAMES.values()) | {"manifest.json"})
        checked = guard.load_artifacts(self.stock, manifest_path=first)
        self.assertEqual(checked.payload, self.payload)
        manifest = json.loads(first.read_text())
        manifest["approved_ranges"][0]["length"] += guard.SECTOR
        first.write_bytes(guard.json_bytes(manifest))
        with self.assertRaisesRegex(RuntimeError, "approved ranges mismatch"):
            guard.load_artifacts(self.stock, manifest_path=first)
        manifest["artifacts"]["image"]["file"] = "../bootloader.bin"
        first.write_bytes(guard.json_bytes(manifest))
        with self.assertRaisesRegex(RuntimeError, "fixed local artifact names"):
            guard.load_artifacts(self.stock, manifest_path=first)
        (second.parent / "daikin_air_ble.bin").write_bytes(b"damaged")
        with self.assertRaisesRegex(RuntimeError, "artifact mismatch"):
            guard.load_artifacts(self.stock, manifest_path=second)
        guard.serial.serial_for_url.assert_not_called()

    def test_offline_cli_check_and_release_never_open_serial(self):
        build = self.build()
        with mock.patch.object(guard, "stock_data", return_value=self.stock):
            self.assertEqual(guard.main(["check", "--build-dir", str(build)]), 0)
            self.assertEqual(ota_release.main(["check", "--build-dir", str(build)]), 0)
            self.assertEqual(ota_release.main(["package", "--build-dir", str(build), "--output-root", str(self.root)]), 0)
        guard.serial.serial_for_url.assert_not_called()
        guard.cmds.detect_chip.assert_not_called()


if __name__ == "__main__":
    unittest.main()
