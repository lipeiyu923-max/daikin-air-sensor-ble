"""One-shot, no-reset, backup-bounded OTA trial; check is entirely offline.

Session-specific values (factory backup path/digest, board MAC) are supplied via
--stock/--stock-sha256/--mac or by editing the constants below. Without them the
tool fails closed before any write.
"""
import argparse
import binascii
from contextlib import contextmanager
from dataclasses import dataclass, field
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import platform
import struct
import sys
import tempfile
import zlib

import esptool
from esptool import cmds
from esptool.bin_image import LoadFirmwareImage
from esptool.loader import ESPLoader
import serial

ROOT = Path.cwd()
# Supply your own factory full-chip backup and its digest (--stock/--stock-sha256).
STOCK = ROOT / "factory-backup.bin"
STOCK_SHA256 = ""
ESPTOOL_VERSION = "5.7.0"
TOOL_VERSION = "r9-r10-1"
FLASH_SIZE = 0x400000
SECTOR = 0x1000
PARTITION = 0x8000
SELECT = 0xE000
SLOT = 0x190000
SLOT_SIZE = 0x180000
# Optional board pinning (--mac AA:BB:CC:DD:EE:FF); None = accept and record the detected MAC.
DEVICE_MAC = None
ARTIFACT_NAMES = {
    "image": "daikin_air_ble.bin", "config": "sdkconfig",
    "generated_config": "sdkconfig.json", "partition": "partition-table.bin",
}
EXPECTED_CONFIG = {
    "IDF_TARGET": "esp32", "ESPTOOLPY_FLASHSIZE": "4MB",
    "ESPTOOLPY_FLASHMODE": "dio", "ESPTOOLPY_FLASHFREQ": "40m",
    "PARTITION_TABLE_CUSTOM": True, "PARTITION_TABLE_OFFSET": PARTITION,
    "PARTITION_TABLE_MD5": True,
    "BT_NIMBLE_ROLE_PERIPHERAL": True, "BT_NIMBLE_MAX_CONNECTIONS": 1,
    "ESP_SYSTEM_ESP32_SRAM1_REGION_AS_IRAM": False,
    "ESP_PHY_CALIBRATION_AND_DATA_STORAGE": False, "BT_NIMBLE_NVS_PERSIST": False,
}
HANDLED = (Exception, KeyboardInterrupt)


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def tools():
    return {"ota_trial": TOOL_VERSION, "esptool": esptool.__version__,
            "python": platform.python_version(), "pyserial": serial.VERSION}


def check_tool_version():
    require(esptool.__version__ == ESPTOOL_VERSION,
            f"esptool=={ESPTOOL_VERSION} required; found {esptool.__version__}")
    require(hasattr(ESPLoader, "WRITE_FLASH_ATTEMPTS"), "Unsupported esptool write retry API")


def disable_retries(esp):
    check_tool_version()
    require(esp.IS_STUB and hasattr(esp, "WRITE_FLASH_ATTEMPTS"), "Verified stub loader required")
    # This instance attribute disables esptool's implicit reconnect/reset path.
    esp.WRITE_FLASH_ATTEMPTS = 1
    require(esp.WRITE_FLASH_ATTEMPTS == 1, "Could not disable implicit flash retries")


def ota_record(sequence):
    sequence_bytes = struct.pack("<I", sequence)
    crc = binascii.crc32(sequence_bytes, 0xFFFFFFFF)
    record = struct.pack("<I20sII", sequence, b"\xff" * 20, 2, crc)
    return record.ljust(SECTOR, b"\xff")


def validate_stock(stock):
    require(len(stock) == FLASH_SIZE and sha256(stock) == STOCK_SHA256, "Factory backup mismatch")
    require(stock[0xD000:0xD020] == ota_record(1)[:32], "Unexpected original OTA selection record")
    require(stock[SELECT:SELECT + SECTOR] == b"\xff" * SECTOR, "Alternate OTA sector not erased")


def stock_data():
    stock = STOCK.read_bytes()
    validate_stock(stock)
    return stock


def approved_ranges(length):
    require(type(length) is int and 0 < length <= SLOT_SIZE and length % SECTOR == 0,
            "Invalid padded target length")
    return [{"address": SLOT, "length": length}, {"address": SELECT, "length": SECTOR}]


def parse_config(data):
    result = {}
    for line in data.decode("utf-8").splitlines():
        # Deprecated aliases are not emitted in ESP-IDF's generated JSON.
        if line == "# Deprecated options for backward compatibility":
            break
        if line.startswith("# CONFIG_") and line.endswith(" is not set"):
            key, value = line[9:-11], False
        elif line.startswith("CONFIG_") and "=" in line:
            key, value = line[7:].split("=", 1)
            if value in ("y", "n"):
                value = value == "y"
            elif value.startswith('"'):
                value = json.loads(value)
            else:
                value = int(value, 0)
        else:
            continue
        require(key not in result, f"Duplicate sdkconfig key: {key}")
        result[key] = value
    return result


def validate_partition(data, stock):
    require(len(data) == 0xC00 and data.ljust(SECTOR, b"\xff") == stock[PARTITION:PARTITION + SECTOR],
            "Partition table differs from full factory partition sector")
    expected = [(1, 2, 0x9000, 0x4000, b"nvs"), (1, 0, 0xD000, 0x2000, b"otadata"),
                (1, 1, 0xF000, 0x1000, b"phy_init"),
                (0, 0x10, 0x10000, SLOT_SIZE, b"ota_0"),
                (0, 0x11, SLOT, SLOT_SIZE, b"ota_1")]
    for index, entry in enumerate(expected):
        magic, kind, subtype, offset, size, label, flags = struct.unpack_from("<HBBII16sI", data, index * 32)
        require(magic == 0x50AA and flags == 0 and
                (kind, subtype, offset, size, label.rstrip(b"\x00")) == entry,
                "Factory partition layout is incompatible with approved ranges")
    require(data[160:176] == b"\xeb\xeb" + b"\xff" * 14
            and data[176:192] == hashlib.md5(data[:160]).digest()
            and data[192:] == b"\xff" * (len(data) - 192), "Invalid partition table MD5 or extra partitions")


def validate_artifacts(files, stock):
    validate_stock(stock)
    data = files["image"]
    require(24 <= len(data) <= SLOT_SIZE and data[0] == 0xE9, "Invalid image or image does not fit ota_1")
    require(struct.unpack_from("<H", data, 12)[0] == 0, "Image is not for classic ESP32")
    require(data[23] == 1, "Appended ESP32 image digest required")
    img = LoadFirmwareImage("esp32", data)
    require(img.checksum == img.calculate_checksum() and img.stored_digest is not None
            and img.stored_digest == img.calc_digest, "Invalid ESP32 image checksum or digest")
    require(img.data_length + 32 == len(data), "Unexpected bytes after the ESP32 image digest")
    require(data[2:4] == stock[0x1002:0x1004] == bytes((2, 0x20)),
            "Stock and trial flash header settings differ (DIO/40MHz/4MB required)")
    config = parse_config(files["config"])
    generated = json.loads(files["generated_config"].decode("utf-8"))
    require(isinstance(generated, dict) and config.keys() == generated.keys()
            and all(type(value) is type(generated[key]) and value == generated[key]
                    for key, value in config.items()), "sdkconfig and generated sdkconfig.json differ")
    require(all(key in config and type(config[key]) is type(value) and config[key] == value
                for key, value in EXPECTED_CONFIG.items()), "Unexpected trial build configuration")
    validate_partition(files["partition"], stock)
    size = (len(data) + SECTOR - 1) // SECTOR * SECTOR
    approved_ranges(size)
    return data.ljust(size, b"\xff")


def descriptors(files):
    return {key: {"file": ARTIFACT_NAMES[key], "length": len(data), "sha256": sha256(data)}
            for key, data in files.items()}


@dataclass
class Artifacts:
    files: dict
    payload: bytes
    source: str
    build_info: dict = field(default_factory=dict)

    @property
    def image(self):
        return self.files["image"]

    def release_manifest(self):
        return {"schema": "daikin-guarded-release-v1", "created_utc": utc_now(),
                "source": self.source, "stock_sha256": STOCK_SHA256,
                "flash_length": FLASH_SIZE, "artifacts": descriptors(self.files),
                "padded_length": len(self.payload), "payload_sha256": sha256(self.payload),
                "approved_ranges": approved_ranges(len(self.payload)), "tools": tools(),
                "build_info": self.build_info}


def load_artifacts(stock, build_dir=None, image_path=None, manifest_path=None):
    check_tool_version()
    require(not (manifest_path and (build_dir or image_path)),
            "--manifest cannot be combined with --build-dir or --image")
    if manifest_path:
        manifest_path = Path(manifest_path).resolve()
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        require(manifest.get("schema") == "daikin-guarded-release-v1"
                and manifest.get("stock_sha256") == STOCK_SHA256
                and manifest.get("flash_length") == FLASH_SIZE
                and manifest.get("tools", {}).get("esptool") == ESPTOOL_VERSION,
                "Invalid guarded release manifest")
        entries = manifest.get("artifacts", {})
        require(set(entries) == set(ARTIFACT_NAMES), "Release artifact set differs from guarded allowlist")
        files = {}
        for key, name in ARTIFACT_NAMES.items():
            info = entries[key]
            require(info.get("file") == name, "Release paths must be the fixed local artifact names")
            data = (manifest_path.parent / name).read_bytes()
            require(info.get("length") == len(data) and info.get("sha256") == sha256(data),
                    f"Release artifact mismatch: {name}")
            files[key] = data
        payload = validate_artifacts(files, stock)
        require(manifest.get("padded_length") == len(payload)
                and manifest.get("payload_sha256") == sha256(payload)
                and manifest.get("approved_ranges") == approved_ranges(len(payload)),
                "Release padded length, digest or approved ranges mismatch")
        build_info = manifest.get("build_info", {})
        require(isinstance(build_info, dict), "Invalid release build metadata")
        return Artifacts(files, payload, str(manifest_path), build_info)
    require(build_dir is not None or image_path is not None,
            "Provide an explicit --build-dir, --image or --manifest")
    build_dir = Path(build_dir).resolve() if build_dir is not None else Path(image_path).resolve().parent
    paths = {"image": Path(image_path).resolve() if image_path else build_dir / ARTIFACT_NAMES["image"],
             "config": build_dir / "sdkconfig", "generated_config": build_dir / "config/sdkconfig.json",
             "partition": build_dir / "partition_table/partition-table.bin"}
    files = {key: path.read_bytes() for key, path in paths.items()}
    return Artifacts(files, validate_artifacts(files, stock), str(build_dir))


def check_image(path, stock, build_dir=None):
    artifacts = load_artifacts(stock, build_dir=build_dir, image_path=path)
    return artifacts.image, artifacts.payload


def check_expected_sha(image, expected):
    require(isinstance(expected, str) and len(expected) == 64 and expected == sha256(image),
            "Provide the exact SHA-256 printed by the offline check")


def connect(port):
    check_tool_version()
    # Retain ownership so detection failures cannot leak an open port.
    handle = serial.serial_for_url(port, exclusive=True, do_not_open=True)
    try:
        handle.rts = False
        handle.dtr = False
        handle.open()
        esp = cmds.detect_chip(handle, connect_mode="no-reset", connect_attempts=2)
        require(esp.CHIP_NAME == "ESP32", "Wrong chip; nothing written")
        mac = tuple(esp.read_mac())
        global DEVICE_MAC
        if DEVICE_MAC is None:
            DEVICE_MAC = mac  # Record the detected board in operation manifests.
            print(f"Detected board MAC {':'.join(f'{b:02X}' for b in mac)} (not pinned)")
        else:
            require(mac == DEVICE_MAC, "Wrong board; nothing written")
        require(not esp.secure_download_mode and not esp.get_secure_boot_enabled()
                and not esp.get_flash_encryption_enabled(), "Board security settings are unexpected")
        esp = esp.run_stub()
        disable_retries(esp)
        cmds.attach_flash(esp)
        require(esp.flash_id() & 0xFFFFFF == 0x164020, "Unexpected flash device")
        return esp
    except HANDLED as error:
        try:
            handle.close()
        except HANDLED as cleanup:
            error.add_note(f"Port close also failed: {cleanup!r}")
        raise


@contextmanager
def device_session(port):
    esp = connect(port)
    original = None
    baud_attempted = False
    try:
        gpio = esp.read_reg(0x3FF4403C)
        print(f"Live GPIO0 level: {gpio & 1}")
        baud_attempted = True
        esp.change_baud(460800)
        yield esp
    except HANDLED as error:
        original = error
        raise
    finally:
        errors = []
        if baud_attempted:
            try:
                esp.change_baud(115200)
            except HANDLED as error:
                errors.append(error)
        try:
            esp._port.close()
        except HANDLED as error:
            errors.append(error)
        if errors:
            if original is not None:
                original.add_note(f"Connection cleanup errors: {errors!r}")
                if isinstance(original, OperationFailed):
                    original.journal.state["cleanup_errors"] = [error_info(e) for e in errors]
                    original.journal.best_effort_flush()
            else:
                raise RuntimeError(f"Connection cleanup failed (no reset requested): {errors!r}") from errors[0]


def read(esp, address, size):
    require(type(address) is int and type(size) is int and 0 <= address < FLASH_SIZE
            and 0 < size <= FLASH_SIZE - address, "Read outside 4 MiB Flash")
    result = cmds.read_flash(esp, address, size, no_progress=True)
    require(len(result) == size, f"Short read at 0x{address:x}")
    return bytes(result)


def compare_outside(current, stock, ranges):
    require(len(current) == len(stock) == FLASH_SIZE, "Full 4 MiB comparison required")
    offset = 0
    for item in sorted(ranges, key=lambda r: r["address"]):
        start, length = item["address"], item["length"]
        require(start >= offset and start + length <= FLASH_SIZE, "Invalid comparison ranges")
        require(current[offset:start] == stock[offset:start],
                f"Unknown Flash difference outside backup coverage in [0x{offset:x}, 0x{start:x}); nothing written")
        offset = start + length
    require(current[offset:] == stock[offset:],
            f"Unknown Flash difference outside backup coverage in [0x{offset:x}, 0x{FLASH_SIZE:x}); nothing written")


def fsync_directory(path):
    # Windows lacks directory fsync; file fsync and reread remain mandatory.
    if os.name != "nt":
        fd = os.open(str(path), os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


def save(path, data):
    with path.open("xb") as handle:
        handle.write(data)
        handle.flush()
        os.fsync(handle.fileno())
    fsync_directory(path.parent)
    require(path.read_bytes() == data, f"Backup verification failed: {path}")


def json_bytes(value):
    return (json.dumps(value, indent=2, sort_keys=True) + "\n").encode("utf-8")


def save_json(path, value):
    save(path, json_bytes(value))


def atomic_json(path, value):
    data = json_bytes(value)
    fd, name = tempfile.mkstemp(prefix=".state-", suffix=".tmp", dir=path.parent)
    temporary = Path(name)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        require(temporary.read_bytes() == data, "Journal reread failed before replace")
        os.replace(temporary, path)
        fsync_directory(path.parent)
        require(path.read_bytes() == data, "Journal reread failed after replace")
    finally:
        if temporary.exists():
            temporary.unlink()


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def error_info(error):
    return {"type": type(error).__name__, "message": str(error)}


class Journal:
    def __init__(self, directory, manifest):
        self.directory = directory
        self.state = {"schema": "daikin-operation-state-v1", "action": manifest["action"],
                      "status": "prepared", "original_error": None, "rollback_errors": [],
                      "journal_errors": [], "steps": [], "full_stock_verified": False,
                      "current_sha256": manifest["current_sha256"]}
        save_json(directory / "manifest.json", manifest)
        self.flush()

    def flush(self):
        self.state["updated_utc"] = utc_now()
        atomic_json(self.directory / "state.json", self.state)

    def best_effort_flush(self):
        try:
            self.flush()
        except HANDLED as error:
            self.state["journal_errors"].append(error_info(error))
            print(f"Journal persistence failed at {self.directory}: {error!r}", file=sys.stderr)


class OperationFailed(RuntimeError):
    def __init__(self, original, journal):
        self.original_error = original
        self.rollback_errors = list(journal.state["rollback_errors"])
        self.journal = journal
        self.status = journal.state["status"]
        super().__init__(f"{self.status}; original {type(original).__name__}: {original}; "
                         f"rollback errors: {self.rollback_errors}; journal: {journal.directory}")


def check_serialization(esp, data):
    # Incompressible writes are padded to the stub's 16 KiB block size.
    require(len(zlib.compress(data, 9)) < len(data) or len(data) % esp.FLASH_WRITE_SIZE == 0,
            "esptool uncompressed fallback would grow beyond backup coverage")


def write_checked(esp, address, data, *, coverage, journal, phase):
    allowed = approved_ranges(coverage)
    require(type(address) is int and address % SECTOR == 0 and len(data) % SECTOR == 0,
            "Unaligned write")
    require({"address": address, "length": len(data)} in allowed,
            "Write outside backed-up approved sectors")
    disable_retries(esp)
    check_serialization(esp, data)
    before = read(esp, address, len(data))
    step = {"phase": phase, "address": address, "length": len(data),
            "before_sha256": sha256(before), "intended_sha256": sha256(data),
            "attempted": True, "write_completed": False, "verified": False, "observed_sha256": None}
    journal.state["steps"].append(step)
    # A previous full-read digest cannot describe Flash after a write intent.
    journal.state["current_sha256"] = None
    journal.flush()  # Durable write intent MUST precede even a partially executed write.
    try:
        cmds.write_flash(esp, [(address, data)], flash_freq="keep", flash_mode="keep", flash_size="keep",
                         compress=True, erase_all=False, encrypt=False, force=False,
                         skip_flashed=False, no_progress=True)
        step["write_completed"] = True
        journal.flush()
        observed = read(esp, address, len(data))
        step["observed_sha256"] = sha256(observed)
        require(observed == data, f"Byte-for-byte verification at 0x{address:x} failed")
        step["verified"] = True
        journal.flush()
    except HANDLED as error:
        step["error"] = error_info(error)
        journal.best_effort_flush()
        raise
    print(f"Verified 0x{address:x}-0x{address + len(data) - 1:x}: SHA-256 {sha256(data)}")


def operation_manifest(action, stock, current, length, expected):
    ranges = approved_ranges(length)
    return {"schema": "daikin-guarded-operation-v1", "action": action, "created_utc": utc_now(),
            "tools": tools(), "device_mac": list(DEVICE_MAC), "flash_id": "0x164020",
            "flash_length": FLASH_SIZE, "original_sha256": sha256(stock),
            "current_sha256": sha256(current), "new_sha256": sha256(expected),
            "padded_length": length, "approved_ranges": ranges,
            "range_digests": [dict(item, original_sha256=sha256(stock[item["address"]:item["address"] + item["length"]]),
                                  current_sha256=sha256(current[item["address"]:item["address"] + item["length"]]),
                                  new_sha256=sha256(expected[item["address"]:item["address"] + item["length"]]))
                              for item in ranges]}


def verify_full(esp, expected, journal, *, stock_verified=False):
    current = read(esp, 0, FLASH_SIZE)
    journal.state["current_sha256"] = sha256(current)
    require(current == expected, "Full Flash byte comparison failed")
    journal.state["full_stock_verified"] = stock_verified
    journal.flush()


def rollback_trial(esp, stock, previous, journal):
    attempted = {step["address"] for step in journal.state["steps"]
                 if step["phase"].startswith("trial-") and step["attempted"]}
    ranges = [item for item in approved_ranges(len(previous)) if item["address"] in attempted]
    journal.state["status"] = "rollback_in_progress"
    journal.best_effort_flush()
    try:
        current = read(esp, 0, FLASH_SIZE)
        journal.state["current_sha256"] = sha256(current)
        # Rollback authority covers attempted backed-up regions, never unknown changes.
        compare_outside(current, stock, ranges)
    except HANDLED as error:
        journal.state["rollback_errors"].append(dict(error_info(error), phase="rollback-preflight"))
        journal.state["status"] = "rollback_failed"
        journal.best_effort_flush()
        return
    for address, data, phase in [(SELECT, stock[SELECT:SELECT + SECTOR], "rollback-selector"),
                                 (SLOT, previous, "rollback-app")]:
        if address in attempted:
            try:
                write_checked(esp, address, data, coverage=len(previous), journal=journal, phase=phase)
            except HANDLED as error:
                journal.state["rollback_errors"].append(dict(error_info(error), phase=phase))
                journal.best_effort_flush()
    try:
        verify_full(esp, stock, journal, stock_verified=True)
    except HANDLED as error:
        journal.state["rollback_errors"].append(dict(error_info(error), phase="rollback-full-compare"))
    journal.state["status"] = "rollback_failed" if journal.state["rollback_errors"] else "rolled_back"
    journal.best_effort_flush()
    if journal.state["full_stock_verified"]:
        print("Rollback: all 4 MiB match factory byte-for-byte. No reset performed.")
    else:
        print("Rollback incomplete or unverified; do not boot. Retain rollback files and journal.", file=sys.stderr)


def trial(esp, stock, payload, *, artifacts=None, backup_root=None):
    validate_stock(stock)
    length = len(payload)
    approved_ranges(length)
    if artifacts is not None:
        require(payload == artifacts.payload, "Trial payload differs from checked artifacts")
    current = read(esp, 0, FLASH_SIZE)
    require(current == stock, "Full stock preflight failed; existing trial or unknown sector changes; nothing written")
    previous = current[SLOT:SLOT + length]
    for data in (payload, previous, ota_record(2)):
        check_serialization(esp, data)
    backup = Path(tempfile.mkdtemp(prefix="daikin-ota-trial-", dir=backup_root or ROOT))
    save(backup / "restore-ota1.bin", previous)
    save(backup / "restore-otadata-sector-e000.bin", current[SELECT:SELECT + SECTOR])
    expected = bytearray(stock)
    expected[SLOT:SLOT + length] = payload
    expected[SELECT:SELECT + SECTOR] = ota_record(2)
    manifest = operation_manifest("trial", stock, current, length, expected)
    manifest["backups"] = {
        "restore-ota1.bin": {"length": length, "sha256": sha256(previous)},
        "restore-otadata-sector-e000.bin": {"length": SECTOR, "sha256": sha256(stock[SELECT:SELECT + SECTOR])},
    }
    # Archive every generation independently; never replace an older release or backup.
    if artifacts is not None:
        for key, data in artifacts.files.items():
            save(backup / ARTIFACT_NAMES[key], data)
        manifest["release"] = artifacts.release_manifest()
        manifest["image_length"] = len(artifacts.image)
        manifest["image_sha256"] = sha256(artifacts.image)
    else:
        save(backup / "trial-payload.bin", payload)
        manifest["payload_sha256"] = sha256(payload)
    journal = Journal(backup, manifest)
    print(f"Verified rollback files and immutable manifest saved to {backup}")
    try:
        journal.state["status"] = "trial_in_progress"
        journal.flush()
        # Recheck after durable backup preparation, before the first write.
        require(read(esp, 0, FLASH_SIZE) == stock, "Stock changed during backup preparation; nothing written")
        write_checked(esp, SLOT, payload, coverage=length, journal=journal, phase="trial-app")
        require(read(esp, 0xD000, 2 * SECTOR) == stock[0xD000:0xF000], "OTA metadata changed before activation")
        write_checked(esp, SELECT, ota_record(2), coverage=length, journal=journal, phase="trial-selector")
        verify_full(esp, expected, journal)
        journal.state["status"] = "trial_verified"
        journal.flush()
    except HANDLED as error:
        journal.state["original_error"] = error_info(error)
        journal.best_effort_flush()
        try:
            rollback_trial(esp, stock, previous, journal)
        except HANDLED as rollback_error:
            journal.state["rollback_errors"].append(dict(error_info(rollback_error), phase="rollback-internal"))
            journal.state["status"] = "rollback_failed"
            journal.best_effort_flush()
        raise OperationFailed(error, journal) from error
    print("Verified full Flash: bootloader, partitions, NVS, phy_init and ota_0 are unchanged.")
    print("The next normal boot will select ota_1. No reset performed.")
    return backup


def load_restore(stock, backup):
    validate_stock(stock)
    backup = Path(backup).resolve()
    previous = (backup / "restore-ota1.bin").read_bytes()
    selector = (backup / "restore-otadata-sector-e000.bin").read_bytes()
    ranges = approved_ranges(len(previous))
    require(previous == stock[SLOT:SLOT + len(previous)] and selector == stock[SELECT:SELECT + SECTOR],
            "Rollback files differ from factory backup")
    manifest_path = backup / "manifest.json"
    if manifest_path.exists():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        require(manifest.get("schema") == "daikin-guarded-operation-v1" and manifest.get("action") == "trial"
                and manifest.get("original_sha256") == STOCK_SHA256
                and manifest.get("current_sha256") == STOCK_SHA256
                and manifest.get("flash_length") == FLASH_SIZE
                and manifest.get("padded_length") == len(previous) and manifest.get("approved_ranges") == ranges,
                "Trial manifest does not match backup coverage")
        expected = {"restore-ota1.bin": {"length": len(previous), "sha256": sha256(previous)},
                    "restore-otadata-sector-e000.bin": {"length": SECTOR, "sha256": sha256(selector)}}
        require(manifest.get("backups") == expected, "Backup digests differ from trial manifest")
    # Only actual backup length grants restoration authority.
    return previous, selector


def restore(esp, stock, backup):
    backup = Path(backup).resolve()
    previous, selector = load_restore(stock, backup)
    current = read(esp, 0, FLASH_SIZE)
    compare_outside(current, stock, approved_ranges(len(previous)))
    for data in (previous, selector):
        check_serialization(esp, data)
    directory = Path(tempfile.mkdtemp(prefix="restore-", dir=backup))
    manifest = operation_manifest("restore", stock, current, len(previous), stock)
    manifest["backup_directory"] = str(backup)
    journal = Journal(directory, manifest)
    try:
        journal.state["status"] = "restore_in_progress"
        journal.flush()
        # Allow arbitrary partial writes INSIDE the backup coverage, not beyond it.
        compare_outside(read(esp, 0, FLASH_SIZE), stock, approved_ranges(len(previous)))
        write_checked(esp, SELECT, selector, coverage=len(previous), journal=journal, phase="restore-selector")
        write_checked(esp, SLOT, previous, coverage=len(previous), journal=journal, phase="restore-app")
        verify_full(esp, stock, journal, stock_verified=True)
        journal.state["status"] = "restored"
        journal.flush()
    except HANDLED as error:
        journal.state["original_error"] = error_info(error)
        journal.state["status"] = "restore_failed"
        journal.best_effort_flush()
        # A subsequent explicit restore must pass a fresh full-device preflight.
        raise OperationFailed(error, journal) from error
    print("All 4 MiB restored byte-for-byte. The next normal boot will select ota_0. No reset performed.")
    return directory


def add_artifact_arguments(parser):
    parser.add_argument("--build-dir", type=Path, help="Explicit reviewed build directory")
    parser.add_argument("--image", type=Path, help="App image; companions come from --build-dir")
    parser.add_argument("--manifest", type=Path, help="Offline guarded release manifest (instead of build/image)")


def add_stock_arguments(parser):
    parser.add_argument("--stock", type=Path, help="Factory full-chip backup (4 MiB)")
    parser.add_argument("--stock-sha256", help="Exact SHA-256 of the factory backup")
    parser.add_argument("--mac", help="Pin the board MAC, e.g. AA:BB:CC:DD:EE:FF")
    parser.add_argument("--backup-root", type=Path, help="Directory for rollback archives (default: cwd)")


def configure_session(args):
    global STOCK, STOCK_SHA256, DEVICE_MAC
    require(bool(args.stock) == bool(args.stock_sha256), "--stock and --stock-sha256 must be given together")
    if args.stock:
        STOCK = Path(args.stock).resolve()
        STOCK_SHA256 = args.stock_sha256
    if args.mac:
        DEVICE_MAC = tuple(int(part, 16) for part in args.mac.split(":"))
        require(len(DEVICE_MAC) == 6, "--mac must have six hex octets")


def print_check(artifacts):
    print(f"App {len(artifacts.image):,} B, scheduled sectors {len(artifacts.payload):,} B, SHA-256 {sha256(artifacts.image)}")
    print(f"Approved write ranges: [0x{SLOT:x}, 0x{SLOT + len(artifacts.payload):x}), [0x{SELECT:x}, 0x{SELECT + SECTOR:x})")
    print(f"Checked image, generated configuration and factory partition sector; esptool {ESPTOOL_VERSION}.")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("check", "trial", "restore"))
    parser.add_argument("--port", help="Serial port (required for trial/restore)")
    parser.add_argument("--expected-sha256")
    parser.add_argument("--rollback-dir", type=Path)
    add_artifact_arguments(parser)
    add_stock_arguments(parser)
    args = parser.parse_args(argv)
    try:
        check_tool_version()
        configure_session(args)
        stock = stock_data()
        if args.action != "restore":
            artifacts = load_artifacts(stock, args.build_dir, args.image, args.manifest)
            print_check(artifacts)
            if args.action == "check":
                return 0
            check_expected_sha(artifacts.image, args.expected_sha256)
        else:
            require(args.rollback_dir is not None, "Provide the verified trial rollback directory")
            require(not (args.build_dir or args.image or args.manifest), "Restore uses only original backup coverage")
            load_restore(stock, args.rollback_dir)  # Reject malformed backups BEFORE opening a port.
        require(args.port is not None, "Provide --port for device operations")
        with device_session(args.port) as esp:
            if args.action == "trial":
                trial(esp, stock, artifacts.payload, artifacts=artifacts, backup_root=args.backup_root)
            else:
                restore(esp, stock, args.rollback_dir)
        return 0
    except HANDLED as error:
        print(f"Guarded operation failed: {error}", file=sys.stderr)
        for note in getattr(error, "__notes__", []):
            print(note, file=sys.stderr)
        interrupted = isinstance(error, KeyboardInterrupt) or (
            isinstance(error, OperationFailed) and isinstance(error.original_error, KeyboardInterrupt))
        return 130 if interrupted else 2


if __name__ == "__main__":
    sys.exit(main())
