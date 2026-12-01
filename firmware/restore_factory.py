"""Factory restore of non-bootloader regions; reuses guarded connection checks.

Writes factory bytes only to NVS, the writable otadata sector and both OTA slots so the
full chip equals the factory backup again. Bootloader, partition table, phy_init, the
factory otadata sector and the tail are left untouched (already factory).

Usage:
  python restore_factory.py --port COMx --stock factory-backup.bin --stock-sha256 <sha256>
"""
import argparse
import tempfile
from pathlib import Path

import ota_trial as g
from esptool import cmds

# (start, end) regions restored to factory; each size is a multiple of the stub block
# size or compressible, so an uncompressed fallback cannot spill into a neighbours.
REGIONS = [(0x9000, 0xD000), (0xE000, 0xF000), (0x10000, 0x310000)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--backup-root", type=Path, help="Directory for the restore archive (default: cwd)")
    g.add_stock_arguments(parser)
    args = parser.parse_args(argv)
    g.configure_session(args)
    stock = g.stock_data()
    out = Path(tempfile.mkdtemp(prefix="daikin-factory-restore-", dir=args.backup_root or g.ROOT))
    with g.device_session(args.port) as esp:
        g.disable_retries(esp)
        current = g.read(esp, 0, g.FLASH_SIZE)
        g.save(out / "pre-restore-full.bin", current)
        print(f"Pre-restore full SHA-256 {g.sha256(current)}")
        for start, end in REGIONS:
            data = stock[start:end]
            g.check_serialization(esp, data)
            cmds.write_flash(esp, [(start, data)], flash_freq="keep", flash_mode="keep",
                             flash_size="keep", compress=True, erase_all=False, encrypt=False,
                             force=False, skip_flashed=False, no_progress=True)
            observed = g.read(esp, start, len(data))
            g.require(observed == data, f"Factory restore verify failed at 0x{start:x}")
            print(f"Restored 0x{start:x}-0x{end - 1:x}: SHA-256 {g.sha256(data)}")
        final = g.read(esp, 0, g.FLASH_SIZE)
        g.require(final == stock, "Full chip does not equal factory after restore")
        g.save(out / "post-restore-full.bin", final)
        g.save_json(out / "manifest.json", {
            "schema": "daikin-factory-restore-v1", "action": "factory-restore",
            "created_utc": g.utc_now(), "tools": g.tools(), "device_mac": list(g.DEVICE_MAC),
            "flash_id": "0x164020", "flash_length": g.FLASH_SIZE,
            "pre_sha256": g.sha256(current), "post_sha256": g.sha256(final),
            "stock_sha256": g.STOCK_SHA256,
            "restored_regions": [{"address": s, "length": e - s} for s, e in REGIONS],
            "untouched": ["bootloader", "partition-table", "otadata-d000", "phy_init", "tail"],
        })
    print(f"Post-restore full SHA-256 {g.sha256(final)} == factory {g.STOCK_SHA256}")
    print(f"Factory restore verified: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())