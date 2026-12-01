"""Bounded guarded flash into ota_1 + otadata-e000 only, for boards already running
custom firmware (no full factory preflight required).

Reuses every guarded connection/write safety check from ota_trial. Unlike trial(), the
preflight does NOT require a full factory chip: the board may legitimately run a previous
custom image in ota_1 with NVS/ota_0 residual. Instead it proves the never-write regions
are intact, then builds expected = current with ONLY ota_1 and the e000 selector replaced,
and verify_full guarantees every other byte is unchanged. No reset, no factory restore,
no NVS/ota_0 write. On any verification failure it stops and reports without retrying or
overwriting.

Usage:
  python flash_bounded.py --port COMx --manifest <release>/manifest.json \
      --expected-sha256 <image sha256> --stock factory-backup.bin --stock-sha256 <sha256>
  # or with a build directory / explicit image instead of a release manifest:
  python flash_bounded.py --port COMx --image <app.bin> --build-dir <idf build> \
      --expected-sha256 <image sha256> --stock factory-backup.bin --stock-sha256 <sha256>
"""
import argparse
import struct
import tempfile
from pathlib import Path

import ota_trial as g
from esptool import cmds

# Regions that must never change and must still equal factory.
NEVER_WRITE_FACTORY = [(0x0, 0x8000), (0x8000, 0x9000), (0xF000, 0x10000), (0x310000, 0x400000)]


def seq_of(sector):
    value = struct.unpack_from("<I", sector, 0)[0]
    return None if value == 0xFFFFFFFF else value


def slot_of(seq):
    return (seq - 1) % 2  # 0 -> ota_0, 1 -> ota_1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--expected-sha256", required=True, help="Exact SHA-256 of the release app image")
    parser.add_argument("--backup-root", type=Path, help="Directory for the flash archive (default: cwd)")
    g.add_artifact_arguments(parser)
    g.add_stock_arguments(parser)
    args = parser.parse_args(argv)
    g.configure_session(args)
    stock = g.stock_data()
    artifacts = g.load_artifacts(stock, args.build_dir, args.image, args.manifest)
    g.require(g.sha256(artifacts.image) == args.expected_sha256,
              "Release image SHA does not match --expected-sha256")
    payload = artifacts.payload
    length = len(payload)
    image_len = len(artifacts.image)
    g.approved_ranges(length)
    out = Path(tempfile.mkdtemp(prefix="daikin-bounded-flash-", dir=args.backup_root or g.ROOT))
    with g.device_session(args.port) as esp:
        g.disable_retries(esp)
        current = g.read(esp, 0, g.FLASH_SIZE)
        g.save(out / "pre-flash-full.bin", current)
        print(f"Preflight full SHA-256 {g.sha256(current)}")
        # Never-write regions must still be factory byte-for-byte.
        for start, end in NEVER_WRITE_FACTORY:
            g.require(current[start:end] == stock[start:end],
                      f"Never-write region 0x{start:x}-0x{end - 1:x} differs from factory; nothing written")
        d000 = current[0xD000:0xE000]
        e000 = current[0xE000:0xF000]
        seq_d, seq_e = seq_of(d000), seq_of(e000)
        valid = [s for s in (seq_d, seq_e) if s is not None]
        max_seq = max(valid) if valid else 0
        next_seq = max_seq + 1
        while slot_of(next_seq) != 1:
            next_seq += 1
        print(f"otadata d000 seq={seq_d} e000 seq={seq_e}; current ota_1 image SHA "
              f"{g.sha256(current[g.SLOT:g.SLOT + image_len])}")
        print(f"NVS SHA {g.sha256(current[0x9000:0xD000])}; ota_0 SHA {g.sha256(current[0x10000:0x190000])}")
        print(f"New selector seq={next_seq} -> ota_1 (incremented from {max_seq})")
        # Archive the exact bytes being replaced, for rollback authority.
        previous_app = current[g.SLOT:g.SLOT + length]
        g.save(out / "restore-ota1.bin", previous_app)
        g.save(out / "restore-otadata-sector-e000.bin", e000)
        new_selector = g.ota_record(next_seq)
        expected = bytearray(current)
        expected[g.SLOT:g.SLOT + length] = payload
        expected[g.SELECT:g.SELECT + g.SECTOR] = new_selector
        expected = bytes(expected)
        manifest = g.operation_manifest("bounded-flash", stock, current, length, expected)
        manifest["release"] = artifacts.release_manifest()
        manifest["image_length"] = image_len
        manifest["image_sha256"] = g.sha256(artifacts.image)
        manifest["selector_seq"] = {"previous_max": max_seq, "new": next_seq, "slot": "ota_1"}
        manifest["backups"] = {
            "restore-ota1.bin": {"length": length, "sha256": g.sha256(previous_app)},
            "restore-otadata-sector-e000.bin": {"length": g.SECTOR, "sha256": g.sha256(e000)},
        }
        manifest["never_write_factory"] = [{"address": s, "length": e - s} for s, e in NEVER_WRITE_FACTORY]
        journal = g.Journal(out, manifest)
        print(f"Backups and immutable manifest saved to {out}")
        try:
            journal.state["status"] = "bounded_flash_in_progress"
            journal.flush()
            # Full chip must be unchanged since the preflight read before the first write.
            g.require(g.read(esp, 0, g.FLASH_SIZE) == current,
                      "Flash changed during backup preparation; nothing written")
            g.write_checked(esp, g.SLOT, payload, coverage=length, journal=journal, phase="bounded-app")
            g.require(g.read(esp, 0xD000, g.SECTOR) == d000,
                      "Factory otadata sector d000 changed before activation")
            g.write_checked(esp, g.SELECT, new_selector, coverage=length, journal=journal, phase="bounded-selector")
            # Proves ONLY ota_1 + e000 changed; every other byte equals the preflight read.
            g.verify_full(esp, expected, journal)
            journal.state["status"] = "bounded_flash_verified"
            journal.flush()
        except g.HANDLED as error:
            journal.state["original_error"] = g.error_info(error)
            journal.state["status"] = "bounded_flash_failed"
            journal.best_effort_flush()
            raise  # Stop honestly; no auto-rollback, no retry, no overwrite.
        # Independent fresh readback verification.
        img = g.read(esp, g.SLOT, image_len)
        g.require(g.sha256(img) == args.expected_sha256, "Readback ota_1 image SHA mismatch")
        pad = g.read(esp, g.SLOT, length)
        g.require(pad == payload, "Readback ota_1 padded region mismatch")
        sel = g.read(esp, g.SELECT, g.SECTOR)
        g.require(sel == new_selector and seq_of(sel) == next_seq and slot_of(next_seq) == 1,
                  "Readback selector mismatch")
        g.require(g.read(esp, 0xD000, g.SECTOR) == d000, "Readback factory otadata d000 changed")
        final = g.read(esp, 0, g.FLASH_SIZE)
        g.require(final == expected, "Final full chip differs from expected (only ota_1+e000 may change)")
        g.save(out / "post-flash-full.bin", final)
        print(f"Readback ota_1 image ({image_len} B) SHA-256 {g.sha256(img)} == expected")
        print(f"Readback e000 seq={seq_of(sel)} selects ota_1; d000 seq={seq_of(g.read(esp, 0xD000, g.SECTOR))} unchanged")
        print(f"Post-flash full SHA-256 {g.sha256(final)}")
    print("Verified: only ota_1[0x190000] + otadata[0xe000] written; all other regions byte-identical.")
    print("Next normal boot selects ota_1. No reset performed.")
    print(f"Guarded bounded flash archive: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())