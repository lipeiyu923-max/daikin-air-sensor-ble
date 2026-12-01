"""Offline otadata selector generator for manual (unguarded) UART flashing.

Reads a dumped otadata region (esptool read-flash 0xD000 0x2000 otadata.bin),
picks the next sequence number that selects ota_1, and writes a 4 KiB selector
sector image for flashing at 0xE000. No serial access, no device writes.

Usage: python make_selector.py otadata.bin selector.bin
"""
import struct
import sys
from pathlib import Path

import ota_trial as g


def seq_of(sector):
    value = struct.unpack_from("<I", sector, 0)[0]
    return None if value == 0xFFFFFFFF else value


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: python make_selector.py otadata.bin selector.bin")
    data = Path(sys.argv[1]).read_bytes()
    g.require(len(data) == 2 * g.SECTOR, "otadata dump must be 8 KiB (0xD000-0xEFFF)")
    seqs = [seq_of(data[:g.SECTOR]), seq_of(data[g.SECTOR:])]
    valid = [s for s in seqs if s is not None]
    next_seq = (max(valid) if valid else 0) + 1
    while (next_seq - 1) % 2 != 1:  # slot 1 = ota_1
        next_seq += 1
    out = Path(sys.argv[2])
    g.require(not out.exists(), f"Refusing to overwrite {out}")
    out.write_bytes(g.ota_record(next_seq))
    print(f"Current seqs: d000={seqs[0]} e000={seqs[1]}; new selector seq={next_seq} -> ota_1")
    print(f"Wrote {out} ({g.SECTOR} B); flash it at 0x{g.SELECT:x}")


if __name__ == "__main__":
    main()