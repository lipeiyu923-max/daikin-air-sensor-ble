"""Cross-platform BLE OTA client for the Daikin Air firmware (bleak).

Streams an app image to the OTA service with write-with-response and watches for the
link timeout / task-WDT reset that the worker-task fix addresses. A clean transfer ends
with COMMIT -> REBOOTING (or a disconnect only AFTER commit). Any disconnect or ERROR
state DURING the data phase is reported as a failure.

Usage:
  python ble_ota_client.py IMAGE.bin [--address XX:..] [--name "Daikin Air"]
                           [--chunk 253] [--scan-timeout 15]
"""
import argparse
import asyncio
import hashlib
import struct
import sys
import time

from bleak import BleakClient, BleakScanner

OTA_CONTROL = "c5966bb7-bb86-4e35-8ca1-81ff173f2213"
OTA_DATA = "c5966bb8-bb86-4e35-8ca1-81ff173f2213"
OTA_STATUS = "c5966bb9-bb86-4e35-8ca1-81ff173f2213"
STATES = {0: "IDLE", 1: "RECEIVING", 2: "VERIFYING", 3: "REBOOTING", 4: "ERROR"}
ERRORS = {0: "NONE", 1: "SIZE", 2: "SHA", 3: "FLASH", 4: "OTA_API", 5: "ABORTED"}


class Monitor:
    def __init__(self):
        self.state = None
        self.received = 0
        self.error = 0
        self.disconnected = False
        self.disconnect_phase = None
        self.phase = "idle"
        self.max_chunk_ms = 0.0

    def on_status(self, _sender, data):
        if len(data) >= 6:
            self.state = data[0]
            self.received = struct.unpack_from("<I", data, 1)[0]
            self.error = data[5]
            print(f"  [status] state={STATES.get(self.state, self.state)} "
                  f"received={self.received} error={ERRORS.get(self.error, self.error)}", flush=True)

    def on_disconnect(self, _client):
        self.disconnected = True
        self.disconnect_phase = self.phase
        print(f"  [disconnect] during phase={self.phase}", flush=True)


async def find_device(name, timeout):
    print(f"Scanning {timeout}s for '{name}' ...", flush=True)
    dev = await BleakScanner.find_device_by_name(name, timeout=timeout)
    if dev is None:
        raise SystemExit(f"Device '{name}' not found. Is the firmware running and advertising?")
    print(f"Found {dev.address}", flush=True)
    return dev.address


async def run(args):
    image = open(args.image, "rb").read()
    size = len(image)
    digest = hashlib.sha256(image).digest()
    print(f"Image {args.image}: {size} B, SHA-256 {digest.hex()}", flush=True)
    address = args.address or await find_device(args.name, args.scan_timeout)
    mon = Monitor()
    async with BleakClient(address, timeout=20.0, disconnected_callback=mon.on_disconnect) as client:
        print(f"Connected. MTU={client.mtu_size} (max write payload {client.mtu_size - 3})", flush=True)
        await client.start_notify(OTA_STATUS, mon.on_status)
        chunk = min(args.chunk, client.mtu_size - 3)

        mon.phase = "begin"
        begin = b"\x01" + struct.pack("<I", size) + digest
        t0 = time.monotonic()
        await client.write_gatt_char(OTA_CONTROL, begin, response=True)
        print(f"BEGIN sent ({(time.monotonic() - t0) * 1000:.0f} ms)", flush=True)
        await asyncio.sleep(0.2)
        if mon.state not in (None, 1):
            raise SystemExit(f"BEGIN rejected: state={STATES.get(mon.state)} error={ERRORS.get(mon.error)}")

        mon.phase = "data"
        start = time.monotonic()
        total_chunks = (size + chunk - 1) // chunk
        for i, offset in enumerate(range(0, size, chunk)):
            if mon.disconnected:
                raise SystemExit(f"FAIL: disconnected during data at {offset}/{size} B (WDT reset / link timeout)")
            if mon.state == 4:
                raise SystemExit(f"FAIL: device ERROR at {offset} B: {ERRORS.get(mon.error)}")
            tc = time.monotonic()
            await client.write_gatt_char(OTA_DATA, image[offset:offset + chunk], response=True)
            dt = (time.monotonic() - tc) * 1000
            mon.max_chunk_ms = max(mon.max_chunk_ms, dt)
            if i % 128 == 0 or i == total_chunks - 1:
                el = time.monotonic() - start
                print(f"  chunk {i + 1}/{total_chunks} offset={offset} "
                      f"chunk_ms={dt:.1f} elapsed={el:.1f}s", flush=True)
        elapsed = time.monotonic() - start
        print(f"DATA complete: {size} B in {elapsed:.1f}s "
              f"({size / elapsed / 1024:.1f} KiB/s), max chunk {mon.max_chunk_ms:.1f} ms", flush=True)

        mon.phase = "commit"
        await client.write_gatt_char(OTA_CONTROL, b"\x02", response=True)
        print("COMMIT sent; awaiting REBOOTING / post-commit disconnect ...", flush=True)
        mon.phase = "reboot"
        for _ in range(60):
            await asyncio.sleep(0.2)
            if mon.state == 3 or mon.disconnected:
                break
        if mon.state == 4:
            raise SystemExit(f"FAIL: commit ERROR {ERRORS.get(mon.error)}")
        print(f"RESULT: SUCCESS — full image transferred and committed without mid-transfer "
              f"disconnect/WDT reset (final state={STATES.get(mon.state)}, "
              f"disconnected={mon.disconnected}).", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("image")
    p.add_argument("--address")
    p.add_argument("--name", default="Daikin Air")
    p.add_argument("--chunk", type=int, default=253)
    p.add_argument("--scan-timeout", type=float, default=15.0)
    args = p.parse_args()
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        print("Interrupted", file=sys.stderr)
        return 130
    return 0


if __name__ == "__main__":
    raise SystemExit(main())