"""Read-only UART capture: DTR/RTS held low (no reset), prints lines, saves raw bytes.

Usage: python serial_log.py [seconds] <port>   (default 240 s; output goes to cwd)
"""
import serial, time, sys, datetime
from pathlib import Path

if len(sys.argv) == 2:
    dur, port = 240.0, sys.argv[1]
elif len(sys.argv) == 3:
    dur, port = float(sys.argv[1]), sys.argv[2]
else:
    sys.exit("usage: python serial_log.py [seconds] <port>")
out = Path.cwd() / f"daikin-uart-{datetime.datetime.now():%Y%m%d-%H%M%S}.txt"
s = serial.serial_for_url(port, exclusive=True, do_not_open=True)
s.baudrate = 115200; s.timeout = 0.2; s.rts = False; s.dtr = False
s.open()
end = time.time() + dur
line = bytearray()
with out.open("wb") as f:
    while time.time() < end:
        n = s.in_waiting
        data = s.read(n if n else 1)
        if not data:
            continue
        f.write(data); f.flush()
        for b in data:
            if b == 0x0a:
                sys.stdout.write(line.decode("utf-8", "replace").rstrip() + "\n"); sys.stdout.flush()
                line = bytearray()
            else:
                line.append(b)
print(f"[capture done -> {out}]")
s.close()