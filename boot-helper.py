#!/usr/bin/env python3
"""X1 Prime C (Realtek RTD1619) boot helper.

Interrupt LK over UART, load u-boot.bin from USB, chain into it and
boot OpenWrt from USB. Run this, then power-cycle the STB.

Usage: ./boot-helper.py [serial-port]   (default /dev/ttyUSB0)
Log:   ./logs/boot-helper-<timestamp>.log
"""
import os
import serial
import sys
import time

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
os.makedirs(log_dir, exist_ok=True)
ts = time.strftime("%Y%m%d-%H%M%S")
log = open(os.path.join(log_dir, f"boot-helper-{ts}.log"), "wb")
ser = serial.Serial(port, 115200, timeout=0.1)


def pump(timeout, pats=()):
    out = b""
    end = time.time() + timeout
    while time.time() < end:
        d = ser.read(4096)
        if d:
            out += d
            log.write(d)
            log.flush()
            sys.stdout.buffer.write(d)
            sys.stdout.buffer.flush()
            if any(p in out for p in pats):
                break
    return out


print("[boot-helper] waiting boot, power-cycle STB now", flush=True)
sent = False
out = b""
end = time.time() + 900
while time.time() < end:
    d = ser.read(4096)
    if d:
        out += d
        log.write(d)
        log.flush()
        sys.stdout.buffer.write(d)
        sys.stdout.buffer.flush()
        if not sent and b"welcome to lk" in out:
            ser.write(b"\x1b")  # single ESC at "welcome to lk"
            sent = True
            print("\n[boot-helper] ESC sent", flush=True)
        if b"Realtek>" in out:
            break

print("[boot-helper] console reached, usb start", flush=True)
ser.write(b"usb start\r")
pump(25, [b"Realtek>"])
# fatload immediately after usb start (no long gap)
ser.write(b"fatload usb 0:1 0x01500000 u-boot.bin\r")
pump(30, [b"Realtek>"])
print("[boot-helper] chain", flush=True)
ser.write(b"chain 0x01500000\r")
out = pump(30, [b"RTD1619>", b"Please press Enter"])
if b"RTD1619>" in out:
    ser.write(b"run boot_usb\r")
pump(240, [b"Please press Enter", b"Kernel panic"])
print("[boot-helper] done", flush=True)
