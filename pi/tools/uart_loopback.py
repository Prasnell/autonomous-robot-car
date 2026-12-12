#!/usr/bin/env python3
"""Stage 05 loopback test: find the Pi 5 header UART (pins 8 and 10).

Put one jumper between Pi header pin 8 (GPIO 14, TX) and pin 10 (GPIO 15, RX), nothing else
on those pins. The script sends random bytes at 115200 8N1 through each candidate device and
reports which one returns them unchanged. That device is the header UART.

Usage:
  python3 pi/tools/uart_loopback.py                  # try every /dev/ttyAMA* and /dev/serial0
  python3 pi/tools/uart_loopback.py --port /dev/ttyAMA0
"""

import argparse
import glob
import os
import random
import sys
import time

import serial

BAUD = 115200


def loopback(port, nbytes, timeout_s=2.0):
    """Send nbytes random bytes in 64-byte chunks, return (sent, received) as bytes."""
    rng = random.Random(5)
    sent = bytes(rng.randrange(256) for _ in range(nbytes))
    got = bytearray()
    with serial.Serial(port, BAUD, timeout=0.05, exclusive=True) as ser:
        ser.reset_input_buffer()
        for i in range(0, nbytes, 64):
            ser.write(sent[i:i + 64])
            got += ser.read(64)
        end = time.monotonic() + timeout_s
        while len(got) < nbytes and time.monotonic() < end:
            got += ser.read(nbytes - len(got))
    return sent, bytes(got)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", help="device to test (default: every candidate)")
    ap.add_argument("--bytes", type=int, default=4096, help="bytes to send per device")
    args = ap.parse_args()

    ports = [args.port] if args.port else sorted(glob.glob("/dev/ttyAMA*")) + ["/dev/serial0"]
    found = []
    for port in ports:
        if not os.path.exists(port):
            continue
        real = os.path.realpath(port)
        try:
            sent, got = loopback(port, args.bytes)
        except (OSError, serial.SerialException) as e:
            print(f"{port} ({real}): cannot open: {e}")
            continue
        errors = sum(a != b for a, b in zip(sent, got)) + abs(len(sent) - len(got))
        ok = got == sent
        print(f"{port} ({real}): sent {len(sent)} bytes, got {len(got)} back, "
              f"{errors} wrong or missing: {'LOOPBACK OK' if ok else 'no loopback'}")
        if ok:
            found.append(port)
    if not found:
        print("No device returned the bytes. Check the jumper (pin 8 to pin 10), dtparam=uart0=on "
              "in /boot/firmware/config.txt, and that you rebooted.")
        return 1
    print(f"Header UART: {', '.join(found)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
