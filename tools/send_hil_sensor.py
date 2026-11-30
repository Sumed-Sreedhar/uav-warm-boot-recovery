#!/usr/bin/env python3
"""Send the README HIL fixture or stream synthetic yaw samples at 200 Hz."""

import argparse
from math import cos, sin
import os
import select
import struct
import sys
import termios
import time
import zlib

from check_usart1_echo import open_port

FIXTURE = bytes.fromhex(
    "04 01 01 24 02 2a 01 01 04 50 34 03 01 01 01 01 "
    "01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 "
    "01 01 01 01 05 0a e8 1c c1 01 03 b0 41 01 01 01 "
    "01 01 07 30 42 9f d6 62 fc 00"
)
PERIOD_US = 5000
PERIOD_NS = PERIOD_US * 1000
FIRST_STREAM_SEQUENCE = 43


def yaw_frame(sequence):
    elapsed = (sequence - FIRST_STREAM_SEQUENCE) * PERIOD_US * 1e-6
    # At 1 rad/s the level body rotates the NED magnetic field by -elapsed.
    data = struct.pack(
        "<BBHIQ9f", 1, 1, 36, sequence & 0xFFFFFFFF, sequence * PERIOD_US,
        0.0, 0.0, 1.0, 0.0, 0.0, -9.80665, 22.0 * cos(elapsed), -22.0 * sin(elapsed), 44.0,
    )
    decoded = data + struct.pack("<I", zlib.crc32(data))
    # At 56 decoded bytes no COBS block can reach the 254-byte limit.
    return b"".join(bytes([len(block) + 1]) + block for block in decoded.split(b"\0")) + b"\0"


def send_frame(fd, frame):
    deadline = time.monotonic() + 1.0
    remaining = memoryview(frame)
    while remaining:
        timeout = deadline - time.monotonic()
        if timeout <= 0 or not select.select([], [fd], [], timeout)[1]:
            raise RuntimeError("Timed out writing a HIL frame")
        try:
            remaining = remaining[os.write(fd, remaining):]
        except BlockingIOError:
            continue


def stream(fd):
    next_sequence = FIRST_STREAM_SEQUENCE
    epoch = time.monotonic_ns()
    next_report = epoch
    while True:
        deadline = epoch + (next_sequence - FIRST_STREAM_SEQUENCE) * PERIOD_NS
        now = time.monotonic_ns()
        if now < deadline:
            time.sleep((deadline - now) * 1e-9)
            continue
        # If the host misses a deadline, advance simulation time without a burst.
        sequence = FIRST_STREAM_SEQUENCE + (now - epoch) // PERIOD_NS
        send_frame(fd, yaw_frame(sequence))
        if now >= next_report:
            print(f"Sent sequence {sequence & 0xFFFFFFFF}, time {sequence * PERIOD_US} us", flush=True)
            next_report = now + 1_000_000_000
        next_sequence = sequence + 1


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("ftdi", help="USART1 adapter at 921600 baud")
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument("--stream", action="store_true", help="stream until Ctrl+C")
    mode.add_argument("--bench", action="store_true", help="hold the port open for reset, fixture and stream")
    args = cli.parse_args()
    with open_port(args.ftdi, termios.B921600) as fd:
        if args.bench:
            input("FTDI is open. Reset the Nucleo, then press Enter after the USART2 boot banner. ")
        if not args.stream:
            send_frame(fd, FIXTURE)
            termios.tcdrain(fd)
            print("Sent the README fixture (58 bytes, sequence 42, time 210000 us)", flush=True)
        if args.bench:
            input("Inspect the fixture and resume the MCU, then press Enter to stream at 200 Hz. ")
        if args.stream or args.bench:
            stream(fd)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (EOFError, OSError, RuntimeError) as error:
        sys.exit(f"FAIL: {error}")
