#!/usr/bin/env python3
"""Check STM32 bench telemetry on USART1 with a fixture and synthetic yaw."""

import argparse
from dataclasses import dataclass
import math
import os
import select
import struct
import sys
import termios
import time
import zlib

from check_usart1_echo import open_port
from send_hil_sensor import (
    FIRST_STREAM_SEQUENCE, FIXTURE, PERIOD_NS, PERIOD_US, send_frame, yaw_frame,
)

BODY = struct.Struct("<BBHIQ4fB")
ENCODED_SIZE = BODY.size + 5


@dataclass(frozen=True)
class Estimate:
    sequence: int
    time_us: int
    quaternion: tuple[float, float, float, float]
    fresh: bool


def decode(encoded):
    if len(encoded) != ENCODED_SIZE:
        raise ValueError(f"Expected {ENCODED_SIZE} encoded bytes, got {len(encoded)}")
    decoded = bytearray()
    index = 0
    while index < len(encoded):
        code = encoded[index]
        end = index + code
        if code == 0 or end > len(encoded):
            raise ValueError("Invalid telemetry COBS block")
        decoded.extend(encoded[index + 1:end])
        index = end
        if index < len(encoded):
            decoded.append(0)
    if len(decoded) != BODY.size + 4:
        raise ValueError("Invalid decoded telemetry length")
    expected_crc, = struct.unpack_from("<I", decoded, BODY.size)
    if zlib.crc32(decoded[:BODY.size]) != expected_crc:
        raise ValueError("Telemetry CRC mismatch")
    version, kind, length, seq, time_us, w, x, y, z, flags = BODY.unpack_from(decoded)
    if (version, kind, length) != (1, 0x7f, 17) or flags > 1:
        raise ValueError("Invalid bench telemetry header or flags")
    q = (w, x, y, z)
    if not math.isclose(sum(value * value for value in q), 1.0, abs_tol=1e-4):
        raise ValueError("Invalid telemetry quaternion")
    return Estimate(seq, time_us, q, bool(flags))


class Receiver:
    def __init__(self, fd):
        self.fd = fd
        self.buffer = bytearray()

    def read(self, timeout):
        if not select.select([self.fd], [], [], timeout)[0]:
            return []
        self.buffer.extend(os.read(self.fd, 4096))
        parts = self.buffer.split(b"\0")
        self.buffer = parts.pop()
        if len(self.buffer) > ENCODED_SIZE:
            raise ValueError("Telemetry frame exceeds its expected length")
        return [decode(part) for part in parts if part]


def check_fixture(fd, receiver):
    send_frame(fd, FIXTURE)
    estimates = []
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        estimates.extend(receiver.read(max(0.0, deadline - time.monotonic())))
        if len(estimates) >= 2:
            break
    expected = Estimate(42, 210000, (1.0, 0.0, 0.0, 0.0), True)
    if estimates != [expected, Estimate(42, 210000, expected.quaternion, False)]:
        raise RuntimeError(f"Fixture should produce identity followed by stale: {estimates}")
    print("PASS: fixture sequence 42, identity quaternion, then stale", flush=True)


def check_stream(fd, receiver, seconds):
    epoch = time.monotonic_ns()
    end = epoch + int(seconds * 1e9)
    next_sequence = FIRST_STREAM_SEQUENCE
    sent = set()
    fresh_count = 0
    previous = None
    final_report = None
    comparisons = 0
    max_error = 0.0
    while True:
        now = time.monotonic_ns()
        if now >= end + 250_000_000:
            break
        next_send = epoch + (next_sequence - FIRST_STREAM_SEQUENCE) * PERIOD_NS
        if next_send <= now < end:
            sequence = FIRST_STREAM_SEQUENCE + (now - epoch) // PERIOD_NS
            send_frame(fd, yaw_frame(sequence))
            sent.add(sequence)
            next_sequence = sequence + 1
            next_send = epoch + (next_sequence - FIRST_STREAM_SEQUENCE) * PERIOD_NS

        wake = min(next_send, end) if now < end else end + 250_000_000
        for estimate in receiver.read(max(0.0, (wake - time.monotonic_ns()) * 1e-9)):
            if estimate.sequence not in sent or estimate.time_us != estimate.sequence * PERIOD_US:
                raise RuntimeError(f"Unexpected source sample {estimate}")
            if estimate.fresh:
                fresh_count += 1
                if previous is not None and estimate.sequence <= previous.sequence:
                    raise RuntimeError("Fresh telemetry sequence did not advance")
                if previous is not None and final_report.fresh:
                    elapsed_us = estimate.time_us - previous.time_us
                    if elapsed_us <= 25000:
                        w, x, y, z = estimate.quaternion
                        old_w, _, _, old_z = previous.quaternion
                        if abs(x) > 1e-4 or abs(y) > 1e-4:
                            raise RuntimeError("Yaw run produced roll or pitch")
                        angle = 2 * (math.atan2(z, w) - math.atan2(old_z, old_w))
                        error = abs(math.remainder(angle - elapsed_us * 1e-6, math.tau))
                        max_error = max(max_error, error)
                        comparisons += 1
                previous = estimate
            elif previous is None or estimate.sequence != previous.sequence:
                raise RuntimeError("Stale telemetry did not identify the last fresh sample")
            final_report = estimate
    if fresh_count < 0.9 * len(sent) or not comparisons or max_error > 0.005:
        raise RuntimeError(f"Received {fresh_count}/{len(sent)} estimates, yaw error {max_error:.6f} rad")
    if final_report is None or final_report.fresh:
        raise RuntimeError("No stale telemetry after stopping the stream")
    print(f"PASS: {fresh_count}/{len(sent)} yaw samples returned, max step error "
          f"{max_error:.6f} rad, final status stale", flush=True)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("ftdi", help="USART1 adapter at 921600 baud")
    cli.add_argument("--seconds", type=float, default=3.0, help="duration of the yaw stream")
    args = cli.parse_args()
    if not math.isfinite(args.seconds) or not 0.25 <= args.seconds <= 60:
        cli.error("--seconds must be between 0.25 and 60")
    with open_port(args.ftdi, termios.B921600) as fd:
        input("FTDI is open. Reset the Nucleo and press Enter after the USART2 boot banner. ")
        termios.tcflush(fd, termios.TCIFLUSH)
        receiver = Receiver(fd)
        check_fixture(fd, receiver)
        check_stream(fd, receiver, args.seconds)


if __name__ == "__main__":
    try:
        main()
    except (EOFError, OSError, RuntimeError, ValueError) as error:
        sys.exit(f"FAIL: {error}")
