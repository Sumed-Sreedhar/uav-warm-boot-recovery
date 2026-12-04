#!/usr/bin/env python3
"""Build the standalone C parser and test it with Python-generated HIL frames."""

import ctypes as c
from enum import IntEnum
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
import zlib


CORE = Path(__file__).resolve().parents[1] / "flight-app" / "Core"
VECTORS = (0.0, 0.0, 0.0, 0.0, 0.0, -9.80665, 22.0, 0.0, 44.0)
FRAME_SIZE = 58
RING_SIZE = 512


class Result(IntEnum):
    INCOMPLETE = 0
    VALID = 1
    BAD_SIZE = 2
    BAD_COBS = 3
    BAD_HEADER = 4
    BAD_CRC = 5


def encode_cobs(data):
    encoded = bytearray([0])
    code_index = 0
    for byte in data:
        if byte:
            encoded.append(byte)
        else:
            encoded[code_index] = len(encoded) - code_index
            code_index = len(encoded)
            encoded.append(0)
    encoded[code_index] = len(encoded) - code_index
    return bytes(encoded) + b"\0"


def sensor_frame(seq=42, time_us=210000, *, version=1, msg_type=1, length=36):
    payload = struct.pack("<BBHIQ9f", version, msg_type, length, seq, time_us, *VECTORS)
    return encode_cobs(payload + struct.pack("<I", zlib.crc32(payload)))


class Parser(c.Structure):
    _fields_ = [
        ("encoded", c.c_uint8 * (FRAME_SIZE - 1)),
        ("length", c.c_size_t),
        ("discard_until_delimiter", c.c_bool),
    ]


class Sample(c.Structure):
    _fields_ = [
        ("time_us", c.c_uint64),
        ("seq", c.c_uint32),
        ("gyro", c.c_float * 3),
        ("accel", c.c_float * 3),
        ("mag", c.c_float * 3),
    ]


class SensorParserTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        library = Path(tmp.name) / "hil_sensor.so"
        subprocess.run(
            [
                "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
                "-O2", "-shared", "-fPIC", f"-I{CORE / 'Inc'}",
                CORE / "Src" / "hil_sensor.c", "-o", library,
            ],
            check=True,
        )
        driver = c.CDLL(str(library))
        cls.push = driver.HilSensor_PushByte
        cls.push.argtypes = [c.POINTER(Parser), c.c_uint8, c.POINTER(Sample)]
        cls.push.restype = c.c_bool
        cls.push_with_status = driver.HilSensor_PushByteWithStatus
        cls.push_with_status.argtypes = cls.push.argtypes
        cls.push_with_status.restype = c.c_int

    def setUp(self):
        self.parser = Parser()
        self.sample = Sample()

    def feed(self, data):
        sequences = []
        for byte in data:
            if self.push(c.byref(self.parser), byte, c.byref(self.sample)):
                sequences.append(self.sample.seq)
        return sequences

    def test_known_good(self):
        frame = sensor_frame()
        self.assertEqual(len(frame), FRAME_SIZE)
        self.assertEqual(self.feed(frame), [42])
        self.assertEqual(self.sample.time_us, 210000)
        want = struct.unpack("<9f", struct.pack("<9f", *VECTORS))
        got = (*self.sample.gyro, *self.sample.accel, *self.sample.mag)
        self.assertEqual(got, want)

    def test_every_split(self):
        seq, time_us = 0xFEDCBA98, 0x0102030405060708
        frame = sensor_frame(seq, time_us)
        for split in range(1, len(frame)):
            with self.subTest(split=split):
                self.assertEqual(self.feed(frame[:split]), [])
                self.assertEqual(self.feed(frame[split:]), [seq])
                self.assertEqual(self.sample.time_us, time_us)

    def test_frames_across_simulated_ring_wraps(self):
        ring = bytearray(RING_SIZE)
        cursor = RING_SIZE - 12
        stream = b"".join(sensor_frame(seq, seq * 5000) for seq in range(64))
        sequences = []
        for offset in range(0, len(stream), 113):
            chunk = stream[offset:offset + 113]
            first = min(len(chunk), RING_SIZE - cursor)
            ring[cursor:cursor + first] = chunk[:first]
            ring[:len(chunk) - first] = chunk[first:]
            sequences += self.feed(ring[cursor:cursor + first])
            sequences += self.feed(ring[:len(chunk) - first])
            cursor = (cursor + len(chunk)) % RING_SIZE
        self.assertEqual(sequences, list(range(64)))

    def test_invalid_frames_and_resynchronization(self):
        frame = sensor_frame()
        damaged = bytearray(frame)
        damaged[5] ^= 0x80  # Flip the encoded sequence byte without changing COBS structure.
        bad_frames = {
            "crc": (damaged, Result.BAD_CRC),
            "version": (sensor_frame(version=2), Result.BAD_HEADER),
            "type": (sensor_frame(msg_type=2), Result.BAD_HEADER),
            "length": (sensor_frame(length=35), Result.BAD_HEADER),
            "invalid COBS": (b"\xff" + frame[1:], Result.BAD_COBS),
            "oversize": (b"\x01" + frame, Result.BAD_SIZE),
            "missing delimiter": (frame[:-1] + frame, Result.BAD_SIZE),
            "reset mid-frame": (frame[12:], Result.BAD_SIZE),
            "empty": (b"\0\0", Result.INCOMPLETE),
        }
        for reason, (bad, expected) in bad_frames.items():
            with self.subTest(reason=reason):
                self.sample.seq = 123
                statuses = [
                    self.push_with_status(c.byref(self.parser), byte, c.byref(self.sample))
                    for byte in bad
                ]
                self.assertEqual(statuses, [Result.INCOMPLETE] * (len(bad) - 1) + [expected])
                self.assertEqual(self.sample.seq, 123)
                self.assertEqual(self.feed(bad), [])
                self.assertEqual(self.feed(frame), [42])


if __name__ == "__main__":
    unittest.main()
