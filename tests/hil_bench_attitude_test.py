#!/usr/bin/env python3
"""Check the bench encoder against the laptop decoder and stream reader."""

import ctypes as c
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from check_hil_telemetry import Estimate, Receiver, decode


class Attitude(c.Structure):
    _fields_ = [
        ("time_us", c.c_uint64),
        ("sequence", c.c_uint32),
        ("q", c.c_float * 4),
        ("fresh", c.c_bool),
    ]


class BenchAttitudeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        library = Path(tmp.name) / "hil_bench_attitude.so"
        core = ROOT / "flight-app" / "Core"
        subprocess.run(
            ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
             "-O2", "-shared", "-fPIC", f"-I{core / 'Inc'}",
             core / "Src" / "hil_bench_attitude.c", "-o", library],
            check=True,
        )
        cls.encode = c.CDLL(str(library)).HilBenchAttitude_Encode
        cls.encode.argtypes = [c.POINTER(Attitude), c.POINTER(c.c_uint8)]
        cls.encode.restype = None

    def packet(self, *, fresh):
        packet = (c.c_uint8 * 39)()
        attitude = Attitude(0x0102030405060708, 0xFEDCBA98, (0.5, 0.5, -0.5, 0.5), fresh)
        self.encode(c.byref(attitude), packet)
        return bytes(packet)

    def test_round_trip(self):
        for fresh in (True, False):
            packet = self.packet(fresh=fresh)
            self.assertEqual(packet[-1], 0)
            self.assertNotIn(0, packet[:-1])
            self.assertEqual(
                decode(packet[:-1]),
                Estimate(0xFEDCBA98, 0x0102030405060708, (0.5, 0.5, -0.5, 0.5), fresh),
            )

    def test_rejects_corrupt_crc(self):
        packet = bytearray(self.packet(fresh=True))
        packet[1] ^= 0x80
        with self.assertRaisesRegex(ValueError, "CRC"):
            decode(packet[:-1])

    def test_receiver_handles_split_and_concatenated_frames(self):
        rfd, wfd = os.pipe()
        try:
            for split in range(1, 39):
                receiver = Receiver(rfd)
                packet = self.packet(fresh=True)
                os.write(wfd, packet[:split])
                self.assertEqual(receiver.read(0), [])
                os.write(wfd, packet[split:] + self.packet(fresh=False))
                self.assertEqual([item.fresh for item in receiver.read(0)], [True, False])
        finally:
            os.close(rfd)
            os.close(wfd)


if __name__ == "__main__":
    unittest.main()
