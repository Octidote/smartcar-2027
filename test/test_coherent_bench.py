"""WCH1 synthetic UART/SWD capture and firmware isolation checks."""
import binascii
import csv
import io
from pathlib import Path
import struct
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from check_coherent_capture import BENCH, QUEUE, COHERENT, WINDOWS, inspect
from read_head_bench import COHERENT_SESSION, FRAME, frames, record_bytes
from compare_head_coherent import noise


def frame(i, bearing=None, session=COHERENT_SESSION, age=2):
    buf = FRAME.pack(0x10 if bearing is None else 0x11, 0 if bearing is None else 85,
                     session, i, age, bearing or 0, 0, 0)[:-2]
    return buf + struct.pack("<H", binascii.crc_hqx(buf, 0xffff))


def synthetic(light=False):
    n = WINDOWS
    raw = b"".join(frame(i, -17900 if light and i > 3 else None) for i in range(1, n+1))
    bench = BENCH.pack(9, n, n-3 if light else 0, 0, 0, 0, 30000, 0, 0, 4, 0)
    queue = QUEUE.pack(2, 120, 3500, 3700, 0, 0, 0)
    coherent = COHERENT.pack(n, 0, 30000, 31000, n, 0, 0, n)
    return [raw, bench, queue, coherent]


class Capture(unittest.TestCase):
    def test_record(self):
        chunks = [b"bad" + frame(1)[:3], frame(1)[3:] + frame(2, session=1)]
        f = io.BytesIO()
        self.assertEqual(list(frames(record_bytes(chunks, f), coherent=True)), [(1, 0, 0, 0, 2)])
        self.assertEqual(f.getvalue(), b"".join(chunks))
        self.assertEqual(list(frames(chunks)), [(2, 0, 0, 0, 2)])

    def test_stationary(self):
        self.assertEqual(inspect(*synthetic())["detections"], 0)
        a = inspect(*synthetic(True), bearing=179)
        self.assertEqual((a["max_error_deg"], a["longest_miss_ms"]), (2, 12))
        self.assertRaises(ValueError, inspect, *synthetic(True))
        self.assertRaises(ValueError, inspect, *synthetic(), bearing=179)
        self.assertRaises(ValueError, inspect, *synthetic(True), bearing=float("nan"))

    def test_uart(self):
        raw, *stats = synthetic()
        for bad in (raw[:-1], raw+b"x", frame(2)+raw[16:], frame(1, session=1)+raw[16:],
                    frame(1, age=0)+raw[16:], frame(1, age=3)+raw[16:],
                    raw[:-2]+bytes(2), raw[16:]+raw[:16]):
            self.assertRaises(ValueError, inspect, bad, *stats)

    def test_counters(self):
        for record, offset, value in [(1, 0, 4), (1, 4, 2499), (1, 8, 1), (1, 12, 1),
                                      (1, 16, 1), (1, 20, 1), (1, 24, 153600), (1, 40, 1),
                                      (2, 0, 9), (2, 4, 2400), (2, 8, 19200), (2, 12, 19200),
                                      (2, 16, 1), (2, 20, 1), (2, 24, 1), (3, 0, 0),
                                      (3, 4, 1), (3, 8, 31001), (3, 12, 153600), (3, 16, 0),
                                      (3, 28, 2499)]:
            data = synthetic()
            d = bytearray(data[record])
            struct.pack_into("<I", d, offset, value)
            data[record] = d
            with self.subTest(record=record, offset=offset):
                self.assertRaises(ValueError, inspect, *data)

    def test_modes(self):
        base = [sys.executable, "tools/build_head_bench.py", "--sdk", ".", "--cmsis", "."]
        modes = [["--coherent-150k"], ["--reference-fold"]]
        modes.extend(["--direct-3v3", "--coherent-150k", *extra] for extra in
                     (["--radio-channel", "40"], ["--uart-150k"], ["--snapshot"], ["--calibration"],
                      ["--gain-profile", "anything"], ["--queued-uart"]))
        for flags in modes:
            result = subprocess.run(base+flags, cwd=ROOT, capture_output=True)
            self.assertEqual(result.returncode, 2)
            self.assertNotIn(b"Missing build dependency", result.stderr)

    def test_noise(self):
        with (ROOT/"test/head-noise-coherent.csv").open(encoding="ascii") as f:
            self.assertEqual(noise(True, folded=True), list(csv.DictReader(f)))


if __name__ == "__main__":
    unittest.main()
