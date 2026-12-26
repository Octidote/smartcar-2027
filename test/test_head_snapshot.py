"""Exercise real C decoders with scan-major records, independent of the board."""
import csv
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
from zlib import crc32

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from replay_head_snapshot import PROFILE, build, check_profile, read_capture, replay


def record(peak, angle, hz=40000):
    # Delays are fractional in ADC sample units and change absolute phase per channel.
    data = []
    for scan in range(640):
        for ch in range(8):
            phase = math.tau * hz * (scan + ch * .09) / 160000
            response = max(0, math.cos(math.radians(angle) - ch * math.pi / 4))
            data.append(round(2048 + peak * response * math.cos(phase) + 18 * math.sin(math.pi * scan / 8)))
    return b"RAW1" + struct.pack("<III5120H", 160000, 640, 8, *data)


def dual_record(peak, angle, hz=40000, gap=1200):
    data = []
    for scan in range(288):
        for ch in range(8):
            t = .004 + gap / 12000000 + scan / 150000 + ch * .09 / 160000
            response = max(0, math.cos(math.radians(angle) - ch * math.pi / 4))
            data.append(round(2048 + peak * response * math.cos(math.tau * hz * t) +
                              18 * math.sin(math.tau * 10000 * t)))
    header = struct.pack("<4s7I", b"RAW2", 160000, 640, 8, 150000, 288, gap, 12000000)
    return header + record(peak, angle, hz)[16:] + struct.pack("<2304H", *data)


class SnapshotTests(unittest.TestCase):
    def test_profile_pair_and_timing(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "capture.bin"
            record_path = Path(tmp) / "profile.bin"
            path.write_bytes(dual_record(7, 45))
            data = path.read_bytes()[32:]
            ref = replay(build("gcc", Path(tmp)), data)
            stages = []
            for mode in ("reject", "pool", "confirmed"):
                item = ref[mode]
                stages.extend((item["detected"], math.radians(item["bearing_deg"] or 0),
                               item["peak_counts"], item["directionality"]))
            fields = [b"PRF1", 12, 24, 144, *stages, b"consistent", crc32(data)]
            report = PROFILE.pack(*fields)
            self.assertEqual(len(report), 92)
            item = check_profile(report, data, ref)
            self.assertEqual((item["decode_us"], item["mismatch"]), (15, []))
            for field, wrong in [(0, b"BAD1"), (1, 0), (4, 2), (6, float("nan")),
                                 (7, 1.01), (-2, b"x"*24), (-1, 0)]:
                bad = fields.copy()
                bad[field] = wrong
                with self.assertRaises(ValueError):
                    check_profile(PROFILE.pack(*bad), data, ref)
            for invalid in (data[:-1], data[:10240], bytes(len(data))):
                with self.assertRaises(ValueError):
                    check_profile(report, invalid, ref)
            cmd = [sys.executable, "tools/replay_head_snapshot.py", "--profile", record_path, path]
            for expected in (0, 1):
                if expected:
                    fields[9] += .1
                    fields[-2] = b"second_clipped"
                record_path.write_bytes(PROFILE.pack(*fields))
                proc = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
                self.assertEqual(proc.returncode, expected, proc.stderr)
                result = json.loads(proc.stdout)["captures"][0]["profile"]
                self.assertEqual(result["mismatch"], ["reason", "pool"] if expected else [])

    def test_dual_layout_and_time(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "dual.bin"
            data = dual_record(18, 45)
            self.assertEqual(len(data), 14880)
            path.write_bytes(data)
            body, info = read_capture(path)
            self.assertEqual(body, data[32:])
            self.assertEqual((info["format"], info["gap_us"]), ("RAW2", 100))
            for bad in (data[:10256], data[:-1], data + b"x", dual_record(18, 45, gap=12001),
                        data[:-2] + b"\x00\x10", data[:16] + bytes(4) + data[20:]):
                path.write_bytes(bad)
                with self.assertRaises(ValueError):
                    read_capture(path)

    def test_dual_replay_veto(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = build("gcc", Path(tmp))
            light = dual_record(7, 45)[32:]
            for freq in (39750, 40000, 40250):
                data = dual_record(7, 45, freq)[32:]
                modes = replay(exe, data, 45)
                self.assertTrue(modes["confirmed"]["correct"])
                self.assertEqual(dict(modes["pool"], check="consistent"), modes["confirmed"])
                self.assertEqual(modes["pool"], replay(exe, data[:10240], 45)["pool"])
            for freq in (120000, 200000, 280000, 360000):
                modes = replay(exe, dual_record(7, 45, freq)[32:], dark=True)
                self.assertFalse(modes["pool"]["correct"])
                self.assertTrue(modes["confirmed"]["correct"])
                self.assertIn(modes["confirmed"]["check"], ("second_image_energy", "second_amplitude"))
            for bad in (light[:10240] + dual_record(7, -45)[10272:],
                        light[:10240] + dual_record(0, 45)[10272:],
                        light[:-2] + b"\xff\x0f", b"\0\0" + light[2:]):
                self.assertFalse(replay(exe, bad)["confirmed"]["detected"])

    def test_dual_matrix(self):
        run = subprocess.check_output([sys.executable, "tools/replay_head_snapshot.py", "--stress"],
                                      cwd=ROOT, text=True)
        rows = list(csv.DictReader(run.splitlines()))
        with (ROOT / "test" / "双采样率干扰对照.csv").open(encoding="ascii") as f:
            self.assertEqual(list(csv.DictReader(f)), rows)
        for row in rows:
            self.assertLessEqual(int(row["confirmed"]), int(row["pool_seen"]))
            if row["case"] in ("alias", "repeat_alias", "pwm10", "off", "half_off", "turn90", "dark"):
                self.assertEqual(row["confirmed"], "0", row)
            if row["case"] in ("lamp", "repeat_lamp") and int(row["peak"]) >= 7:
                self.assertEqual(row["confirmed_aligned"], row["windows"], row)
        self.assertEqual(sum(int(r["windows"]) for r in rows if r["case"] in ("alias", "repeat_alias")), 9216)
        for label in ("common_image", "same_band"):
            self.assertTrue(any(r["case"] == label and int(r["confirmed"]) > 0 for r in rows))

    def test_stream_150k(self):
        run = subprocess.check_output([sys.executable, "tools/replay_head_snapshot.py", "--stress-150k"],
                                      cwd=ROOT, text=True)
        rows = list(csv.DictReader(run.splitlines()))
        with (ROOT / "test" / "head-150k.csv").open(encoding="ascii") as f:
            self.assertEqual(list(csv.DictReader(f)), rows)
        self.assertEqual(sum(int(r["windows"]) for r in rows), 22176)
        for row in rows:
            if row["case"] in ("alias", "repeat_alias"):
                if round(int(row["hz"])/1000) in (110, 190):
                    self.assertGreater(int(row["stream_seen"]), 0, row)
                else:
                    self.assertEqual(row["stream_seen"], "0", row)
            if row["case"] in ("pwm10", "off", "on", "half_off", "turn90", "dark"):
                self.assertEqual(row["stream_seen"], "0", row)
            if row["case"] in ("lamp", "repeat_lamp", "lamp_plus_120") and int(row["peak"]) >= 7:
                self.assertEqual(row["stream_aligned"], row["windows"], row)
        for label in ("lamp", "repeat_lamp"):
            weak = [r for r in rows if r["case"] == label and r["peak"] == "3"]
            self.assertGreater(sum(int(r["stream_aligned"]) for r in weak), 250)

    def test_snapshot_format(self):
        raw = record(7, 90)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "sample.bin"
            for bad in (raw[:-1], raw + b"x", bytes(16) + raw[16:], raw[:4] + bytes(4) + raw[8:],
                        raw[:16] + b"\0\x10" + raw[18:]):
                path.write_bytes(bad)
                with self.assertRaises(ValueError):
                    read_capture(path)
            path.write_bytes(raw[:22] + b"\xff\x0f" + raw[24:])
            self.assertEqual(read_capture(path)[1]["rail_hits_d1_to_d8"], [0, 0, 0, 1, 0, 0, 0, 0])

    def test_pooled_phase_offsets(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = build("gcc", Path(tmp))
            for angle in range(-180, 180, 45):
                for frequency in (39750, 40000, 40250):
                    row = replay(exe, record(7, angle, frequency)[16:], angle)
                    self.assertFalse(row["reject"]["detected"])
                    self.assertTrue(row["pool"]["correct"], (angle, frequency, row))
                strong = replay(exe, record(100, angle)[16:], angle)
                self.assertTrue(strong["reject"]["correct"])
                self.assertEqual(strong["reject"], strong["pool"])
            quiet = replay(exe, record(0, 0)[16:], dark=True)
            self.assertTrue(all(item["correct"] for item in quiet.values()))
            faint = replay(exe, record(3, 0)[16:], 0)
            self.assertFalse(faint["weak"]["detected"])
            self.assertTrue(faint["pool"]["correct"])

    def test_cli_dark_alias_and_duplicate(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "raw.bin"
            path.write_bytes(record(7, 0, 120000))
            cmd = [sys.executable, "tools/replay_head_snapshot.py", "--dark", path]
            result = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(result.returncode, 1, result.stderr)
            self.assertFalse(json.loads(result.stdout)["captures"][0]["results"]["pool"]["correct"])
            repeated = subprocess.run([*cmd, path], cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(repeated.returncode, 2)
            self.assertIn("repeated snapshot", repeated.stderr)

    def test_snapshot_options(self):
        for extra in ([], ["--direct-3v3", "--calibration"], ["--direct-3v3", "--radio-channel", "42"],
                      ["--direct-3v3", "--profile-snapshot"], ["--direct-3v3", "--gain-profile", "invalid"]):
            result = subprocess.run([sys.executable, "tools/build_head_bench.py", "--sdk", ".", "--cmsis", ".",
                                     "--queued-uart", *extra], cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertIn("--queued-uart needs", result.stderr)
        for extra in ([], ["--direct-3v3", "--dual-snapshot"], ["--direct-3v3", "--reject-10k"],
                      ["--direct-3v3", "--radio-channel", "42"], ["--direct-3v3", "--calibration"]):
            result = subprocess.run([sys.executable, "tools/build_head_bench.py", "--sdk", ".", "--cmsis", ".",
                                     "--profile-snapshot", *extra], cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertIn("snapshot", result.stderr)
        for extra in ([], ["--direct-3v3", "--calibration"], ["--direct-3v3", "--radio-channel", "42"]):
            result = subprocess.run([sys.executable, "tools/build_head_bench.py", "--sdk", ".", "--cmsis", ".",
                                     "--snapshot", *extra], cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertIn("--snapshot requires", result.stderr)
        for extra in ([], ["--direct-3v3", "--snapshot"], ["--direct-3v3", "--radio-channel", "42"]):
            result = subprocess.run([sys.executable, "tools/build_head_bench.py", "--sdk", ".", "--cmsis", ".",
                                     "--dual-snapshot", *extra], cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertIn("snapshot", result.stderr)
