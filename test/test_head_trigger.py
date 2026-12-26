"""Single-channel scope projection and fixed-head route regressions."""

import csv
import json
from math import sin, tau
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from check_head_analog import alias_screen, assess, measure, trigger_screen


class TriggerChecks(unittest.TestCase):
    def test_stream_poses(self):
        with (ROOT / "test" / "head-150k-poses.csv").open(encoding="ascii") as f:
            rows = list(csv.DictReader(f))
        pairs = {}
        for r in rows:
            key = tuple(r[k] for k in ("diameter_mm", "retention", "distance_mm", "bearing_deg"))
            group = pairs.setdefault(key, {})
            self.assertNotIn(r["mount"], group)
            self.assertEqual(sum(int(r[k]) for k in ("accurate", "missed", "wrong")), 250)
            self.assertGreaterEqual(int(r["max_unusable_ms"]), int(r["max_miss_ms"]))
            group[r["mount"]] = r
        self.assertEqual(len(pairs), 2560)
        for group in pairs.values():
            self.assertEqual(set(group), {"stream", "stream_rise4", "stream_rise4_level60"})
        for mount, correct in (("stream", 620103), ("stream_rise4", 620076), ("stream_rise4_level60", 619749)):
            self.assertEqual(sum(int(g[mount]["accurate"]) for g in pairs.values()), correct)
        from compare_head_trigger import fixed_poses
        run = fixed_poses((240, 0.025, "stream_rise4_level60"))
        self.assertEqual([{k: str(v) for k, v in row.items()} for row in run],
                         [r for r in rows if r["diameter_mm"] == "240" and r["retention"] == "0.025"
                          and r["mount"] == "stream_rise4_level60"])

    def test_alias_command_flags_false_dark_carrier(self):
        with TemporaryDirectory() as folder:
            paths = [Path(folder) / name for name in ("dark.csv", "lit.csv")]
            for path, frequency, peak in zip(paths, (120000, 40000), (.004, .030), strict=True):
                with path.open("w", newline="") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(("time_s", "adc0_v", "ref165_v", "supply_v"))
                    for i in range(32001):
                        t = i / 8e6
                        writer.writerow((t, 1.65 + peak * sin(tau * frequency * t + .8), 1.65, 3.3))
            cmd = [sys.executable, "tools/check_head_analog.py", *paths, "--trigger-screen"]
            baseline = json.loads(subprocess.check_output(cmd, cwd=ROOT, text=True))
            self.assertFalse(baseline["issues"])
            run = subprocess.run([*cmd, "--alias-screen"], text=True, capture_output=True, cwd=ROOT)
            self.assertEqual(run.returncode, 1, run.stderr)
            report = json.loads(run.stdout)
            self.assertEqual(len(report["issues"]), 1)
            self.assertIn("dark: [120] kHz", report["issues"][0])
            self.assertIn("160 kS/s", report["issues"][0])

    def test_alias_screen(self):
        times = [i / 8e6 for i in range(32001)]
        for khz in (40, 60, 110, 120, 140, 160, 190, 200, 240, 260, 280, 340, 360, 1160):
            values = {"adc0_v": [1.65 + .006 * sin(tau * khz * 1000 * t + .3) for t in times]}
            result = alias_screen(values, times)
            self.assertEqual(set(result["adc_40khz_peak_v_by_ksps"]), {"100", "150", "160"})
            for freq, peaks in result["scope_peak_v_by_khz"].items():
                for peak in peaks:
                    self.assertAlmostEqual(peak, .006 if int(freq) == khz else 0.0, places=7)
            for rate, peaks in result["adc_40khz_peak_v_by_ksps"].items():
                image = min(khz % int(rate), -khz % int(rate)) == 40
                self.assertEqual(result["suspect_khz_by_ksps"][rate], [khz] if image and khz != 40 else [])
                for peak in peaks:
                    # At 8 MS/s, every third 150 kS/s sample lands exactly
                    # on the scope grid. The rest use linear interpolation.
                    tolerance = 1e-7
                    if rate == "150":
                        tolerance = .0004 if khz == 1160 else .00004
                    self.assertAlmostEqual(peak, .006 if image else 0.0, delta=tolerance)
        with self.assertRaises(ValueError):
            alias_screen(values, times[:-1])
        with self.assertRaises(ValueError):
            alias_screen(values, times[::2])

    def test_weak_alias_one_block(self):
        times = [i/8e6 for i in range(32001)]
        values = {"adc0_v": [1.65 + (.0017*sin(tau*109750*t) if .002 <= t < .003 else 0) for t in times]}
        result = alias_screen(values, times)
        self.assertEqual(result["suspect_khz_by_ksps"], {"100": [], "150": [110], "160": []})
        self.assertTrue(.0012 < result["image_screen_peak_v_by_ksps"]["150"] < .0013)
        self.assertTrue(.0024 < result["image_screen_peak_v_by_ksps"]["160"] < .0025)
        for i, peak in enumerate(result["adc_40khz_peak_v_by_ksps"]["150"]):
            self.assertAlmostEqual(peak, .00153 if i == 2 else 0, delta=.00002)

    def test_filter_rate_uses_distinct_images(self):
        with TemporaryDirectory() as folder:
            manifest = Path(folder) / "manifest.csv"
            command = [sys.executable, "tools/check_head_analog.py", "--compare-filters", str(manifest),
                       "--injection-resistor-ohm", "10000", "--adc-peak-error-v", ".0002",
                       "--injection-peak-error-v", ".0005", "--min-carrier-retention", ".95",
                       "--min-alias-reduction-db", "1.5"]
            for rate in (150, 160):
                with manifest.open("w", newline="") as f:
                    writer = csv.writer(f)
                    writer.writerow(("frequency_hz", "baseline", "candidate"))
                    for khz in (40, rate-40, rate+40):
                        writer.writerow((khz*1000, f"base{khz}.csv", f"trial{khz}.csv"))
                        for label, amp in (("base", .080), ("trial", .080 if khz == 40 else .050)):
                            path = manifest.with_name(f"{label}{khz}.csv")
                            with path.open("w", newline="") as stream:
                                w = csv.writer(stream)
                                w.writerow(("time_s", "adc0_v", "ref165_v", "supply_v", "inject_drop_v"))
                                for i in range(5122):
                                    x = sin(tau*i/32)
                                    w.writerow((i/(khz*32000), 1.65+amp*x, 1.65, 3.3, .10*x))
                flags = ["--compare-rate", str(rate)] if rate == 150 else []
                result = json.loads(subprocess.check_output([*command, *flags], cwd=ROOT, text=True))
                self.assertEqual(result["sample_rate_ksps"], rate)
                self.assertFalse(result["issues"])
                wrong = subprocess.run([*command, "--compare-rate", str(310-rate)],
                                       text=True, capture_output=True, cwd=ROOT)
                self.assertEqual(wrong.returncode, 2)
                self.assertIn("distinct band", wrong.stderr)

    def test_scope_readout_preserves_raw_limits(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "scope.csv"

            def sample(trigger, carrier):
                with path.open("w", newline="", encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(("time_s", "adc0_v", "ref165_v", "supply_v"))
                    for i in range(5001):
                        t = i / 1e6
                        v = 1.65 + trigger * sin(tau * 10000 * t + 0.7) + carrier * sin(tau * 40000 * t + 0.9)
                        writer.writerow((t, v, 1.65, 3.3))
                return measure(path, 40000, True)

            dark = sample(0, 0)
            lit = sample(0.050, 0.030)
            self.assertEqual(len(lit["trigger_screen"]), 4)
            for block in lit["trigger_screen"]:
                self.assertAlmostEqual(block["trigger_10khz_peak_v"], 0.050, delta=0.0005)
                self.assertAlmostEqual(block["carrier_40khz_peak_v"], 0.030, delta=0.0005)
                self.assertLess(block["raw_fraction"], 0.54)
                self.assertGreater(block["candidate_fraction"], 0.95)
            self.assertTrue(assess(dark, lit))
            self.assertEqual(assess(dark, sample(0, 0.030)), [])
            self.assertLess(sample(0.2, 0.030)["trigger_screen"][0]["candidate_fraction"], 0.1)
            with self.assertRaises(ValueError):
                trigger_screen({}, [0.0, 0.00399])

    def test_first_lamp_and_outage(self):
        # The second order starts near a lamp and can deliver dark frames
        # just after the scheduled blackout. Those must not count as a lock.
        args = [sys.executable, "tools/check_firmware.py", "--sweep-courses", "--sweep-orders", "12345,45213",
                "--sweep-field-diagnostics", "--sweep-pitch-wave", "5", "2",
                "--sweep-half-angle-deg", "75", "--sweep-shell-retention", "0.1"]
        for reject in (False, True):
            output = subprocess.check_output(args + (["--reject-10k"] if reject else []), cwd=ROOT, text=True)
            rows = list(csv.DictReader(output.splitlines()))
            self.assertEqual(len(rows), 4)
            for row in rows:
                if reject:
                    self.assertEqual((row["outcome"], row["triggers"]), ("complete", "5"))
                elif row["order"] == "12345":
                    self.assertEqual((row["outcome"], row["triggers"]), ("timeout", "0"))
                    self.assertEqual((row["last_head_fresh"], row["last_head_detected"]), ("1", "0"))
