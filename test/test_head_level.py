"""Regression boundaries for the shell screen and board-only pitch compensation."""

import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class HeadLevelTest(unittest.TestCase):
    def sweep(self, *extra, invalid=False):
        args = [sys.executable, "-X", "utf8", "tools/check_firmware.py", "--sweep-courses", "--sweep-layouts", "edge",
                "--sweep-orders", "12345", "--sweep-shell-retention", "0.025", *extra]
        result = subprocess.run(args, cwd=ROOT, encoding="utf-8", capture_output=True)
        self.assertEqual(result.returncode, 2 if invalid else 0, result.stderr)
        if invalid:
            self.assertIn("error:", result.stderr)
        return list(csv.DictReader(result.stdout.splitlines()))

    def test_level_at_rest(self):
        rest = self.sweep("--sweep-half-angle-deg", "75")
        self.assertEqual(len(rest), 2)
        self.assertEqual(rest, self.sweep("--sweep-half-angle-deg", "75", "--sweep-level-ms", "0"))

    def test_invalid_parameters(self):
        for invalid in (("--sweep-pitch-wave", "5", "0"), ("--sweep-pitch-wave", "6", "2",
                        "--sweep-head-pitch-deg", "-10"), ("--sweep-half-angle-deg", "90"),
                        ("--sweep-level-ms", "nan"), ("--sweep-level-ms", "-1")):
            with self.subTest(invalid=invalid):
                self.sweep(*invalid, invalid=True)

    def test_measured_span_includes_uncertainty(self):
        with tempfile.TemporaryDirectory() as folder:
            seam = Path(folder) / "seam.csv"
            seam.write_text("angle_deg,outer_high_mm,inner_low_mm,inner_high_mm\n" +
                            "".join(f"{angle},0,0,0\n" for angle in range(0, 360, 30)), encoding="ascii")
            fit = Path(folder) / "fit.csv"
            for high, ok in [(289.9, True), (289.91, False)]:
                fit.write_text("measurement,minimum_mm,maximum_mm,uncertainty_mm\n"
                               f"shell_span,239.85,{high},0.1\nwall_thickness,1.93,2.08,0.03\n"
                               "smooth_inner_radius,117.92,118.11,0.04\nsmooth_outer_radius,119.95,120.06,0.04\n"
                               "tire_diameter,44.94,45.06,0.04\n", encoding="ascii")
                result = subprocess.run([sys.executable, "tools/check_shell_seam.py", seam, "--wall-mm", "2",
                                         "--uncertainty-mm", "0.1", "--measured-fit", fit, "--max-wheel-overlap-mm",
                                         "0.95", "--wheel-preload-mm", "0.5"], cwd=ROOT, text=True, capture_output=True)
                self.assertEqual(result.returncode, 0 if ok else 1, result.stderr)
                measured = json.loads(result.stdout)["measured_fit"]
                self.assertEqual(measured["measured_shell_span_screen_pass"], ok)
                self.assertAlmostEqual(measured["shell_span_margin_mm"], 289.9 - high)


if __name__ == "__main__":
    unittest.main()
