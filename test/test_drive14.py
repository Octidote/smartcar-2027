"""Independent geometry, rolling-force and signed powertrain checks."""
import json
from math import asin, atan, tan, degrees, hypot, pi, sqrt
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from build_drive14 import TARGET, render
from size_drivetrain import read_rolling_drag


class Drive14(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.samples = json.loads(subprocess.check_output(
            ["node", "test/drive14_check.js", "--fixture"], cwd=ROOT))

    def test_html_matches(self):
        self.assertEqual(TARGET.read_bytes(), render())

    def test_force_csv(self):
        with TemporaryDirectory() as folder:
            dst = Path(folder) / "roll.csv"
            dst.write_text(self.samples["csv"], "utf8", newline="")
            ref = read_rolling_drag(dst, .003)
        r = self.samples["r"]
        self.assertAlmostEqual(r["worst"]["force"], ref["used_drag_upper_n"])
        for direction, peak in zip(("forward", "reverse"), r["peaks"], strict=True):
            for row in peak["rows"]:
                q = ref["contacts"][row["site"]][direction]
                self.assertAlmostEqual(row["smooth"], q["smooth_upper_n"])
                self.assertAlmostEqual(row["seam"], q["seam_upper_n"])
                self.assertAlmostEqual(row["delta"], q["seam_minus_smooth_median_n"])
                self.assertAlmostEqual(row["least"], q["smallest_paired_excess_lower_n"])

    def test_signed_drive(self):
        m, r, a = 1.202, 118/120, sqrt(118**2-36**2)
        # Integrate radial slices of the hollow sphere independently.
        x = [r + (1-r)*(i+.5)/1000 for i in range(1000)]
        equivalent = .432 * 2/3 * sum(t**4 for t in x)/sum(t**2 for t in x)
        for letter, sign, peak in (("f", 1, .046), ("z", -1, .055)):
            for row in self.samples[letter]:
                for sample, force in (("freeline", 0), ("loaded", peak)):
                    q = row[sample]
                    expected = 120 * sign * (force + row["a"]*(m+equivalent))
                    self.assertAlmostEqual(q["req"]["torque"], expected)
                    self.assertAlmostEqual(q["req"]["traction"], expected/(2*a))
                    self.assertAlmostEqual(q["gear"], abs(expected/(2*a))*22.5/.8*16/20)

    def test_contact_geometry(self):
        p = self.samples["profile"]
        w = (p["inside"]["g"]+p["head"]["g"]+p["shell"])*.00980665
        # The contact point is on the ray joining the sphere centers.
        arc = 15/2 + 130**2/30
        alpha = 2*asin(sqrt(15/(2*(arc+120))))
        for c in self.samples["caps"]:
            e, x = c["e"], c["X"]
            self.assertAlmostEqual(hypot(x, e), sqrt(130**2 + 2*120*15))
            self.assertAlmostEqual(hypot(c["lift"] + arc + 105, e), arc + 120)
            self.assertAlmostEqual(c["slope"], degrees(atan(x / (arc + 105))))
            self.assertAlmostEqual(c["torque"], hypot(x, e)*120*w/(arc+120))
            self.assertAlmostEqual(c["work"], w*c["lift"])
            self.assertAlmostEqual(c["mu"], tan(alpha))
            for row in c["speed"]:
                ref = row["v"]*60*1000/(45*pi)*sqrt(118**2-36**2)/120
                self.assertAlmostEqual(ref*20/16, row["gear"])
