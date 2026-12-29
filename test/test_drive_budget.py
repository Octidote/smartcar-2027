"""Repeatable C fixture screening. Never infer hardware readiness from a CAD pass."""
import collections
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import build_drive_budget as fixture


class DriveBudget(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = fixture.get_inputs()["scene"]

    def test_station_and_cabling(self):
        self.assertEqual(collections.Counter(w["group"] for w in self.scene["wires"])["control"], 19)
        self.assertEqual(len(self.scene["wires"]), 32)
        for side in self.scene["sides"]:
            self.assertGreater(side["rows"][-1]["near"][0]["gap_mm"], 1.88)
            self.assertAlmostEqual(side["pilots"][-1]["axialWithPulleyTolerance"], .17)
            out, inward = side["exits"]
            self.assertGreater(out["exitShell"], 31)
            self.assertLess(inward["exitShell"], 4)
        mid = self.scene["centerFull"]
        self.assertEqual(mid["steel_spacer_gap_mm"], .1)
        self.assertEqual(mid["tie_overlap_mm3"], 0)
        self.assertTrue(all(q["overlap_mm3"] == 0 for q in mid["stock"]+mid["spacer"]))
        self.assertEqual([q["gap_mm"] for q in mid["stock"] if q["id"] in (155,159)], [3,3])
        stat = {entry["dx"]: entry["nearest"] for entry in self.scene["battery"]}
        self.assertEqual(stat[-2][0]["gap_mm"], .5)
        self.assertTrue(all(r["overlap_mm3"] > 0 for r in stat[-3][:2]))

    def test_closed_trial_meshes(self):
        for trial in self.scene["fits"]:
            data = (fixture.GEOM.parent / trial["name"]).read_bytes()
            self.assertEqual(trial["h"]+trial["tall"], 23)
            self.assertTrue(all(r["overlap_mm3"] == 0 for r in trial["gaps"]+trial["capGaps"]))
            self.assertEqual(struct.unpack_from("<I", data, 80)[0], trial["faces"])
            edges = collections.Counter()
            vol6 = 0
            for tri in struct.iter_unpack("<12fH", data[84:]):
                a, b, c = tri[3:6], tri[6:9], tri[9:12]
                edges.update([(a, b), (b, c), (c, a)])
                vol6 += sum(a[i]*(b[(i+1)%3]*c[(i+2)%3]-b[(i+2)%3]*c[(i+1)%3]) for i in range(3))
            self.assertTrue(all(a != b and n == edges[b, a] == 1 for (a, b), n in edges.items()))
            self.assertAlmostEqual(vol6/6*.00127, trial["grams"], delta=.0001)

    @unittest.skipUnless(shutil.which("node"), "Node.js needed to recalculate the sweep")
    def test_no_stale_page(self):
        for target, output in fixture.generate().items():
            self.assertEqual(output, target.read_bytes(), target.name)
        self.assertFalse(json.loads(fixture.REPORT.read_bytes())["physical_validation"])
        subprocess.run(["node", str(ROOT / "test/drive_budget_check.js")], cwd=ROOT, check=True)


if __name__ == "__main__":
    unittest.main()
