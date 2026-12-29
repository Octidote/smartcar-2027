"""Fabrication layer integrity, omission and registration tests on the review-only copy."""
import csv
from hashlib import sha256
import importlib.util
import json
from pathlib import Path
import unittest

if importlib.util.find_spec("shapely"):
    import shapely as geo
    import review_interlock_stencil as stencil
    from interlock_boards import C_FOLDER, variants


@unittest.skipUnless(importlib.util.find_spec("shapely"), "needs optional Shapely 2.1")
class StencilReview(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.results = dict(stencil.build(bool(importlib.util.find_spec("gerbonara"))))
        cls.boards = {c.name:c for a,b,c in variants()}

    def test_review_files_and_sources(self):
        self.assertEqual(len(self.results), 6)
        meta = json.loads((C_FOLDER/"联锁基线.json").read_bytes())
        for path,data in self.results.items():
            self.assertEqual(path.parent, stencil.REVIEW)
            self.assertEqual(path.read_bytes(), data)
            if path.suffix==".GTP":
                self.assertTrue(data.startswith(b"G04 C REVIEW ONLY"))
                self.assertNotIn(b"BottomPaste", data)
        for key in self.boards:
            path = C_FOLDER/(key+".zip")
            self.assertEqual(sha256(path.read_bytes()).hexdigest(), meta["files"][path.name])

    def test_omission_and_coverage(self):
        raw = self.results[stencil.REVIEW/"逐孔复核.csv"].decode("utf-8-sig")
        rows = list(csv.DictReader(raw.splitlines()))
        self.assertEqual(len(rows), 756)
        self.assertEqual(sum(r["处理"]=="保持" for r in rows), 512)
        for row in rows:
            if row["位号"] in stencil.HIDDEN.get(row["板号"], set()):
                self.assertEqual((row["处理"],row["现开口"]), ("留空", ""))
                continue
            self.assertEqual(row["面"],"正")
            self.assertGreater(float(row["到阻焊窗边"]),.05)
            self.assertGreater(float(row["到邻接开窗"]),.13)
            self.assertGreater(float(row["面积比0.12"]),.77)
            self.assertEqual(float(row["现窗外面积"]),0.)
            self.assertLess(abs(float(row["原铜覆盖"])-float(row["现铜覆盖"])),.001)

    def test_release_and_offsets(self):
        report = json.loads(self.results[stencil.REVIEW/"钢网检查.json"])
        self.assertFalse(report["released"])
        data = list(report["boards"].values())
        self.assertEqual(sum(v["retained_apertures"] for v in data),718)
        self.assertEqual(sum(len(v["thickness_mm"]["0.15"]["below_0.66"]) for v in data),46)
        self.assertEqual(sum(v["shift_mm"]["0.050"]["outside_own_possible"] for v in data),0)
        self.assertEqual(sum(v["shift_mm"]["0.150"]["touch_other_possible"] for v in data),70)
        self.assertEqual(sum(v["shift_mm"]["0.150"]["touch_via_bore_possible"] for v in data),2)

    def test_fail_closed(self):
        b = self.boards["PCB2"]
        raw = b.files["Gerber_TopPasteMaskLayer.GTP"]
        with self.assertRaises(ValueError):
            stencil.rewrite(raw, {900:None})
        with self.assertRaises(ValueError):
            stencil.rewrite(raw, {340:geo.box(10,10,11,11)})
        with self.assertRaises(ValueError):
            stencil.resistor(b.pads["R1_1"], b.pads["R2_2"])
        with self.assertRaises(ValueError):
            stencil.as_region(geo.Polygon([(0,0),(2,2),(0,2),(2,0)]))
        with self.assertRaises(ValueError):
            stencil.owner_index({"bad":b.pads["J1_1"]}, [geo.box(110,111,112,113)], True)


if __name__=="__main__":
    unittest.main()
