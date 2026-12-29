"""Synthetic PWM records and build checks. No board or motor is driven."""
import argparse
from collections import Counter
import csv
from copy import deepcopy
import io
import json
from math import hypot, isclose
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import build_crossing_review as b
import pcb3_review as p
from check_beacon_crossings import score


class PCB3Review(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = p.sources()
        cls.setup = p.review(*cls.data)

    def test_each_corner_of_threshold(self):
        self.assertEqual(self.setup["hz"], 20000)
        self.assertAlmostEqual(self.setup["max_duty"]*1e6/self.setup["hz"], 15)
        for entry in self.setup["candidates"]:
            r = entry["resistor_ohm"]
            corners = [v/(r*fr*450e-6*fi) for v in (3.234, 3.366)
                       for fr in (.99, 1.01) for fi in (.925, 1.075)]
            lo, hi = entry["static_trip_range_a"]
            self.assertAlmostEqual(min(corners), lo)
            self.assertAlmostEqual(max(corners), hi)
            self.assertEqual(r == 3300, lo > 1.5)
        paper = p.comparison(self.setup).decode("utf-8-sig")
        records = list(csv.DictReader(io.StringIO(paper)))
        self.assertEqual(len(records), 4)
        self.assertTrue(all(row["用途"] == "仅试算·勿下单" for row in records))
        self.assertEqual(records[0]["PCB3该料号位数含预留"], "12 → 14")
        self.assertEqual(records[0]["四板该料号位数含预留"], "36 → 38")

    def test_board_drift_is_rejected(self):
        for signal, value in (("R408-1", "ISENSE_R"), ("U406-7", "PGND"),
                              ("C417-2", "GND"), ("U405-16", "PGND"), ("J406-2", "VREF"),
                              ("U401-1", "VCC"), ("U405-8", "MOTOR1_R"), ("U406-11", "GND"),
                              ("U406-5", "FLOAT"), ("TEST-1", "ISENSE_L")):
            rows, net, c, h = deepcopy(self.data)
            net[signal] = value
            with self.assertRaises(ValueError):
                p.review(rows, net, c, h)
        for ref, column in (("C417", "阶段"), ("R410", "封装"), ("U401", "厂商型号"), ("R3", "厂商型号")):
            rows, net, c, h = deepcopy(self.data)
            next(x for x in rows if x["位号"] == ref and x["板号"] ==
                 ("PCB1" if ref == "R3" else "PCB3"))[column] = "bad"
            with self.assertRaises(ValueError):
                p.review(rows, net, c, h)
        with self.assertRaises(ValueError):
            p.review(*self.data[:3], h.replace("0.30f", "0.90f"))
        with self.assertRaises(ValueError):
            p.review(rows, net, c.replace("PWM_HZ = 20000", "PWM_HZ = 12000"), h)

    def test_sense_includes_boundary_discontinuities(self):
        self.assertEqual(p.sense_band(.33, .33), (.33-.03, .33+.03))
        self.assertEqual(p.sense_band(.999, 1.001), (.999*.925, 1.075))
        self.assertEqual(p.sense_band(1.9999, 2.0001), (1.9999*.94, 2.12))
        with self.assertRaises(ValueError):
            p.sense_band(.1, 4.01)

    def capture(self, *, pulse=15, drop=7, off=25, step=.25, amps=.73, ip=3.3,
                vref=3.3, bad_fault=False, wrong=False, duration=148, frequency=50,
                unfiltered=False, enabled=1, glitch=None, actual=None, drift=False,
                error=.01, side='L', ohm=10000):
        with tempfile.TemporaryDirectory() as d:
            file = Path(d) / "synthetic.csv"
            with file.open("w", newline="", encoding="utf8") as f:
                w = csv.writer(f)
                w.writerow("time_s pwm drive_en fault_n drive_out_v return_out_v motor_a ipropi_v vref_v".split())
                for i in range(int(duration/step)+1):
                    us = i*step
                    tick = (us-2) % frequency
                    pwm = int(us >= 2 and tick < pulse)
                    driving = pwm and tick >= .5 and not (drop <= tick < drop+off)
                    out, ret = (11., .03) if driving else (0., 0.)
                    if wrong:
                        out, ret = ret, out
                    if glitch and 11 < us < 12:
                        ret = glitch
                    ipvalue = ip if actual is None else amps*450e-6*actual[int((us-2)//frequency) % 3]
                    w.writerow([us*1e-6, pwm, enabled, int(not (bad_fault and i == 12)), out,
                                ret, amps+(.12 if drift and tick > 5 else 0),
                                ipvalue if pwm else 0., vref])
            args = argparse.Namespace(file=file, current_error_a=error, ipropi_margin_v=.02,
                                      drive_threshold_v=5, low_output_max_v=1, max_sample_us=.5,
                                      ohm=ohm, side=side, unfiltered=unfiltered)
            return p.pulse_review(args, self.setup)

    def test_short_pwm_is_incomplete_not_verified(self):
        v = self.capture()
        self.assertEqual(v["evidence"], "truncated_by_pwm")
        self.assertTrue(v["issues"])
        self.assertFalse(v["other_issues"])
        self.assertFalse(v["power_approved"])
        self.assertEqual(len(v["strict_result"]["events"]), 3)
        self.assertEqual(v["strict_result"]["complete_off_intervals"], 0)
        self.assertTrue(all(lo <= 15 <= hi for lo, hi in v["pwm_high_ranges_us"]))
        self.assertTrue(all(event["off_max_us"] is None for event in v["strict_result"]["events"]))
        self.assertEqual(self.capture(duration=112)["evidence"], "truncated_by_record")
        v = self.capture(pulse=7.5, drop=6)
        self.assertTrue(any("too soon" in i for i in v["other_issues"]))

    def test_complete_interval_does_not_override_duty(self):
        v = self.capture(pulse=40)
        self.assertEqual(v["strict_result"]["complete_off_intervals"], 3)
        self.assertFalse(v["strict_result"]["issues"])
        self.assertTrue(any("exceeds bench" in i for i in v["issues"]))
        self.assertFalse(v["power_approved"])
        v = self.capture(off=4)
        self.assertTrue(any("off interval differs" in i for i in v["issues"]))

    def test_bad_measurements_never_become_normal_truncation(self):
        for patch in (dict(amps=.94), dict(ip=1.), dict(vref=3.2), dict(vref=3.235), dict(glitch=2),
                      dict(frequency=49), dict(wrong=True), dict(duration=90)):
            with self.subTest(patch=patch):
                self.assertTrue(self.capture(**patch)["other_issues"])
        for patch in (dict(enabled=0), dict(bad_fault=True), dict(step=1),
                      dict(error=0), dict(error=float("nan"))):
            with self.assertRaises(ValueError):
                self.capture(**patch)

    def test_advisory_only_screens_linear_part_of_waveform(self):
        a = dict(drop=60, amps=.33, unfiltered=True, ip=.33*450e-6*10000)
        v = self.capture(**a)
        self.assertEqual(v["evidence"], "no_distinct_early_drop")
        self.assertTrue(v["strict_result"]["issues"])
        self.assertEqual(v["resistor_screen"]["status"], "multiple_candidates")
        self.assertNotIn(3300, v["resistor_screen"]["surviving_candidate_ohm"])
        self.assertIn(10000, v["resistor_screen"]["surviving_candidate_ohm"])
        r = self.capture(**a, actual=[3300]*3, side='R')
        self.assertEqual(r["resistor_screen"]["status"], "check_part_or_probes")
        self.assertIn(3300, r["resistor_screen"]["surviving_candidate_ohm"])
        r = self.capture(**a, actual=[3300, 10000, 3300])
        self.assertEqual(r["resistor_screen"]["status"], "inconsistent_plateaux")
        for patch in (dict(amps=.03), dict(amps=-.33), dict(ip=3.29), dict(drift=True), dict(pulse=4)):
            r = self.capture(**(a | patch))
            self.assertEqual(r["resistor_screen"]["status"], "insufficient_unclamped_plateaux")
        self.assertEqual(self.capture(**(a | dict(unfiltered=False)))["resistor_screen"]["status"], "not_requested")
        self.assertEqual(self.capture(**a, wrong=True)["resistor_screen"]["status"], "ineligible_capture")
        self.assertEqual(self.capture(unfiltered=True)["resistor_screen"]["status"], "ineligible_capture")


class CrossingFiles(unittest.TestCase):
    def test_bare_before_reflector(self):
        blank = ROOT / "test/实验记录/单灯对照_空表.csv"
        self.assertFalse(score(blank, "screen")["pass"])
        with blank.open(encoding="utf-8-sig", newline="") as f:
            plan = list(csv.reader(f))

        def replay(folder, count, missed=None, retry=False):
            file = Path(folder) / "synthetic-only.csv"
            with file.open("w", encoding="utf-8-sig", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(plan[0])
                for i, row in enumerate(plan[1:], 1):
                    if i > count:
                        writer.writerow(row)
                    else:
                        outcome = "miss" if i == missed else "hit"
                        writer.writerow([*row[:4], outcome, "150", f"synthetic {i}", ""])
                if retry:
                    writer.writerow(["bare", "0", "150", "11", "hit", "150", "synthetic retry", ""])
            return score(file, "screen")

        with tempfile.TemporaryDirectory() as folder:
            self.assertFalse(replay(folder, 19)["pass"])
            self.assertEqual(replay(folder, 20)["passing_shells"], ["bare"])
            self.assertFalse(replay(folder, 20, 12, True)["pass"])
            self.assertFalse(replay(folder, 30, 4)["pass"])
            self.assertEqual(replay(folder, 30, 12)["passing_shells"], ["reflector"])

    def test_sheet_and_placement(self):
        root = ET.fromstring(b.CUT.read_bytes())
        self.assertEqual(root.attrib["width"], "275mm")
        self.assertEqual(root.attrib["height"], "188mm")
        self.assertEqual(root.attrib["viewBox"], "0 0 275 188")
        ns = "{http://www.w3.org/2000/svg}"
        strip = next(e for e in root.iter(ns+"rect") if e.get("stroke")=="#14333c")
        self.assertEqual((strip.attrib["width"], strip.attrib["height"]), ("14", "84"))
        self.assertTrue(any(e.attrib["d"] == "M166 13 L266 13" for e in root.iter(ns+"path")))
        holes = [e for e in root.iter(ns+"circle") if e.attrib["r"] == "8"]
        self.assertEqual(len(holes), 3)
        for p in holes:
            self.assertAlmostEqual(hypot(float(p.attrib["cx"])-126.5, float(p.attrib["cy"])-85), 54)
        self.assertTrue(any(e.attrib["d"] == "M183 44 H197 V84 H242 V100 H197 V140 H183 Z"
                            for e in root.iter(ns+"path")))
        section = root.find(".//"+ns+"polygon").attrib["points"]
        pairs = [tuple(map(float, item.split(","))) for item in section.split()]
        self.assertEqual(max(x for x, y in pairs)-min(x for x, y in pairs), 260)
        self.assertEqual(max(y for x, y in pairs)-min(y for x, y in pairs), 15)
        trial = json.loads(b.TRIAL.read_bytes())
        self.assertFalse(trial["physical_validation"])
        for g in trial["envelope_checks"]:
            t = g["xy_mm"]
            self.assertTrue(isclose(118-hypot(32+t, 42+t, 100), g["inner_shell_mm"], abs_tol=.000051))
            self.assertAlmostEqual(g["straps_mm"], 2.55-t)
        for g in trial["front_checks"]:
            t = g["xy_mm"]
            self.assertTrue(isclose(118-hypot(59+t, 48+t, 82+t), g["inner_shell_mm"], abs_tol=.000051))
            self.assertTrue(g["underneath_clear"])
            self.assertGreater(g["tire_mm"], 6)
            self.assertGreater(g["inner_shell_mm"], 4.4)
            self.assertGreater(g["nut_mm"], 3.8)

    def test_two_station_spacer(self):
        spacer = json.loads(b.DUAL.read_bytes())
        data = (b.DUAL.parent / spacer["name"]).read_bytes()
        self.assertEqual(struct.unpack_from("<I", data, 80)[0], spacer["faces"])
        edges, points, volume = Counter(), set(), 0
        for t in struct.iter_unpack("<12fH", data[84:]):
            a, v, c = t[3:6], t[6:9], t[9:12]
            points.update([a, v, c])
            edges.update([(a, v), (v, c), (c, a)])
            volume += sum(a[i]*(v[(i+1)%3]*c[(i+2)%3]-v[(i+2)%3]*c[(i+1)%3]) for i in range(3))/6
        self.assertTrue(all(a != v and n == edges[v, a] == 1 for (a, v), n in edges.items()))
        self.assertEqual(len(points)-len(edges)//2+spacer["faces"], 2)
        for k, size in enumerate(spacer["dimensions_mm"]):
            coords = [p[k] for p in points]
            self.assertAlmostEqual(max(coords)-min(coords), size, delta=.00001)
        self.assertAlmostEqual(volume, 23.6*21.6+2*(6*1.6*19.2+2*22.8*1.2), delta=.0002)
        self.assertAlmostEqual(volume*.00127, spacer["solid_grams"], delta=.0001)
        self.assertLess(spacer["solid_grams"], spacer["rear_original_grams"])
        for s in spacer["stations"].values():
            self.assertEqual(s["spacer_gap_mm"], .1)
            self.assertEqual(s["columns"], [round(x-s["at"][0], 2) for x in [-14.2, -9.3]])
            self.assertTrue(set(s["columns"]) <= set(spacer["rib_centers_mm"]))
            self.assertTrue(all(r["overlap_mm3"] == 0 for r in s["scratch"]))

    def test_generation_and_flags(self):
        for f, data in b.generate().items():
            self.assertEqual(data, f.read_bytes(), f.name)
        data = json.loads(b.REPORT.read_bytes())
        self.assertFalse(data["power_approved"])
        self.assertFalse(data["physical_validation"])
        self.assertTrue(all(r["budget"]["margin"] < 0 for r in data["paths"]))

    def test_report_arc_precision(self):
        def check_arcs(values):
            for field in ("arc", "arc_mm"):
                if field in values:
                    self.assertEqual(values[field], round(values[field], 3))
            return values

        report = json.loads(b.REPORT.read_bytes(), object_hook=check_arcs)
        self.assertTrue(all(row["arc"] > 0 for row in report["paths"]))
        self.assertTrue(all(row["arc_mm"] > 0 for row in report["shoulder_sensitivity"]))

    def test_javascript(self):
        subprocess.run(["node", "test/crossing_review_check.js"], check=True, cwd=ROOT)


if __name__ == "__main__":
    unittest.main()
