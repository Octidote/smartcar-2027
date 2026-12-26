"""Host-only optical experiments. No board or drive access."""
import csv
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from compare_head_coherent import HOLDOUT, ROUTES, decisions, noise, holdout
from compare_head_trigger import run


def records(name):
    with (ROOT / "test" / f"head-{name}.csv").open(encoding="ascii") as stream:
        return list(csv.DictReader(stream))


def as_csv(rows):
    return [{k: str(v) for k, v in row.items()} for row in rows]


class CoherentWindow(unittest.TestCase):
    def test_noise(self):
        for candidate, name in ((False, "baseline"), (True, "coherent")):
            rows = noise(candidate)
            self.assertEqual(rows, records("noise-"+name))
            self.assertEqual(sum(int(r["windows"]) for r in rows), 52992)
            for r in rows:
                if r["case"] in ("pwm", "dark", "opposite", "single"):
                    self.assertLess(int(r["longest"]), 3)
                if r["case"] in ("dark", "opposite"):
                    self.assertEqual(r["detected"], "0")
            self.assertTrue(any(r["case"] == "image" and int(r["longest"]) == 12 for r in rows))
            weak = [r for r in rows if r["case"] == "lamp" and r["peak"] == "2"]
            self.assertEqual(sum(int(r["aligned"]) for r in weak), 1971 if candidate else 94)

    def test_stress(self):
        output = subprocess.check_output([sys.executable, "tools/replay_head_snapshot.py", "--stress-150k",
                                          "--stream-coherent"], cwd=ROOT, text=True)
        rows = list(csv.DictReader(output.splitlines()))
        self.assertEqual(rows, records("coherent"))
        self.assertEqual(sum(int(r["windows"]) for r in rows), 22176)
        for r in rows:
            if r["case"] in ("off", "on", "half_off", "turn90", "dark", "pwm10"):
                self.assertEqual(r["stream_seen"], "0")
            if r["case"] in ("alias", "repeat_alias") and round(int(r["hz"])/1000) in (120,200,280,360):
                self.assertEqual(r["stream_seen"], "0")

    def test_near_failures(self):
        rows = records("coherent-reasons")
        self.assertEqual(len(rows), 8)
        for row in rows:
            self.assertEqual(sum(int(row[k]) for k in list(row)[9:]), int(row["windows"]))
            if row["candidate"] == "0":
                self.assertEqual(row["outcome"], "timeout")
                self.assertEqual(row["coherent"], "0")
            else:
                self.assertGreater(int(row["coherent"]), 0)
                self.assertEqual(row["outcome"], "complete")
        self.assertEqual(as_csv(decisions(("53412", 560, 0))), rows[:2])

    def test_different_shell(self):
        data = records("coherent-holdout")
        self.assertEqual(len(data), 256)
        for candidate in (0, 1):
            for phase in range(4):
                rows = [r for r in data if r["candidate"] == str(candidate) and int(r["capture_phase_ms"]) == phase]
                self.assertEqual(len(rows), 32)
                self.assertEqual({(r["layout"], r["order"]) for r in rows},
                                 {(layout, order) for layout in "CD" for order in HOLDOUT.split(",")})
                if phase == 1:
                    self.assertEqual(as_csv(holdout((candidate, phase))), rows)
        self.assertEqual([(r["candidate"],r["layout"],r["order"],r["capture_phase_ms"])
                          for r in data if r["outcome"] != "complete"], [("0","D","35412","1")])
        for row in data:
            self.assertEqual((row["transition_bad_bearings"], row["wheel_fault"]), ("0","0"))
            self.assertGreater(float(row["min_clearance_m"]), .23)
            self.assertLess(int(row["drive_max_age_bound_ms"]), 100)

    def test_paired_routes(self):
        def key(r):
            return tuple(r[k] for k in ("layout", "order", "receiver", "scan_step_ns", "retention"))
        old = {key(r):r for name in ("150k-560ns", "150k-rectangles") for r in records(name)
               if r["receiver"] in ("stream", "stream_rise4")}
        new = records("coherent-routes")
        self.assertEqual(len(new), 240*len(ROUTES))
        self.assertEqual({key(r) for r in new}, set(old))
        self.assertEqual(sum(r["outcome"] != "complete" for r in old.values()), 5)
        for r in new:
            self.assertEqual(r["outcome"], "complete")
            self.assertEqual((r["coherent"], r["wheel_fault"], r["transition_bad_bearings"]), ("1", "0", "0"))
            self.assertGreater(float(r["min_clearance_m"]), .23)
            self.assertLess(int(r["drive_max_age_bound_ms"]), 100)
            self.assertEqual(r["outcome"] == "complete", r["triggers"] == "5")
        for layout, rise, step in (("CD",False,560),("EF",True,700)):
            mode = "stream_rise4" if rise else "stream"
            orders = "14352,24351,53412"
            result = run((layout,240,.025,mode,False,"jitter",0), selected_orders=orders, scan_step_ns=step,
                         coherent=True)
            self.assertEqual(as_csv(result), [r for r in new if r["layout"] in layout and r["order"] in orders.split(",")
                                              and r["scan_step_ns"] == str(step) and r["receiver"] == mode
                                              and r["retention"] == "0.025"])
