import csv
from dataclasses import asdict
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from compare_head_alignment import (FINISH, FULL, HOLDOUT, LEGACY, Trial, finish, from_video, noise,
                                    plan, prepare, run, summarize, validate)
from check_head_tracking import CONDITIONS, FIELDS


def saved(name):
    with (ROOT / "test" / f"head-{name}.csv").open(encoding="ascii") as f:
        return list(csv.DictReader(f))


class Alignment(unittest.TestCase):
    def test_video(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "angles.csv"
            prepare(path)
            with self.assertRaises(FileExistsError):
                prepare(path)
            with self.assertRaises(ValueError):
                from_video(path)
            for heads in ((179,180,-179), (-5,0,5)):
                with path.open("w", encoding="ascii", newline="") as f:
                    writer = csv.writer(f)
                    writer.writerow(FIELDS)
                    for condition in CONDITIONS:
                        for i,head in enumerate(heads):
                            writer.writerow([condition,condition,i,head,0,2,"frame"+str(i)])
                if heads[0] < 0:
                    with self.assertRaises(ValueError):
                        from_video(path)
                else:
                    cases = from_video(path)
                    self.assertEqual(len(cases),12)
                    self.assertEqual({round(s.mount_deg) for s in cases}, {179,180,-179})
                    self.assertTrue(all(abs(s.configured_deg) == 180 for s in cases))

    def test_all_groups(self):
        for name in ("yaw","beacon","mount","full","tail"):
            data = saved("alignment-"+name)
            orders = FULL if name in ("full","tail") else HOLDOUT
            size = 2*len(orders.split(","))
            self.assertEqual(len(data), size*len(plan(name)))
            for i,spec in enumerate(plan(name)):
                rows = data[i*size:(i+1)*size]
                for row in rows:
                    for k,v in asdict(spec).items():
                        self.assertEqual(row.pop(k), str(v))
                validate(spec,orders,rows)
                report = summarize(rows)
                self.assertGreater(report["driven"],0)
                self.assertEqual(report["reverse"],0)
                self.assertTrue(all(r["wheel_fault"]=="0" for r in rows))
                if name != "tail":
                    for row in rows:
                        if row["transition_bad_bearings"] != "0":
                            self.assertEqual(row["transition_bad_bearings"],"1")
                            self.assertIn((spec,row["order"]),FINISH)
            with self.assertRaises(ValueError):
                validate(spec,orders,rows[:-1]+rows[:1])

    def test_control_tick_trace(self):
        trial = Trial()
        command = trial.command("12453")+["--sweep-approach-trace"]
        p = subprocess.run(command, cwd=ROOT, text=True, capture_output=True, check=True)
        results = list(csv.DictReader(p.stdout.splitlines()))
        trace = list(csv.DictReader(p.stderr.splitlines()))
        errors = [abs(math.remainder(float(r["received_deg"])-float(r["true_deg"]),360))
                  for r in trace if r["drive"]=="1"]
        report = summarize(results)
        self.assertEqual(report["driven"], len(errors))
        self.assertEqual(report["wrong"], sum(e>22.5 for e in errors))
        self.assertAlmostEqual(report["mean_deg"],sum(errors)/len(errors),delta=.002)
        self.assertAlmostEqual(report["peak_deg"],max(errors),delta=.002)

    def test_cutoff(self):
        rows = saved("alignment-cutoff")
        expected = [dict(tail=str(int(tail)), **r) for tail in (False,True)
                    for r in noise(True, cutoff=True, tail=tail)]
        self.assertEqual(rows, expected)
        for cutoff, counts in (("450",[67,22]), ("600",[4225,4219])):
            self.assertEqual([sum(int(r["detected"]) for r in rows if r["lit_scans"]==cutoff
                                  and r["tail"]==t) for t in "01"], counts)

    def test_finish(self):
        rows = saved("alignment-finish")
        self.assertEqual(len(rows), len(FINISH)*48)
        self.assertEqual([{k:str(v) for k,v in r.items()} for r in finish(FINISH[0])],rows[:48])
        for r in rows:
            self.assertEqual(r["gate"], r["drive"])
            if int(r["after_ms"]) >= 15:
                self.assertEqual(r["gate"],"0")

    def test_regressions(self):
        for name,trial,orders in (("beacon",Trial(radius_mm=40),"51243"),
                                  ("mount",Trial(bias_deg=10, rise_mm=4, mode="wedge"),"12453"),
                                  ("yaw",Trial(mount_deg=-5),"13524"),
                                  ("full",Trial(layouts="EF",scan_step_ns=700,rise_mm=4),"12345,54321")):
            ref = [r for r in saved("alignment-"+name) if r["order"] in orders.split(",")
                   and all(r[k]==str(v) for k,v in asdict(trial).items())]
            self.assertEqual([{k:str(v) for k,v in r.items()} for r in run(trial,orders)], ref)
        old = { (r["layout"],r["order"]):r for r in saved("coherent-routes")
                if r["layout"] in "CD" and r["receiver"]=="stream" and r["retention"]=="0.025" }
        legacy = [r for r in saved("alignment-yaw") if r["mount_deg"]==str(LEGACY) and r["bias_deg"]=="0"]
        self.assertEqual(len(legacy),32)
        for row in legacy:
            ref = old[row["layout"],row["order"]]
            self.assertTrue(all(row[k]==ref[k] for k in row.keys() & ref.keys()))

    def test_reject_bad_limits(self):
        for args in (["--sweep-mount-deg","nan","0"],["--sweep-dwell-ms","36"],
                     ["--sweep-crossing-mm","0"],["--sweep-emitter-mm","16"]):
            result = subprocess.run(Trial().command("12345")+args, cwd=ROOT, capture_output=True)
            self.assertEqual(result.returncode, 2)
