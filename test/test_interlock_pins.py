import csv
from itertools import combinations
from math import nan
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

import build_interlock_pins as rev
from check_harness_continuity import C_HARNESS, C_ECHO, FIELDS, checks, assess


class InterlockPinTests(unittest.TestCase):
    def test_revision_and_csv(self):
        model = rev.model()
        self.assertEqual([len(model[k]) for k in ("wireless","uart")], [24,20])
        self.assertNotEqual(rev.pins.model()["id"], model["id"])
        for mode in ("wireless", "uart"):
            rows = {r[2]: (r[0], r[7]) for r in model[mode]}
            self.assertEqual([rows["J402-"+str(k)] for k in (3, 5, 8, 9)],
                             [("LEFT_B","J3-6"), ("RIGHT_B","J3-3"), ("LEFT_A","J3-1"), ("RIGHT_A","J3-2")])
            self.assertNotIn("J101-10", rows)
            self.assertNotIn("J402-7", rows)
        for path, content in rev.outputs():
            self.assertEqual(path.read_text("utf8"), content)

    def test_disconnect_or_wrong_revision(self):
        nets = {f"PCB{i}":rev.pins.probe(rev.FOLDER/f"PCB{i}.zip") for i in range(1, 5)}
        body = rev.pins.sources()
        for board, pin in (("PCB1","J101-10"), ("PCB3","J402-7"), ("PCB3","J402-9"),
                           ("PCB3","J402-8"), ("PCB3","R415-2")):
            with self.assertRaises(ValueError):
                rev.c_model({**nets, board: {**nets[board], pin: "DRIVE_EN"}}, body)
        for old in ("LEFT_A_PIN = 9", "RIGHT_A_PIN = 10", "GPIO_EMC_B1_10_GPIO2_IO10"):
            with self.assertRaises(ValueError):
                rev.c_model(nets, body.replace(old,"WRONG"))

    def test_short_check_coverage(self):
        rows = list(checks(C_HARNESS))
        self.assertEqual(len(rows), 205)
        groups = {s:t for s,t,state in rows if state == "closed"}
        self.assertEqual(len(groups), 16)
        self.assertEqual(groups[C_ECHO[0]], C_ECHO[1])
        self.assertEqual(groups["PCB3 J402-8"], "FRDM J3-1")
        self.assertEqual(groups["PCB3 J402-9"], "FRDM J3-2")
        contacts = [f"{label}-{n}" for label in ("PCB1 J101", "PCB3 J402") for n in range(1,11)]
        self.assertEqual({(s,t) for s,t,state in rows if state == "open"},
                         set(combinations(contacts, 2))-{C_ECHO})

    def test_leads_and_fresh_blank(self):
        rows = list(checks(C_HARNESS))
        with TemporaryDirectory() as tmp:
            file = Path(tmp)/"sheet.csv"

            def fill(change=None, subset=rows):
                with file.open("w",encoding="utf-8-sig",newline="") as dst:
                    out = csv.writer(dst)
                    out.writerow(FIELDS)
                    for s,t,state in subset:
                        value = 0.5 if state == "closed" else "OL"
                        out.writerow([s,t,state,(change or {}).get((s,t),value)])
                return assess(file, C_HARNESS, 2., 1e5)

            self.assertEqual(fill()["issues"], [])
            self.assertEqual(len(fill({C_ECHO:"OL"})["issues"]), 1)
            self.assertEqual(len(fill({("PCB1 J101-9","PCB3 J402-7"):0.3})["issues"]), 1)
            self.assertEqual(len(fill({("PCB3 J402-8","FRDM J3-1"):"OL",
                                       ("PCB3 J402-9","FRDM J3-2"):"OL"})["issues"]), 2)
            self.assertEqual(len(fill(subset=rows[:-2])["missing"]), 2)
            for bad in ("", "-1", "NaN", "Inf"):
                with self.assertRaises(ValueError):
                    fill({C_ECHO:bad})
            with self.assertRaises(ValueError):
                fill(subset=rows+[rows[2]])
            with self.assertRaises(ValueError):
                assess(file, C_HARNESS, nan, 100000.)
            with self.assertRaises(ValueError):
                assess(rev.FOLDER/"C版J101与J402空线束.csv", C_HARNESS, 2., 1e5)

    def test_missing_calibration_and_incompatible_modes(self):
        builder = [sys.executable, "tools/build_body_bench.py", "--interlock-c"]
        for name in ("core","device","examples","components","cmsis"):
            builder += ["--"+name, "."]
        for args in ([], ["--powered-navigation"], ["--radio-channel","42"],
                     ["--shadow-interior-arc"], ["--imu-capture"], ["--powered-wheel","--imu-capture"]):
            result = subprocess.run([*builder,*args], cwd=rev.pins.ROOT, capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertNotIn("Missing build dependency", result.stderr)
