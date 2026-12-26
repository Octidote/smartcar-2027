import csv
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from compare_head_coherent import aliases, noise, wedged, TILTS, HOLDOUT
from compare_head_trigger import run
from summarize_head_mounts import MODES, paired, read, summary


def stored(name):
    with (ROOT / "test" / f"head-stagger-{name}.csv").open(encoding="ascii") as f:
        return list(csv.DictReader(f))


def strings(rows):
    return [{k: str(v) for k, v in r.items()} for r in rows]


class HeadTiming(unittest.TestCase):
    def test_wedge(self):
        with (ROOT / "test" / "head-coherent-wedge.csv").open(encoding="ascii") as f:
            wedge = list(csv.DictReader(f))
        with (ROOT / "test" / "head-coherent-tilt.csv").open(encoding="ascii") as f:
            tilt = list(csv.DictReader(f))
        keys = ("bias_deg","wave_deg","rise_mm","layout","order")
        expected = {(*map(str, spec), layout, order) for spec in TILTS for layout in "CD"
                    for order in HOLDOUT.split(",")}
        for rows in (wedge, [r for r in tilt if r["level"] == "0"], [r for r in tilt if r["level"] == "1"]):
            self.assertEqual(len(rows), len(expected))
            self.assertEqual({tuple(r[k] for k in keys) for r in rows}, expected)
        self.assertEqual(wedge[:32], strings(wedged(TILTS[0])))
        self.assertTrue(all(r["wedge_deg"] == "-5" and r["outcome"] == "complete" for r in wedge))

    def test_images(self):
        rows = aliases()
        self.assertEqual(strings(rows), stored("aliases"))
        self.assertEqual(len(rows), 162)
        for center, expected in ((110, 0), (190, 5), (410, 3287), (40, 3416)):
            band = [r for r in rows if r["stagger"] and round(r["hz"]/1000) == center]
            self.assertEqual(sum(int(r["windows"]) for r in band), 3456)
            self.assertEqual(sum(int(r["detected"]) for r in band), expected)
            if center in (110, 190):
                self.assertTrue(all(int(r["longest"]) < 3 for r in band))

    def test_noise(self):
        rows = noise(True, stagger=True)
        self.assertEqual(rows, stored("noise"))
        self.assertEqual(sum(int(r["windows"]) for r in rows), 52992)
        self.assertTrue(all(int(r["longest"]) < 3 for r in rows if r["case"] != "lamp"))
        self.assertEqual(sum(int(r["aligned"]) for r in rows if r["case"] == "lamp" and r["peak"] == "2"), 1942)

    def test_mounts(self):
        for stagger in (False, True):
            groups = read(ROOT / "test", stagger)
            self.assertEqual(len(groups), 960)
            report = summary(groups)
            if not stagger:
                self.assertEqual([report[m]["wrong"] for m in MODES], [33, 46, 184])
                self.assertEqual(report[MODES[1]]["longer"], 545)
            sample = list(next(iter(groups.values())).values())
            for bad in (sample[:-1], sample+sample[:1]):
                with self.assertRaises(ValueError):
                    paired(bad)
            for mode in (MODES[1], MODES[2]):
                result = run(("CD", 240, .025, mode, False, "jitter", 0),
                             selected_orders="12345,53412", scan_step_ns=560, coherent=True, stagger=stagger)
                self.assertEqual(strings(result), [m[mode] for k,m in groups.items() if k[1:3] == ("0.025","560")
                                                  and k[3] in "CD" and k[4] in ("12345","53412")])
