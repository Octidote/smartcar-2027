"""Electrical, assembly and revision boundaries for the C development boards."""
from copy import deepcopy
from dataclasses import replace
import importlib.util
import unittest

from verify_pcb_manufacturing import pour_geometry_digest

if importlib.util.find_spec("shapely"):
    import interlock_boards as rev


class CopperFillTests(unittest.TestCase):
    def test_only_child_id_may_change(self):
        records = {("POURED", "parent"): {"netName": "GND", "pourFill": [
            {"id": "shape1", "w": 3, "points": [[0, 5], [4, 5], [4, 7]]},
            {"id": "shape2", "points": [[1, 1], [1, 2], [2, 2]]}]}}
        baseline = pour_geometry_digest(records)
        parent, row = next(iter(records.items()))
        row["pourFill"][0]["id"] = "changed"
        self.assertEqual(baseline, pour_geometry_digest(records))
        self.assertNotEqual(baseline, pour_geometry_digest({("POURED", "other"): row}))
        for change in ("width", "points", "order", "net"):
            altered = deepcopy(row)
            if change == "width":
                altered["pourFill"][0]["w"] = 2
            elif change == "points":
                altered["pourFill"][1]["points"][1][0] += 1e-6
            elif change == "order":
                altered["pourFill"].reverse()
            else:
                altered["netName"] = "P5V"
            self.assertNotEqual(baseline, pour_geometry_digest({parent: altered}), change)


@unittest.skipUnless(importlib.util.find_spec("shapely"), "needs optional Shapely 2.1 environment")
class InterlockBoardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        data = rev.inputs()
        cls.sch = data[-1]
        cls.boards = {c.name: (a, b, c) for a, b, c in rev.variants(data)}

    def test_current_revision(self):
        self.assertEqual(rev.REV, {"PCB1": "C", "PCB2": "B", "PCB3": "C", "PCB4": "B"})
        self.assertEqual(sum(len(c.positions) for _, _, c in self.boards.values()), 272)
        for path, text in rev.outputs():
            self.assertEqual(path.read_text("utf8"), text, path.name)

    def test_break_permit_echo_or_direction(self):
        for name, key, wrong in [("PCB3", "J402_8", "RIGHT_A"), ("PCB1", "J101_10", "DRIVE_EN"),
                                 ("PCB1", "U107_4", "BLEED_N"), ("PCB3", "U405_3", "L_OK"),
                                 ("PCB3", "R412_2", "DRV_3V3"), ("PCB3", "U407_6", "PG_FAST")]:
            _, b, c = self.boards[name]
            old = c.pads[key]
            try:
                c.pads[key] = replace(old, net=wrong)
                with self.assertRaisesRegex(ValueError, key):
                    rev.validate_pins(b, c, self.sch[name])
            finally:
                c.pads[key] = old

    def test_missing_pull_and_schematic_desync(self):
        _, b, c = self.boards["PCB3"]
        pull = c.description.pop("R413")
        try:
            with self.assertRaisesRegex(ValueError, "new component"):
                rev.validate_components(b, c)
        finally:
            c.description["R413"] = pull
        with self.assertRaisesRegex(ValueError, "Schematic mismatch"):
            rev.validate_pins(b, c, {**self.sch["PCB3"], "U406-3": "R_OK"})


if __name__ == "__main__":
    unittest.main()
