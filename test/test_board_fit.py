"""Geometry tests require the optional Shapely 2.1 environment."""
from collections import defaultdict
from copy import deepcopy
from dataclasses import replace
import json
import importlib.util
import unittest


if importlib.util.find_spec("shapely"):
    import shapely as geo
    from board_geometry import Contact, source_pair
    from board_artwork import read_plots, merge
    from board_connectivity import connect_layer, drill_match, require_connected
    from board_fit import audit, REPORT, check_pin_placement
    from build_assembly_map import render


@unittest.skipUnless(importlib.util.find_spec("shapely"), "needs optional Shapely 2.1 environment")
class ArtworkTests(unittest.TestCase):
    @staticmethod
    def plot(commands):
        return ("\n".join(["%FSLAX45Y45*%", "%MOMM*%", "G75*", "%ADD10C,1*%", "G54D10*",
                           *commands, "M02*"])+"\n").encode("ascii")

    def test_polarity_and_arc(self):
        circle = self.plot(["G01X10160000Y10160000D03*", "%LPC*%", "%ADD11C,0.4*%",
                            "G54D11*", "G01X10160000Y10160000D03*"])
        shape = merge(read_plots(circle))
        self.assertTrue(shape.contains(geo.Point(.3, 0)))
        self.assertFalse(shape.contains(geo.Point(0, 0)))
        arc = self.plot(["G01X10260000Y10160000D02*", "G03X10060000Y10160000I-100000J0D01*"])
        shape = merge(read_plots(arc))
        self.assertTrue(shape.contains(geo.Point(0, 1)))
        self.assertFalse(shape.contains(geo.Point(0, -1)))

    def test_unhandled_or_incomplete(self):
        for lines in (["M99*"], ["G36*", "G01X0Y0D02*"], ["G01X100Y100D01*"]):
            with self.assertRaises(ValueError):
                list(read_plots(self.plot(lines)))
        with self.assertRaises(ValueError):
            list(read_plots(self.plot([])[:-5]))

    @staticmethod
    def pad(tag, x, net="a", layer=1):
        return Contact(tag, tag.split("_")[0], (x, 0), net, layer, .2 if layer == 0 else 0,
                       geo.box(x-.4, -.4, x+.4, .4))

    def test_open_short_and_straddled_mask(self):
        left = self.pad("J1_1", 0)
        right = self.pad("J1_2", 2)
        gap = left.shape.union(right.shape)
        bridge = geo.box(-.4, -.4, 2.4, .4)
        graph = defaultdict(set)
        connect_layer(1, gap, [left, right], graph)
        with self.assertRaisesRegex(ValueError, "Open on"):
            require_connected([left, right], graph)
        with self.assertRaisesRegex(ValueError, "Short"):
            connect_layer(1, bridge, [left, replace(right, net="b")], defaultdict(set))
        with self.assertRaisesRegex(ValueError, "mixed copper"):
            connect_layer(1, gap, [left, right], defaultdict(set), bridge)
        with self.assertRaisesRegex(ValueError, "0 copper"):
            connect_layer(1, left.shape, [left, right], defaultdict(set))

    def test_via_connects_layers(self):
        pads = [self.pad("A_1", 0), self.pad("V", 2, layer=0), self.pad("B_1", 4, layer=2)]
        graph = defaultdict(set)
        connect_layer(1, geo.box(-.4, -.4, 2.4, .4), pads, graph)
        connect_layer(2, geo.box(1.6, -.4, 4.4, .4), pads, graph)
        self.assertEqual(require_connected(pads, graph), 1)
        for holes in ({(2, 0): .3}, {(2.1, 0): .2}, {(2, 0): .2, (2.2, 0): .2}):
            with self.assertRaises(ValueError):
                drill_match([("V", (2, 0), .2)], holes)

    def test_wrong_polarity_and_swapped_marks(self):
        _, board = list(source_pair())[2]
        bad = deepcopy(board)
        bad.pads["J401_1"] = replace(bad.pads["J401_1"], net="DRV_PACK")
        with self.assertRaisesRegex(ValueError, "expected PGND"):
            check_pin_placement(bad)
        for (kind, _), row in board.records.items():
            if kind == "STRING" and row["layerId"] == 4 and row["text"] == "BAT+":
                row["text"] = "G"
        with self.assertRaisesRegex(ValueError, "legend mismatch"):
            check_pin_placement(board)

    def test_four_revisions(self):
        report = audit()
        self.assertFalse(report["order_release"])
        self.assertEqual(json.loads(json.dumps(report)), json.loads(REPORT.read_text("utf8")))
        boards = list(report["boards"].values())
        self.assertEqual(sum(len(row["moved"]) for row in boards), 61)
        self.assertEqual(sum(row["probe_records"] for row in boards), 898)
        self.assertEqual(sum(row["silk_pins"] for row in boards), 98)
        self.assertEqual(sum(row["electrical"]["distinct_lands"] for row in boards), 800)
        self.assertEqual(sum(row["electrical"]["vias"] for row in boards), 484)
        self.assertEqual(sum(len(row["archived"]["case_to_case"]["overlaps"]) for row in boards), 27)
        self.assertEqual(sum(len(row["archived"]["case_to_other_pad"]["overlaps"]) for row in boards), 69)
        for page, content in render().items():
            self.assertEqual(page.read_text("utf8"), content)
