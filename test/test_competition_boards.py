"""No mock order is allowed to turn a reserve into a race-ready unit."""
from pathlib import Path
import json
import sys
from unittest import TestCase

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import verify_competition_boards as v
import verify_pcb_manufacturing as p


class Review(TestCase):
    def test_all_reserves(self):
        report = v.audit()
        self.assertFalse(report["competition_cleared"])
        self.assertEqual(report["service_qr"], "unchecked")
        rows = report["boards"]
        self.assertEqual(sum(r["pads"] for r in rows.values()), 898)
        self.assertEqual(sum(r["positions"] for r in rows.values()), 254)
        self.assertEqual(rows["PCB4"]["qr_center_from_left_top_mm"], [6.0, 10.0])
        for r in rows.values():
            self.assertGreater(r["reserve"]["nearest_outline_mm"], .35)
            self.assertGreater(r["reserve"]["nearest_drill_mm"], .35)

    def test_mark_loss_or_mirror(self):
        doc = v.documents(v.FOLDER / "四板2027回读.epro2")
        for name, (uuid, *_) in p.BOARDS.items():
            board = doc["PCB", uuid]
            job, = [k for k, t in board.items() if k[0] == "STRING" and t["layerId"] == 5 and t["text"] == "2027"]
            self.assertRaises(ValueError, v.check_marks, {k: t for k, t in board.items() if k != job})
            for change in ({"x": 0}, {"mirror": True}, {"reverse": True}, {"angle": 180}):
                with self.subTest(board=name, change=change):
                    self.assertRaises(ValueError, v.check_marks, {**board, job: {**board[job], **change}})

    def test_undated_and_wrong_date(self):
        for day in ["20261130", "20261201", "20261232", "20981231", "00000000", "202612", "2026-12-02"]:
            self.assertRaises(ValueError, v.check_date, day)
        self.assertRaises(ValueError, v.check_date, "20261218", True)
        v.check_date(p.TRIAL_DATE, True)
        v.check_date("20261218")
        with self.assertRaises(ValueError):
            v.audit(dated=("PCB4", v.FOLDER / "四板2027回读.epro2", v.FOLDER / "PCB4.zip", p.TRIAL_DATE, True))

    def test_wrong_or_changed_gerber(self):
        boards = [p.read_gerbers((v.FOLDER / (b+".zip")).read_bytes()) for b in ("PCB1", "PCB4")]
        self.assertRaises(ValueError, v.check_year_gerber, boards[0])
        self.assertRaises(ValueError, v.same_layers, *boards, [])
        board = boards[1]
        v.check_year_gerber(board)
        for key in (p.MASK, p.COPPER):
            self.assertRaises(ValueError, v.check_year_gerber, {**board, key: board[key].replace(b"D01*", b"D02*", 1)})
        extra = {**board, p.SILK: board[p.SILK]+b"G04 QR*\n"}
        self.assertRaises(ValueError, v.same_layers, board, extra, [p.MASK, p.COPPER])

    def test_modal_aperture_requires_same_width(self):
        prefix = "G04 Text Start*\nAP C,0.1524\nG01X200Y100D01*\n"
        suffix = "G04 Text End*\n"
        coords = "G01X0Y0D02*\n" + "G01X4Y2D01*\n"*9
        one = (prefix+suffix).encode()
        two = (prefix+coords+suffix).encode()
        self.assertEqual(p.date_geometry(one,two,(0,0),0,False)[0], "AP C,0.1524")
        for revision in (b"0.1780", b"0.1016"):
            self.assertRaises(ValueError, p.date_geometry, one.replace(b"0.1524",revision),
                              two.replace(b"0.1524",revision), (0,0), 0, False)
        self.assertRaises(ValueError, p.date_geometry, one, two.replace(b"D02*", b"D01*"), (0,0),0,False)
