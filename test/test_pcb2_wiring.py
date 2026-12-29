"""Original head board wiring stays tied to the released ZIP, independent of B and C."""
from copy import deepcopy
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import build_pcb2_wiring as wiring


class OriginalWiring(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.board = wiring.wiring_data()

    def test_published_html(self):
        self.assertEqual(wiring.render(), wiring.OUTPUT.read_bytes())
        self.assertEqual(self.board["digest"], "3546ba2c65a70acb576afc82f7749635e22f9adc5d179a9337652e6c2909b84e")
        self.assertEqual(len(self.board["holes"]), 215)

    def test_groups_are_socketless(self):
        groups = self.board["groups"]
        self.assertEqual(list(map(len, groups)), [4, 9, 8, 13, 1])
        self.assertEqual(set(groups[0]), {"D1", "R1", "R201", "C5"})
        self.assertFalse(any(r.startswith("J") or r in {"R301", "R206"} for r in self.board["parts"]))
        self.assertEqual(self.board["parts"]["U200"], ["MCXA153VLH", "C22420077"])

    def test_swaps_fail(self):
        for k, change in [("J201_1", dict(x=2.75)), ("J201_1", dict(shape="R")),
                          ("J1_2", dict(net="V3V3_A")), ("J203_7", dict(net="RF_GPIO")),
                          ("U200_5", dict(net="ADC6")), ("U200_52", dict(net="UART_RX")),
                          ("R206_2", dict(back=False)), ("C201_2", dict(net="V3V3_D")),
                          ("U200_25", dict(net="GND")), ("J202_1", dict(drill=1))]:
            with self.subTest(k=k):
                pads = deepcopy(self.board["pads"])
                pads[k].update(change)
                with self.assertRaisesRegex(ValueError, r"should|orientation|marker|bottom|hole"):
                    wiring.validate_pins(pads)

    def test_missing_back_flash_fails(self):
        original = wiring.gerber_flashes
        hole = self.board["pads"]["J201_1"]
        count = 0

        def missing(raw):
            nonlocal count
            count += 1
            entries = original(raw)
            if count == 1:
                return entries
            return [e for e in entries if abs(e[0][0]-101.6-hole["x"]) > .002 or
                    abs(e[0][1]-101.6-hole["y"]) > .002]

        with zipfile.ZipFile(wiring.OUT / "PCB2.zip") as z, patch.object(wiring, "gerber_flashes", missing):
            with self.assertRaisesRegex(ValueError, "missing copper on B of J201_1"):
                wiring.check_copper(self.board["pads"], z)


if __name__ == "__main__":
    unittest.main()
