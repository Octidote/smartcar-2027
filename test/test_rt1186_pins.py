"""Regression tests for the two local buses, not a board-level continuity test."""
import csv
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import build_rt1186_pins as pins


class Mux(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.nets={f"PCB{i}":pins.probe(pins.PCB/f"赛用标识审查/PCB{i}.zip") for i in range(1,5)}
        with pins.OLD.open(encoding="utf-8-sig",newline="") as f:
            cls.serial=list(csv.reader(f))[1:]
        cls.body=pins.sources()
        cls.radio=pins.RADIO.read_text("utf8")

    def test_output(self):
        pins.build(True)
        r=pins.model()
        self.assertEqual(len(r['wireless']),22)
        self.assertEqual(len(r['uart']),18)
        self.assertEqual({tuple(row) for row in r['wireless']} & {tuple(row) for row in r['uart']},
                         {tuple(row) for row in r['uart'] if row[0]!='HEAD_RX'})
        self.assertEqual([row[1] for row in r["external"]],["J203-3","J203-4","J203-5","J203-6","J203-8"])

    def test_changed_probe(self):
        for b, pad in [("PCB1","J101-6"),("PCB2","J203-8"),("PCB2","U200-40"),("PCB2","R205-1"),
                       ("PCB2","J202-7"),("PCB3","J402-5"),("PCB4","J503-4")]:
            nets={**self.nets,b:{**self.nets[b],pad:"wrong"}}
            with self.assertRaises(ValueError):
                pins.collect(nets,self.serial,self.body,self.radio)

    def test_pin_swap(self):
        for orig, replacement in [("GPIO2_IO17","GPIO2_IO16"),("17u, &low","17u, &high"),
                                  ("9u, &in","9u, &out"),("LPSPI4_SIN","LPSPI4_SOUT")]:
            with self.assertRaises(ValueError):
                pins.collect(self.nets,self.serial,self.body,self.radio.replace(orig,replacement))
        swapped=[row.copy() for row in self.serial]
        swapped[1][7]="J2-2"
        with self.assertRaises(ValueError):
            pins.collect(self.nets,swapped,self.body,self.radio)
        with self.assertRaises(ValueError):
            pins.collect(self.nets,self.serial,self.body,self.radio,"#define WRONG_PIN 1")

    def test_sheet_is_blank(self):
        with pins.SHEET.open(encoding="utf-8-sig",newline="") as f:
            title,*rows=list(csv.reader(f))
        self.assertEqual(title,pins.COLUMNS)
        self.assertTrue(all(len(r)==14 and not any(r[8:]) for r in rows))
        self.assertEqual([row[7] for row in rows[-5:]],["J2-12","J2-8","J2-10","J2-6","J2-2"])
