import binascii
import csv
import json
from pathlib import Path
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from zipfile import ZipFile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import build_head_contacts as fixture
from check_lamp_cutoff import analyze
from compare_finish_link import read,stats,MODES,run,key


class FinishSweep(unittest.TestCase):
    def test_matrix(self):
        for kind,n,checks in (("full",480,[(17,17),(35,33),(1,0),(56,52)]),
                              ("phase",240,[(0,0),(2,2),(0,0),(2,2)])):
            groups=read(kind)
            for variant,(at5,old) in zip(MODES,checks):
                s=stats(groups[variant])
                self.assertEqual((s["runs"],s["completed"],s["faults"],s["reverse"],s["resumed"]),(n,n,0,0,0))
                self.assertEqual((s["at5"],s["old"],s["mixed"]),(at5,old,at5-old))
                self.assertLessEqual(max(s["last"]),5)

    def test_multirun(self):
        groups=read("full")
        for mode in MODES:
            data=groups[mode]
            example=next(r for r in data.values() if int(r["first_gate"]))
            spec=(-2,2,example["layouts"],int(example["scan_step_ns"]),50,
                  example["order"]+",34512" if example["order"]!="34512" else "12345,34512",0)
            rows=run((*mode,spec))
            self.assertEqual(len(rows),4)
            for r in rows:
                self.assertEqual({k:str(v) for k,v in r.items()},data[key(r)])

    def test_invalid_optimistic_jitter(self):
        p=subprocess.run([sys.executable,"tools/check_firmware.py","--sweep-courses","--sweep-uart","jitter",
                          "--sweep-uart-ms","1"],capture_output=True,text=True,cwd=ROOT)
        self.assertEqual(p.returncode,2)
        self.assertIn("minimum delivery",p.stderr)


class ContactFixture(unittest.TestCase):
    def test_reproduce(self):
        with TemporaryDirectory() as d:
            report=fixture.generate(Path(d))
            for file in Path(d).iterdir():
                self.assertEqual(file.read_bytes(),(fixture.FOLDER/file.name).read_bytes())
            self.assertEqual(report["tip_edge_margin_mm"],.15)
            self.assertGreater(report["post_pad_margin_mm"][0],1.5)
            self.assertGreater(report["other_pad_margin_mm"][0],4)
            self.assertEqual(sum(r[3] for r in fixture.shopping()),21)
            self.assertEqual(len(fixture.shopping()),13)
            with self.assertRaises(ValueError):
                fixture.check_contacts(Path(d)/"定位实测模板.csv")
            p=Path(d)/"定位实测模板.csv"
            p.write_text(p.read_text(encoding="utf-8-sig").replace(",,,,,,",",0.04,0.03,0.05,1.30,1.70,1.00"),encoding="utf8")
            self.assertTrue(all(a["within_ring"] for a in fixture.check_contacts(p).values()))
            self.assertFalse(fixture.alignment(.10,0,.05,1.3,1.7,1)["within_ring"])
            self.assertFalse(fixture.alignment(0,0,.01,1.0,1.7,1)["within_ring"])
            with self.assertRaises(ValueError):
                fixture.alignment(float('nan'),0,.1,1.3,1.7,1)

    def test_bad_board(self):
        with ZipFile(fixture.REVIEW) as z:
            probe=json.loads(z.read("FlyingProbeTesting.json"))
            drill=z.read("Drill_PTH_Through.DRL").decode("ascii")
        with self.assertRaises(ValueError):
            fixture.check_nets(probe,drill.replace("X106.85Y112.19993","X107.85Y112.19993"))
        for r in probe["pins"]["rows"]:
            if r[1]=="J201_1":
                r[6]="GND"
        with self.assertRaises(ValueError):
            fixture.check_nets(probe,drill)


class LampCapture(unittest.TestCase):
    def capture(self,fall=24,restart=False,loss=None,relight=False,corrupt=False,short=False,
                early=False,step=.05,age=2,hold=50,byte_ms=.087):
        with TemporaryDirectory() as d:
            uart,logic=Path(d)/"uart.csv",Path(d)/"logic.csv"
            with uart.open("w",newline="") as f:
                w=csv.writer(f)
                w.writerow(["name","type","start_time","duration","data"])
                for i in range(12 if short else 21):
                    found=i<(4 if early else 5) or (relight and i==10)
                    frame=struct.pack("<BBIHHhH",17 if found else 16,80 if found else 0,1,
                                      (65533+i)%65536,age,0,0)
                    frame+=struct.pack("<H",binascii.crc_hqx(frame,65535))
                    for name,latency in [("Head TX",0),("Body RX",.4)]:
                        if latency and i==loss:
                            continue
                        for j,b in enumerate(frame):
                            if latency and corrupt and i==3 and j==4:
                                b^=1
                            w.writerow((name,"data",(1+i*4+latency+j*byte_ms)/1000,.000087,hex(b)))
            with logic.open("w",newline="") as f:
                w=csv.writer(f)
                w.writerow(["time_s","lamp_on","run_req","drive_en_left","drive_en_right"])
                for i in range(round(90/step)):
                    t=i*step
                    w.writerow([t/1000,int(t<18),int(t<fall),int(t<fall+.1),int(t<fall+.2 or restart and t>60)])
            return analyze(uart,logic,.01,hold_ms=hold)

    def test_valid(self):
        a=self.capture()
        self.assertTrue(a["passed"],a)
        self.assertEqual(a["first_dark_sequence"],2)
        self.assertEqual(a["dark_transport_ms"],[1.772,1.812])
        self.assertEqual(a["off_to_output_fall_ms"]["run_req"],[5.93,6.07])
        self.assertFalse(a["cutoff_before_dark_rx"])
        self.assertTrue(self.capture(fall=20)["cutoff_before_dark_rx"])

    def test_late_and_unresolved(self):
        for kwargs in [dict(fall=28),dict(fall=20),dict(fall=17),dict(fall=18),dict(hold=70),dict(relight=True),dict(short=True)]:
            self.assertFalse(self.capture(**kwargs)["passed"],kwargs)

    def test_gaps_and_bad_edges(self):
        for kwargs in [dict(restart=True),dict(loss=5),dict(corrupt=True),dict(step=.1),dict(early=True),dict(age=0),dict(byte_ms=.05)]:
            with self.assertRaises(ValueError,msg=kwargs):
                self.capture(**kwargs)
