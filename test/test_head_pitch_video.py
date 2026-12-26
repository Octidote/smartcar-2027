"""Synthetic metric side view and 4 ms UART timing only. No vehicle measurements."""
import csv
import json
import math
from pathlib import Path
import subprocess
import shutil
import xml.etree.ElementTree as ET
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import measure_head_pitch as pitch
from read_head_bench import OBSERVATION_COLUMNS


def save(path,headers,records):
    with path.open("w",encoding="utf-8-sig",newline="") as stream:
        w=csv.writer(stream)
        w.writerow(headers)
        w.writerows(records)
    return path


class PitchVideo(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base=Path(temp.name)
        # 10 px / mm, screen y down. Four corners and two independent checks.
        self.refs=save(self.base/"ref.csv",pitch.CONTROL,
                       [(mode,100+10*x,2000-10*y,x/1000,y/1000)
                        for mode,x,y in (("fit",0,0),("fit",150,0),("fit",150,180),("fit",0,180),
                                         ("check",130,100),("check",30,70))])
        self.points=self.base/"points.csv"
        self.log=self.base/"log.csv"
        self.anchors=self.base/"sync.csv"
        self.settings=dict(pixel=.5,plane_mm=.1,spacing_mm=44,spacing_margin_mm=.1,mount_deg=-2,mount_margin_deg=.2)
        self.positions=[]
        for i,angle in enumerate((4.,-2.,-8.)):
            u=300+100*i
            t=math.radians(angle)
            self.positions.append((120+20*i,1,u,500,u+440*math.cos(t),500-440*math.sin(t)))
        save(self.points,pitch.POINTS,self.positions)
        self.series=[((65525+i)%65536,int(i<=10),0,82 if i<=10 else 0,2) for i in range(21)]
        save(self.log,OBSERVATION_COLUMNS,self.series)
        save(self.anchors,pitch.SYNC,[(65525,100,4),(9,180,4)])

    def measure(self,**kwargs):
        return pitch.measure(self.refs,self.points,**{**self.settings,**kwargs})

    def test_side_projection(self):
        report=self.measure()
        self.assertAlmostEqual(report["median_base_deg"],0)
        self.assertEqual((report["resolved_up"],report["resolved_down"]),(1,1))
        for expected,row in zip((6,0,-6),report["frames"]):
            self.assertAlmostEqual(row["base_deg"],expected)
            self.assertAlmostEqual(row["observed_span_mm"],44)
            self.assertLess(.2,row["base_margin_deg"])
            self.assertLess(row["base_margin_deg"],1)
        self.assertEqual(report["max_step_ms"],20)
        for k,v in (("pixel",0),("spacing_mm",51),("plane_mm",math.inf),("mount_deg",90)):
            self.assertRaises(ValueError,self.measure,**{k:v})
        for sample in (self.positions[:2],list(reversed(self.positions)),self.positions+[(190,1,300,450,10,450)],
                       self.positions+[(190,1,100,500,540,500)],self.positions+[(190,1,850,500,410,500)]):
            save(self.points,pitch.POINTS,sample)
            self.assertRaises(ValueError,self.measure)

    def test_intervals(self):
        r=pitch.synchronize(self.measure(),self.log,self.anchors)
        self.assertEqual(r["optical_matches"],{"usable":1,"ambiguous":1,"unusable":1})
        self.assertEqual([q["observation"] for q in r["frames"]],["usable","ambiguous","unusable"])
        save(self.log,OBSERVATION_COLUMNS,[(*r[:-1],20) for r in self.series])
        self.assertEqual(pitch.synchronize(self.measure(),self.log,self.anchors)["optical_matches"]["unusable"],3)
        for bad in (self.series[:-1],self.series[0:3]+self.series[4:],self.series+[self.series[-1]]):
            save(self.log,OBSERVATION_COLUMNS,bad)
            self.assertRaises(ValueError,pitch.synchronize,self.measure(),self.log,self.anchors)
        save(self.log,OBSERVATION_COLUMNS,self.series)
        for anchors in ([(65525,100,4)],[(65525,100,1),(9,180,4)],[(65525,100,4),(9,200,4)],
                        [(65525,100,20),(9,180,4)],[(9,100,4),(65525,180,4)]):
            save(self.anchors,pitch.SYNC,anchors)
            self.assertRaises(ValueError,pitch.synchronize,self.measure(),self.log,self.anchors)

    def test_printable_reference(self):
        d=ROOT/"hardware/结构/PCB2倾角试样"
        page=(d/"侧拍取点.html").read_text(encoding="utf8")
        self.assertNotRegex(page,r'(?i)https?://|XMLHttpRequest|\bfetch\s*\(')
        ruler=ET.parse(d/"侧拍标尺-A4.svg").getroot()
        self.assertEqual((ruler.get("width"),ruler.get("height"),ruler.get("viewBox")),("210mm","297mm","0 0 210 297"))
        for name,(x,y) in zip("ABCDEF",[(0,0),(160,0),(160,100),(0,100),(40,30),(120,70)]):
            mark=ruler.find(".//*[@id='"+name+"']")
            self.assertEqual(mark.get("transform"),f"translate({25+x} {148-y})")
        pdf=d/"侧拍标尺-A4.pdf"
        self.assertTrue(pdf.read_bytes().startswith(b"%PDF-"))
        self.assertIn(pdf.name,page)

    @unittest.skipUnless(shutil.which("node"),"Optional Node.js unavailable")
    def test_offline_exports(self):
        page=ROOT/"hardware/结构/PCB2倾角试样/侧拍取点.html"
        raw=subprocess.check_output(["node",ROOT/"test/side_pitch_check.js",page],timeout=12)
        d=json.loads(raw)
        def check(group,**kw):
            calibration=self.base/"from-video.csv"
            calibration.write_bytes(d[group]["calibration"].encode("utf8"))
            self.points.write_bytes(d[group]["points"].encode("utf8"))
            return pitch.measure(calibration,self.points,**kw)
        r=check("demo",pixel=1,plane_mm=.3,spacing_mm=44,spacing_margin_mm=.2,mount_deg=0,mount_margin_deg=.3)
        self.assertEqual([round(f["base_deg"],3) for f in r["frames"]],[6,0,-6])
        s=d["settings"]
        r=check("warped",pixel=s["pixel"],plane_mm=s["plane"],spacing_mm=s["spacing"],
                spacing_margin_mm=s["spanErr"],mount_deg=s["mount"],mount_margin_deg=s["mountErr"])
        self.assertEqual(len(r["frames"]),13)
        for a,b in zip(r["frames"],d["frames"],strict=True):
            for k in a:
                self.assertAlmostEqual(a[k],b[k],places=8)
        for k,v in d["summary"].items():
            if isinstance(v,list):
                for a,b in zip(r[k],v,strict=True):
                    self.assertAlmostEqual(a,b,places=8)
            else:
                self.assertAlmostEqual(r[k],v,places=8)

    def test_command_and_templates(self):
        for file,header in (("头部俯仰侧拍",pitch.POINTS),("头部俯仰同步",pitch.SYNC),
                            ("过灯侧拍标定",pitch.CONTROL)):
            samples=pitch.read_csv(ROOT/"test/实验记录"/(file+"_空表.csv"),header)
            self.assertTrue(all(not r[header[-1]] for r in samples))
        path=self.base/"report.json"
        cmd=[sys.executable,"tools/measure_head_pitch.py",self.refs,self.points,path,
             "--anchors",self.anchors,"--observations",self.log]
        for k,v in self.settings.items():
            cmd+=["--"+k.replace("_","-"),str(v)]
        result=subprocess.run(cmd,cwd=ROOT,capture_output=True)
        self.assertEqual(result.returncode,0,result.stderr)
        data=json.loads(path.read_bytes())
        self.assertEqual(len(data["inputs_sha256"]),4)
        self.assertEqual(data["optical_matches"]["ambiguous"],1)
        self.assertNotEqual(subprocess.run(cmd,cwd=ROOT,capture_output=True).returncode,0)


if __name__=="__main__":
    unittest.main()
