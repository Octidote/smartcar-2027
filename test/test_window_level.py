from pathlib import Path
import sys
import csv
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from compare_edge_courses import simulate
from report_edge_level import read, paired, summary
from draw_window_comparison import drawing, DIRECTORY
from print_window_samples import sheet
from xml.etree import ElementTree


class LevelCourses(unittest.TestCase):
    def test_drawing(self):
        self.assertEqual(drawing(),(DIRECTORY/"windows.svg").read_text(encoding="utf-8"))
        for width in ("2.455","3.746","4.611"):
            self.assertIn(width+" mm",drawing())

    def test_template(self):
        self.assertEqual(sheet(),(DIRECTORY/"PCB2-A4.svg").read_text(encoding="utf-8"))
        root=ElementTree.fromstring(sheet())
        self.assertEqual((root.get("width"),root.get("height"),root.get("viewBox")),
                         ("210mm","297mm","0 0 210 297"))
        polygons=root.findall(".//{*}polygon")
        self.assertEqual(len(polygons),3)
        for p in polygons:
            points=[list(map(float,t.split(","))) for t in p.get("points").split()]
            self.assertEqual(len(points),512)
            for axis in zip(*points):
                self.assertGreater(min(axis),-38.001)
                self.assertLess(max(axis),38.001)
                self.assertGreater(max(axis)-min(axis),75.8)

    def test_shutdown(self):
        with (ROOT/"test/head-edge-level-finish.csv").open(encoding="ascii") as f:
            rows=list(csv.DictReader(f))
        keys=("layout","order","edge","mode","rise_mm","radius_mm")
        with (ROOT/"test/head-edge-level.csv").open(encoding="ascii") as f:
            cases=[r for r in csv.DictReader(f) if int(r["transition_bad_bearings"])]
        self.assertEqual(len(cases),7)
        self.assertEqual(len(rows),12*len(cases))
        for i,case in enumerate(cases):
            for j,r in enumerate(rows[12*i:12*(i+1)],1):
                self.assertTrue(all(r[k]==case[k] for k in keys))
                self.assertEqual(r["completion_ms"],case["time_ms"])
                self.assertEqual(int(r["after_ms"]),j*5)
                if j>1:
                    self.assertEqual(r["drive"],"0")
                    self.assertEqual(r["gate"],"0")

    def test_pairs(self):
        active = read(ROOT/"test/head-edge-level.csv","level")
        self.assertEqual(len(active),10)
        for edge in ("wide-cut","stock"):
            for radius in (50,40):
                fixed,level = (active[edge,radius,4,m] for m in ("fixed","level"))
                result = paired(fixed,level)
                self.assertEqual(result["both"],sum(result[k] for k in ("shorter","same","longer")))
                for rows,extra in ((fixed,"lost"),(level,"gained")):
                    s = summary(rows.values())
                    self.assertEqual(s["runs"],480)
                    self.assertEqual(s["completed"],result["both"]+result[extra])
                    self.assertEqual(s["faults"],0)
                with self.assertRaises(ValueError):
                    paired(fixed,dict(list(level.items())[1:]))

    def test_trial_replay(self):
        groups = read(ROOT/"test/head-edge-level.csv","level")
        for spec in (("wide-cut",0,"CD",560,40,4,"level"),("stock",0,"EF",700,50,4,"fixed")):
            expected = groups[spec[0],spec[4],spec[5],spec[6]]
            for row in simulate(spec,"31425,32415"):
                self.assertEqual({k:str(v) for k,v in row.items()},expected[row["layout"],row["order"]])

    def test_incomplete(self):
        with TemporaryDirectory() as d:
            path=Path(d)/"partial.csv"
            with (ROOT/"test/head-edge-full.csv").open(encoding="ascii") as f:
                header,first=f.readline(),f.readline()
            for text in (header+first,header+first+first):
                path.write_text(text,encoding="ascii")
                with self.assertRaises(ValueError):
                    read(path,"full")
