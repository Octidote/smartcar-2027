from collections import Counter
import csv
import math
from pathlib import Path
from struct import iter_unpack, unpack_from
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import build_pitch_washers as fixture
from compare_fixed_pitch import plan, run, parameters, screen_orders
from report_fixed_pitch import cases, original, compare, describe, key


class PitchTests(unittest.TestCase):
    def test_coverage(self):
        for kind,n in [("normal",960),("full",3840),("screen",384),("stress",600),("level",1920)]:
            groups=cases(kind)
            self.assertEqual(sum(len(d) for g in groups.values() for d in g.values()),n)
            for (_,radius),g in groups.items():
                for data in g.values():
                    s=describe(data)
                    self.assertEqual((s["reverse"],s["faults"]),(0,0))
                if kind=="level":
                    self.assertEqual(len(g["level"]),480)
                    delta=compare(g["fixed"],g["level"])
                    self.assertEqual(delta["median_delta_ms"],8)
                    self.assertEqual((delta["gained"],delta["lost"]),(1,4) if radius==40 else (0,0))
                else:
                    compare(g[0],g[-2])

    def test_fixed(self):
        g,=cases("full").values()
        s,=cases("screen").values()
        for angle in (0,-2):
            self.assertEqual(s[angle],{k:g[angle][k] for k in s[angle]})
        base=original(40)
        self.assertEqual([describe(v)["completed"] for v in (base,g[0],g[-2])],[1908,1894,1920])
        self.assertEqual(compare(g[0],g[-2])["median_delta_ms"],-28)
        screened=set(screen_orders().split(","))
        holdout={k:r for k,r in base.items() if k[1] not in screened}
        self.assertEqual(describe(holdout)["completed"],1728)
        self.assertEqual(compare(holdout,{k:g[-2][k] for k in holdout})["shorter"],1548)
        for (env,radius),groups in cases("stress").items():
            self.assertTrue(all(k[1] not in screened for k in groups[0]))
            if env[1]==0:
                self.assertEqual(compare(groups[0],groups[-2])["lost"],1)

    def test_approach(self):
        with (ROOT/"test/steering-misses-arc10.csv").open(encoding="ascii") as f:
            closest=[r for r in csv.DictReader(f) if r["mark"]=="closest"]
        self.assertEqual(len(closest),12)
        self.assertEqual({(r["layout"],r["order"],int(r["phase"]),40) for r in closest},
                         {k for k,r in original(40).items() if r["outcome"]!="complete"})
        self.assertTrue(all(float(r["distance_m"])>.04 and r["drive"]=="0" for r in closest))

    def test_replay(self):
        for kind,spec,env in [
            ("full",(-2,2,"EF",700,40,"23415",3),(0,5,2,.025)),
            ("stress",plan("stress")[1],(0,0,2,.025)),
            ("level",(0,4,"CD",560,40,"23415",0,"level"),(0,5,2,.025))]:
            data=cases(kind)[env,40]["level" if kind=="level" else -2]
            for r in run(spec):
                self.assertEqual({k:str(v) for k,v in r.items()},data[key(r)])

    def test_switch(self):
        rows=[r for name in ("screen","normal","level") for g in cases(name).values()
              for d in g.values() for r in d.values() if int(r["transition_bad_bearings"])]
        gates={"34512":"0","13425":"1","54312":"1","24135":"0"}
        self.assertCountEqual([r["order"] for r in rows],list(gates))
        for row in rows:
            layout,order,phase,radius=key(row)
            gate=gates[order]
            cmd=parameters((int(row["pitch_deg"]),int(row["rise_mm"]),row["layouts"],int(row["scan_step_ns"]),
                            radius,order,phase,row["mode"]))[1]
            def events(flag):
                raw=subprocess.run(cmd+[flag],cwd=ROOT,text=True,capture_output=True,check=True)
                return [r for r in csv.DictReader(raw.stderr.splitlines()) if float(r["width_m"])==(5 if layout=="E" else 7)]
            event,=[r for r in events("--sweep-bearing-errors") if r["transition"]=="1"]
            self.assertEqual((event["active_index"],event["lit"]),("5","0"))
            self.assertEqual(int(event["ms"]),int(row["time_ms"])+1)
            samples=events("--finish-trace")
            self.assertEqual([int(s["after_ms"]) for s in samples],list(range(5,61,5)))
            self.assertEqual(samples[0]["gate"],gate)
            self.assertTrue(all(r["drive"]==r["gate"]=="0" for r in samples[1:]))


class WasherTests(unittest.TestCase):
    def test_files(self):
        with TemporaryDirectory() as tmp:
            directory=Path(tmp)
            fixture.generate(directory)
            svg=ElementTree.parse(directory/"PCB2-fit-A4.svg").getroot()
            self.assertEqual((svg.get("width"),svg.get("height")),("210mm","297mm"))
            for f in directory.iterdir():
                self.assertEqual(f.read_bytes(),(fixture.FOLDER/f.name).read_bytes())
            for f in directory.glob("*.stl"):
                buf=f.read_bytes()
                self.assertEqual(len(buf),84+50*unpack_from("<I",buf,80)[0])
                edges=Counter()
                for rec in iter_unpack("<12fH",buf[84:]):
                    n,a,b,c=(fixture.Vec(*rec[i:i+3]) for i in (0,3,6,9))
                    self.assertGreater((b-a).cross(c-a).dot(n),1e-8)
                    edges.update([(a,b),(b,c),(c,a)])
                for (x,y),count in edges.items():
                    self.assertEqual((count,edges[y,x]),(1,1))

    def test_fit(self):
        T=fixture.PCB_THICKNESS
        for x in (-24,-22,-20,20,22,24):
            self.assertAlmostEqual(fixture.above(x),fixture.under(-x))
            self.assertAlmostEqual(fixture.under(x)+T/math.cos(fixture.ANGLE)+fixture.above(x),T+4)
        self.assertGreater(fixture.RADIUS*math.cos(math.radians(36))-fixture.BORE,.6)
        self.assertAlmostEqual(fixture.screen(0,0)["cell_min"],1.2)
        s=fixture.screen()
        self.assertGreater(s["cell_min"],2.6)
        for h in s["mounts"].values():
            self.assertGreater(h["shank_margin"],.20)
            self.assertGreater(h["pad_margin"],.55)
        self.assertEqual({p["pin"] for p in s["pin_envelopes"]},
                         {"J201_1","J201_2"}|{f"J1_{i}" for i in range(1,10)})
