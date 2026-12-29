"""Regress the measured-board coordinate and synthetic ARM comparisons without Unicorn."""
import csv
from math import cos, radians, sin, remainder, hypot
import json
from pathlib import Path
import random
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import check_pcb2_side as side
import check_fixed_head_yaw as yaw


def data(path):
    with path.open(encoding="ascii",newline="") as stream:
        return list(csv.DictReader(stream))


def sight(inputs, summary=False):
    code = """
    const {inputs,model,summary}=JSON.parse(require("fs").readFileSync(0,"utf8"));
    const api=require("./tools/pcb2_sight.js"),engine=api.make(model);
    console.log(JSON.stringify(inputs.map(a=>{
      if(summary){
        const [s,h]=api.forward(engine,a);
        const full=[0,-22.5].map(m=>api.scan(engine.prepare(a,m),a.distance,.5).pairs);
        return [a.distance,s.pairs,h.pairs,...full];
      }
      const r=engine.prepare(a,a.mount)();
      return [r.mask,r.possible,r.rows.map(w=>[w.p,w.front,w.edge,w.gap,w.incidence])];
    })));
    """
    payload = json.dumps(dict(inputs=inputs,model=side.make_model(),summary=summary))
    return json.loads(subprocess.check_output(["node","-e",code],input=payload.encode(),cwd=ROOT))


class ObliqueSensitivity(unittest.TestCase):
    def test_all_geometry_columns_and_predictions(self):
        reference = data(side.SAVED)
        self.assertEqual(len(reference),750)
        model = side.make_model()
        counts = []
        results = {}
        for j,(name,outline) in enumerate(side.outlines()):
            actual = list(side.exposures(model,outline))
            self.assertEqual(len(actual),250)
            table = reference[250*j:250*(j+1)]
            for i,((expected,gains), row) in enumerate(zip(actual,table,strict=True),1):
                self.assertEqual((row["synthetic"],row["outline"],int(row["window"])),("1",name,i))
                self.assertTrue(all(float(row[k]) == v for k,v in expected.items()))
                visible = expected["nominal"]
                self.assertEqual(int(row["adjacent"]),int(side.adjacent(visible)))
                self.assertEqual(row["adjacent"],row["detected"])
                self.assertTrue(all(0<=t<=side.PEAK for t in gains))
                flag = expected["nominal"],i
                reading = tuple(row[k] for k in ("detected","bearing_deg","error_deg","interference","peak_counts"))
                self.assertEqual(results.setdefault(flag,reading),reading)
                self.assertEqual(row["interference"],"0")
                if row["detected"]=="1":
                    err = abs(remainder(float(row["bearing_deg"])-expected["angle_deg"],360))
                    self.assertAlmostEqual(err,float(row["error_deg"]),delta=.000011)
                    self.assertTrue(0<float(row["peak_counts"])<=33)
                else:
                    self.assertFalse(row["bearing_deg"] or row["error_deg"] or float(row["peak_counts"]))
            counts.append([sum(side.adjacent(int(r[k])) for r in table) for k in
                           ("nominal","reserve5","common27","union27","no_edge")])
        self.assertEqual(counts,[[135,105,50,185,185],[185,135,120,185,185],[185,135,170,185,185]])

    def test_identical_background(self):
        reference = list(side.samples(0,[0]*8,23))
        self.assertEqual(len(reference),4800)
        self.assertEqual(reference,list(side.samples(255,[0]*8,23)))
        self.assertEqual(reference,list(side.samples(0,[32]*8,23)))
        on = list(side.samples(0b10000001,[32]*8,23))
        for i in range(8):
            self.assertEqual(on[i::8]!=reference[i::8],i in (0,7))
        self.assertTrue(side.adjacent(129))
        self.assertFalse(side.adjacent(65))


BASE = dict(diameter=240,center=120,height=266.9062,light=15,pitch=0,trim=0,azimuth=0,
            distance=300,margin=5,shift=0)


class FixedMount(unittest.TestCase):
    def test_archived_yaw_conversion_and_dark_controls(self):
        results = data(yaw.SAVED)
        self.assertEqual(len(results),500)
        ray = yaw.rays()
        for k,mount in enumerate(yaw.YAW):
            poses = yaw.batch(ray,mount)
            hits = []
            for i,((q,g),r) in enumerate(zip(poses,results[250*k:250*(k+1)],strict=True),1):
                self.assertEqual((r["synthetic"],float(r["mount_deg"]),int(r["window"])),("1",mount,i))
                for key,value in q.items():
                    self.assertEqual(str(value),r[key])
                self.assertEqual(int(r["detected"]),side.adjacent(q["nominal"]))
                if i>246:
                    self.assertEqual((g,r["detected"]),([0.]*8,"0"))
                if r["detected"]=="0":
                    self.assertFalse(any(r[f] for f in ("observed_head_deg","projected_body_deg","err_as_zero_deg","error_deg")))
                    continue
                head = float(r["observed_head_deg"])
                body = remainder(head+mount,360)
                self.assertAlmostEqual(body,float(r["projected_body_deg"]),delta=.000011)
                self.assertAlmostEqual(abs(remainder(body-q["body_deg"],360)),float(r["error_deg"]),delta=.000011)
                self.assertAlmostEqual(abs(remainder(head-q["body_deg"],360)),float(r["err_as_zero_deg"]),delta=.000011)
                if q["distance_mm"]==300:
                    hits.append(r)
            self.assertEqual(len(hits),(28,41)[k])
            self.assertAlmostEqual(max(float(r["error_deg"]) for r in hits),(8.93906,4.57331)[k])
            if k:
                self.assertAlmostEqual(max(float(r["err_as_zero_deg"]) for r in hits),26.926)

    def test_same_full_circle_coverage(self):
        counts = list(yaw.compare())
        self.assertIn((300,28,41,616),counts)
        self.assertIn((275,2,41,408),counts)
        self.assertEqual(counts[:4],[(d,0,0,0) for d in (200,240,250,260)])
        runs = sight([{**BASE,"distance":d} for d in side.DISTANCES],True)
        for row,(d,s,h,full) in zip(runs,counts,strict=True):
            self.assertEqual(row,[d,s,h,full,full])

    def test_vehicle_pitch_and_local_trim(self):
        """Rebuild orthonormal PCB axes in vehicle coordinates (no inverse rotation)."""
        model = side.make_model()
        half = model["thickness"]/2
        _,outline = next(side.outlines())
        layout = tuple(side.windows(model,outline,(0,0,0)))
        rnd = random.Random(2841)
        args = [{**BASE,"distance":rnd.uniform(195,620),"azimuth":rnd.uniform(-180,180),
                 "mount":rnd.choice([-22.5,22.5,0,90,180]), "pitch":rnd.uniform(-12,12),
                 "trim":rnd.uniform(-3,3), "shift":rnd.uniform(-20,20)} for _ in range(100)]
        for a,(reserved,visible,rows) in zip(args,sight(args),strict=True):
            p,y,t,angle = [radians(a[k]) for k in ["pitch","mount","trim","azimuth"]]
            xp = (cos(p),0,-sin(p))
            zp = (sin(p),0,cos(p))
            x0 = (cos(y)*xp[0],sin(y),cos(y)*xp[2])
            y0 = (-sin(y)*xp[0],cos(y),-sin(y)*xp[2])
            x1 = tuple(cos(t)*x0[i]-sin(t)*zp[i] for i in range(3))
            z1 = tuple(sin(t)*x0[i]+cos(t)*zp[i] for i in range(3))
            h = a["height"]-a["center"]-.5-half
            o = [h*zp[i]+a["shift"]*x0[i]+half*z1[i] for i in range(3)]
            lamp = (a["distance"]*cos(angle),a["distance"]*sin(angle),a["light"]-a["center"])
            src = [sum((lamp[i]-o[i])*c[i] for i in range(3)) for c in (x1,y0,z1)]
            yes = margin = 0
            for j,(w,(pos,front,edge,gap,incidence)) in enumerate(zip(layout,rows,strict=True)):
                x,b,z,nx,ny = w.pos
                target = [o[i]+x*x1[i]+b*y0[i]+z*z1[i] for i in range(3)]
                self.assertLess(hypot(*(pos[i]-target[i] for i in range(3))),1e-7)
                length = hypot(*(lamp[i]-pos[i] for i in range(3)))
                normal = sum((lamp[i]-pos[i])*(nx*x1[i]+ny*y0[i]) for i in range(3))
                self.assertAlmostEqual(normal/length,cos(radians(incidence)),places=7)
                code = side.clear_window(w.pos,src,outline,w.edges)
                self.assertEqual((front,edge),(code>0,code==1))
                if code==2 and gap>0:
                    yes |= 1<<j
                    if gap>a["margin"]:
                        margin |= 1<<j
            self.assertEqual((margin,yes),(reserved,visible))


if __name__ == "__main__":
    unittest.main()
