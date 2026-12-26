import csv
from hashlib import sha256
import json
from math import radians,cos,sin
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from compare_edge_courses import FULL, HOLDOUT, SHAPES, finish, plan, simulate, write_geometry
from check_window_exports import check, pcb2, load_archive, contour, geometry, segment_hits
from check_close_optics import clear_window


def records(name):
    with (ROOT/"test"/f"head-edge-{name}.csv").open(encoding="ascii") as f:
        return list(csv.DictReader(f))


def strings(rows):
    return [{k:str(v) for k,v in r.items()} for r in rows]


class EdgeCourses(unittest.TestCase):
    def test_exports(self):
        folder=ROOT/"hardware/PCB/光窗对照试样"
        report=json.loads((folder/"checks.json").read_text(encoding="ascii"))
        for name in ("wide","extra"):
            for f in (folder/f"PCB2-{name}.eprj2",folder/f"{name}-review.zip"):
                self.assertEqual(sha256(f.read_bytes()).hexdigest(),report[f.name])
        for i,name in enumerate(("stock","wide","extra")):
            data=pcb2() if i==0 else (folder/f"{name}-review.zip").read_bytes()
            results=check(data,name)
            expected = report["screens"][i]
            if name=="stock" and results["sha256"]==report["bundle_stock_sha256"]:
                # Different EasyEDA export, same effective drawing commands.
                expected = dict(expected,sha256=report["bundle_stock_sha256"])
            self.assertEqual(results,expected)
            self.assertGreater(results["pad_gap_mm"],.30)
            self.assertTrue(all(r["screened_gap_mm"]>=.25 for r in results["layers"].values()))
        with self.assertRaises(ValueError):
            check(pcb2(),"wide")
        self.assertFalse(segment_hits(.3,.7,0,0,[(0,0,1,1)]))
        self.assertTrue(segment_hits(.3,.3,0,0,[(0,0,1,1)]))

    def test_against_python_rays(self):
        # The host C filter must agree with the original independent geometry
        # test on rays that enter, leave or pass entirely above the substrate.
        rng=random.Random(7302)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)
            (path/"probe.c").write_text(
                '#include <stdio.h>\n#include "optical_edge.h"\n'
                'int main(void){unsigned i;double x,y,z;while(scanf("%u%lf%lf%lf",&i,&x,&y,&z)==4)'
                'printf("%d\\n",board_shadow(i,x,y,z));return 0;}\n',encoding="ascii")
            for variant in SHAPES:
                write_geometry(path,variant)
                exe=path/"probe.exe"
                subprocess.run(["gcc","-std=c11","-O2","-Itest","-I",directory,str(path/"probe.c"),
                                "-lm","-o",str(exe)],check=True,cwd=ROOT)
                windows,edges=geometry(load_archive()[0] if variant=="stock" else contour(*SHAPES[variant]))
                commands,reference=[],[]
                for i,(w,_) in enumerate(windows):
                    for _ in range(300):
                        az=radians(i*45+rng.uniform(-89.95,89.95))
                        length=10**rng.uniform(0,4)
                        dx,dy,dz=length*cos(az),length*sin(az),-rng.uniform(25,350)
                        commands.append(f"{i} {dx} {dy} {dz}\n")
                        lamp=(w[0]+dx,w[1]+dy,w[2]+dz)
                        reference.append(int(clear_window(w,lamp,edges,edges)==1))
                result=subprocess.check_output([str(exe)],input="".join(commands),text=True)
                self.assertEqual(list(map(int,result.splitlines())),reference,variant)
                self.assertGreater(sum(reference),0)

    def test_groups(self):
        for name in ("full","screen"):
            rows=records(name)
            orders=(FULL if name=="full" else HOLDOUT).split(",")
            size=2*len(orders)
            self.assertEqual(len(rows),size*len(plan(name)))
            for i,(edge,retained,layouts,step,radius) in enumerate(plan(name)):
                section=rows[size*i:size*(i+1)]
                self.assertEqual({(r["layout"],r["order"]) for r in section},
                                 {(a,b) for a in layouts for b in orders})
                for r in section:
                    self.assertEqual((r["edge"],float(r["shadow_retained"]),r["layouts"],
                                      int(r["scan_step_ns"]),int(r["radius_mm"])),(edge,retained,layouts,step,radius))
                    self.assertEqual((r["wheel_fault"],r["near_reverse_ticks"]),("0","0"))
                    self.assertEqual(r["outcome"]=="complete",r["triggers"]=="5")
        full=records("full")
        for radius,counts in (("50",[475,480,480]),("40",[444,474,469])):
            self.assertEqual([sum(r["outcome"]=="complete" for r in full
                                  if r["edge"]==edge and r["radius_mm"]==radius)
                              for edge in ("stock","wide","extra")],counts)

    def test_replay(self):
        for name,spec,orders in (("screen",("medium",.1,"CD",560,50),"12453,35412"),
                                 ("full",("wide",0,"EF",700,40),"13542,54321"),
                                 ("full",("extra",0,"CD",560,40),"12345,51243")):
            rows=simulate(spec,orders)
            expected=[r for r in records(name) if r["edge"]==spec[0] and float(r["shadow_retained"])==spec[1]
                      and r["layouts"]==spec[2] and int(r["radius_mm"])==spec[4] and r["order"] in orders.split(",")]
            self.assertEqual(strings(rows),expected)

    def test_finish(self):
        events=records("finish")
        bad=[r for r in records("full") if int(r["transition_bad_bearings"])]
        self.assertEqual(len(bad),3)
        self.assertEqual(len(events),36)
        for i,case in enumerate(bad):
            self.assertEqual(strings(finish(case)),events[12*i:12*(i+1)])
        self.assertEqual(sum(int(r["gate"]) for r in events),1)
        self.assertTrue(all(r["drive"]==r["gate"]=="0" for r in events if int(r["after_ms"])>=10))
