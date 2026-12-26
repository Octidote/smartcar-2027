"""Guard the experimental pairing and exercise executable routes independently."""
from io import StringIO
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import check_near_beacon as near
import check_sweep_clearance as clearance
import compare_guard_finish as finish
import compare_bench160_level as bench160
import compare_sweep_bias as bias
import compare_sweep_level as levels
import compare_sweep_poses as poses
import compare_timer_drift as drift
import compare_weak_guard as guards
from compare_phase_mix import simulate
from compare_scan_phase import rows


class SweepComparison(unittest.TestCase):
    def data(self,name):
        return rows(ROOT/"test"/("sweep-"+name+".csv"))

    def tamper(self,check,data,**values):
        self.assertRaises(ValueError,check,data[1:])
        self.assertRaises(ValueError,check,[data[0],data[0],*data[2:]])
        for key,value in values.items():
            with self.subTest(key=key):
                self.assertIn(key,data[0])
                self.assertRaises(ValueError,check,[dict(data[0],**{key:value}),*data[1:]])

    def test_pitch_table(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/"俯仰实测空表.csv"
            args=(path,75.0,4.0,.5,-2.0,5.0)
            near.prepare_pitch_manifest(*args)
            self.assertRaises(FileExistsError,near.prepare_pitch_manifest,*args)
            t=near.read_manifest(path,check_data=False)
            self.assertEqual(len(t),6)
            self.assertEqual({g[1] for g,states in t.values()},{-2,3,-7})
            self.assertEqual({g[2] for g,states in t.values()},{0,22.5})
            self.assertEqual(sum(len(entry["missing"]) for entry in near.capture_inventory(t).values()),36)
            near.check_geometry_pairs(t,[("centre-"+view,tilt+"-"+view)
                                        for view in ("front","between") for tilt in ("up","down")])
            self.assertRaises(ValueError,near.check_geometry_pairs,t,[("centre-front","up-between")])
            self.assertRaises(ValueError,near.check_geometry_pairs,t,[("centre-front","up-front")],height=True)
            for v in [(0,4,.5,-2,5),(75,11,.5,0,5),(75,4,12,-2,5),(75,4,.5,-2,14),(75,4,.5,-2,0),
                      (75,4,float("nan"),-2,5)]:
                self.assertRaises(ValueError,near.prepare_pitch_manifest,path,*v)
            master=ROOT/"hardware/结构/PCB2倾角试样"/path.name
            self.assertEqual(path.read_text(encoding="utf-8-sig"),master.read_text(encoding="utf-8-sig"))

    def test_actual_mounts(self):
        mounts,pins=clearance.hardware()
        self.assertEqual(len(pins),389)
        fixture=clearance.screen(mounts,2,-2,-2)
        self.assertAlmostEqual(fixture["blank_mm"],2.606,places=3)
        self.assertGreater(fixture["vertical_shank_mm"],0)
        lo,hi=clearance.relative_bounds(0,-2,0)
        self.assertEqual((lo,hi),(-7,3))
        full=clearance.screen(mounts,4,lo,hi)
        self.assertLess(full["vertical_shank_mm"],0)
        self.assertAlmostEqual(full["post_mm"],.986,places=3)
        self.assertLess(clearance.screen(mounts,2,lo,hi)["post_mm"],0)
        for tilt in (-6,0,6):
            lo,hi=clearance.relative_bounds(tilt,-2,60)
            a=-2
            for j in range(1,1501):
                a+=(1-math.exp(-5/60))*(-2-tilt-5*math.sin(j*math.tau*.01)-a)
                self.assertTrue(lo-1e-8<=a<=hi+1e-8)
        self.assertRaises(ValueError,clearance.screen,mounts,4,-23,6)
        output=StringIO()
        clearance.emit(output)
        self.assertEqual(output.getvalue(),(ROOT/"hardware/结构/PCB2倾角试样/俯仰行程.csv").read_text(encoding="ascii"))

    def test_pose_pairs(self):
        data=self.data("level-poses")
        t=poses.group(data)
        self.assertEqual(len(t["spaced"]),5120)
        for g in t.values():
            self.assertEqual(poses.summary(g)["windows"],1280000)
        result=poses.paired(t["spaced"],t["servo60"])
        self.assertEqual([result[k] for k in ("better","same","worse","net")],[216,4510,394,-882])
        self.tamper(poses.group,data,level_ms=1,pitch_deg=2,rise_mm=7,windows=248,wrong=-1,max_unusable_ms=7)
        self.assertRaises(ValueError,poses.paired,t["spaced"],{})

    def test_level_pairs(self):
        data=self.data("level-all")
        t=levels.group(data)
        self.assertEqual(len(data),15360)
        self.assertEqual([levels.summary(t[40,m].values())["completed"] for m in levels.MOUNTS],
                         [1918,1919,1919,1918])
        self.assertEqual([levels.paired(t[r,"spaced"],t[r,"servo60"])["longer"] for r in (40,50)],[1102,1041])
        self.tamper(levels.group,data,rise_mm=9,pitch_deg=0,wave_deg=3,transport_ms=2,
                    near_wrong_ticks=-2,level_ms=60,max_missed_frames=99999,shell_bad_bearing=99999)
        for r in levels.trial(("current",40,0,("CD",560)),"12345"):
            self.assertEqual({k:str(v) for k,v in r.items()},t[40,"current"][0,r["layout"],"12345"])

    def test_quiet_base(self):
        group=[]
        for name in ("spaced","servo60","ideal"):
            result=levels.trial((name,50,1,("EF",700)),"12453",wave=0)
            group.append([{k:v for k,v in r.items() if k not in ("mount","level_ms","mode")} for r in result])
        self.assertEqual(group[0],group[1])
        self.assertEqual(group[1],group[2])

    def test_bias_controls(self):
        data=self.data("level-bias")
        t=bias.group(data)
        self.assertEqual(len(data),3600)
        self.tamper(bias.group,data,level_ms=60,pitch_deg=4,wave_deg=9,edge="other",radius_mm=50)
        extra=self.data("level-trim")
        trims=bias.group(extra,trim=True)
        self.assertEqual(len(extra),960)
        self.tamper(lambda d:bias.group(d,trim=True),extra,pitch_deg=1,bias_deg=0)
        for (edge,b,mode),records in trims.items():
            self.assertEqual(records.keys(),t[edge,b,"level"].keys())
            for r in records.values():
                self.assertLess(float(r["pitch_deg"])*b,0)
        for r in bias.run(("stock",6,"level",1,("CD",560)),"12453"):
            self.assertEqual({k:str(v) for k,v in r.items()},t["stock",6,"level"][1,r["layout"],"12453"])

    def test_other_orders(self):
        data=self.data("level-confirm")
        def read(d):
            return bias.group(d,bias.UNUSED,(2,),confirmation=True)
        t=read(data)
        self.assertEqual(len(data),10080)
        self.assertEqual(len(set(bias.ORDERS.split(",")) & set(bias.UNUSED.split(","))),0)
        self.assertEqual(len(set(bias.UNUSED.split(","))),105)
        self.assertEqual([levels.summary(t["stock",6,s].values())["completed"]
                          for s in ("flat","level","fixed3","fixed6")],[338,404,384,405])
        self.tamper(read,data,pitch_deg=-2,level_ms=2,capture_phase_ms=0,bias_deg=8)
        for r in bias.confirm(("stock",0,"fixed6",2,("EF",700)),"12345"):
            self.assertEqual({k:str(v) for k,v in r.items()},t["stock",0,"fixed6"][2,r["layout"],"12345"])

    def test_fixed_clock(self):
        data=self.data("level-160")
        t=bench160.group(data)
        self.assertEqual(len(data),1440)
        self.assertEqual([bench160.describe(t["stock",0,s,m])["completed"]
                          for s in bench160.LEVELS for m in bench160.MODES],[4,12,59,55])
        self.tamper(bench160.group,data,rate=150000,threshold=3,retention=.01,level_ms=0,rise_mm=2)
        for r in bench160.run(("stock",0,.025,"flat",("CD",560)),"12453"):
            self.assertEqual({k:str(v) for k,v in r.items()},t["stock",0,.025,"flat"][r["layout"],"12453"])
        for opts in ([],["--reject-10k"],["--reject-10k","--stream-150k"],
                     ["--reject-10k","--sweep-head-min-amplitude","3"]):
            cmd=[sys.executable,"tools/check_firmware.py","--sweep-courses","--sweep-uart","jitter",
                 "--bench160-step-ns","782" if opts==["--reject-10k"] else "560",*opts]
            result=subprocess.run(cmd,cwd=ROOT,capture_output=True)
            self.assertEqual(result.returncode,2)
            self.assertIn(b"--bench160-step-ns needs",result.stderr)

    def test_guard_finish(self):
        data=self.data("guard-routes")
        t=finish.validate(data)
        finish.check_baseline(t)
        self.assertEqual(len(data),3840)
        self.assertEqual(finish.stats(t[12,40])["completed"],479)
        self.assertEqual(t[12,40]["D","23415"]["outcome"],"timeout")
        self.assertEqual(finish.stats(t[18,50])["at5"],48)
        self.tamper(finish.validate,data,guard=1,first_rx_rel_ms=100,last_gate_ms=60,first_lock=-3,first_travel_m="nan")
        for r in guards.field((12,40,0,("CD",560)),"23415"):
            self.assertEqual({k:str(v) for k,v in r.items()},t[12,40][r["layout"],"23415"])

    def test_sensitivity(self):
        data=self.data("clock-drift")
        t=drift.verify(data)
        self.tamper(drift.verify,data,trials=128,worst_run=8,any_wrong_forward=3000)
        self.assertEqual(t[0,"mixed","cold"]["any_wrong"],0)
        self.assertEqual(t[-500,"mixed","cold"]["any_wrong"],38)
        for label,e,expected in [("minus100",-100,21),("plus100",100,29)]:
            fitted=self.data("clock-"+label)
            base=drift.verify(fitted,e)
            self.assertRaises(ValueError,drift.verify,fitted,-e)
            guards_data=self.data("guard-"+label)
            table=guards.evaluate(guards_data,e)
            self.assertEqual(sum(table["guard18"][p,"mixed","cold"]["any_wrong"] for p in drift.PPM),expected)
            self.assertEqual(sum(base[p,"alias","cold"]["any_wrong"] for p in drift.PPM),0)
            self.assertGreater(sum(base[p,"alias","warm"]["any_wrong"] for p in drift.PPM),0)
            self.assertRaises(ValueError,guards.evaluate,guards_data,-e)
            self.tamper(lambda q:guards.evaluate(q,e),guards_data,guard="guard7",estimate_ppm=12,bad_ticks=999999)
        for options in ({"fit_ppm":20},{"timer_ppm":10},{"weak_guard":True},
                        {"clock":"sweep","timer_ppm":30001},{"clock":"sweep","fit_ppm":30501}):
            self.assertRaises(ValueError,simulate,**options)

    def test_weak_history(self):
        with tempfile.TemporaryDirectory() as d:
            exe=Path(d)/"guard.exe"
            subprocess.run(["gcc","-O2","-std=c11","-Werror","-Wall","-Wextra","-Wconversion","-pedantic",
                            "-Ifirmware/head","test/sweep_guard_check.c","-lm","-o",exe],cwd=ROOT,check=True)
            subprocess.run([exe],cwd=ROOT,check=True)


if __name__=="__main__":
    unittest.main()
