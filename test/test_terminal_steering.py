import csv
from pathlib import Path
import re
import subprocess
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from compare_terminal_steering import FULL, SCREEN, run, command, Trial
from report_terminal_steering import records,comparison,select
from compare_shadow_steering import compare
from replay_terminal_misses import trace
from verify_body_images import verify,compare_images,ARC,REDUCED,MANIFEST


class TerminalSteering(unittest.TestCase):
    def test_screening(self):
        for kind,n in (("screen",4),("arc",4),("mount",3)):
            rows=records(kind)
            self.assertEqual(len(rows),n*4*len(SCREEN.split(",")))
        by_key=select(records("arc"),"arc-10",orders=SCREEN)
        self.assertEqual(by_key,select(records("confirm"),"arc-10",orders=SCREEN))

    def test_holdout(self):
        rows=sum((records(n) for n in ("base","confirm","phase","unseen")),[])
        self.assertEqual(len(rows),4800)
        before,after,delta=comparison(rows,40)
        self.assertEqual((before["completed"],after["completed"],delta["gained"],delta["lost"]),(474,478,6,2))
        self.assertEqual((before["wrong"],after["wrong"]),(883,255))
        self.assertEqual(comparison(rows,50)[1]["completed"],480)
        outside=",".join(o for o in FULL.split(",") if o not in SCREEN.split(","))
        for phases,orders,count in (((1,2,3),outside,1188),((0,1,2,3),FULL,1920)):
            a,b,d=comparison(rows,40,phases,orders)
            self.assertEqual(a["runs"],count)
            self.assertEqual(b["runs"],count)
            self.assertEqual(b["completed"]-a["completed"],d["gained"]-d["lost"])
            self.assertEqual(a["faults"]+b["faults"]+a["reverse"]+b["reverse"],0)

    def test_terminal_transition(self):
        case,=[r for r in records("confirm") if int(r["transition_bad_bearings"])]
        self.assertEqual((case["layout"],case["radius_mm"],case["order"]),("C","50","14352"))
        cmd=command(Trial(),case["order"],case["profile"])
        def replay(flag):
            data=subprocess.run([*cmd,flag],capture_output=True,text=True,cwd=ROOT,check=True)
            return [r for r in csv.DictReader(data.stderr.splitlines()) if float(r["width_m"])==5]
        mixed,=[r for r in replay("--sweep-bearing-errors") if r["transition"]=="1"]
        self.assertEqual((mixed["lit"],mixed["active_index"]),("0","5"))
        self.assertEqual(int(mixed["ms"]),int(case["time_ms"])+1)
        events=replay("--finish-trace")
        self.assertEqual([int(e["after_ms"]) for e in events],list(range(5,61,5)))
        self.assertEqual(events[0]["gate"],"1")
        self.assertTrue(all(e["drive"]==e["gate"]=="0" for e in events[1:]))

    def test_replay(self):
        for profile,phase,kind in [("base",0,"base"),("arc-10",0,"confirm"),("arc-10",2,"phase")]:
            selected="23145,31425"
            expected=select(records(kind),profile,phases=(phase,),orders=selected)
            for row in run((profile,"CD",560,40,selected,phase)):
                self.assertEqual({k:str(v) for k,v in row.items()},expected[row["layout"],row["order"],phase,40])

    def test_misses(self):
        with (ROOT/"test/steering-misses.csv").open(encoding="ascii") as f:
            rows=list(csv.DictReader(f))
        closest=[r for r in rows if r["mark"]=="closest"]
        self.assertEqual(len(closest),8)
        for r in closest:
            self.assertEqual((r["lock"],r["drive"]),("0","0"))
            self.assertGreater(float(r["distance_m"]),.040)
        case=next(r for r in records("confirm") if r["outcome"]=="timeout")
        self.assertEqual(trace(case),[r for r in rows if r["profile"]==case["profile"] and r["order"]==case["order"]])

    def test_pairing(self):
        def pair(bias):
            return [(dict(session=1,index=1,odometry=1,gate_requested=1,head_fresh=1,reference_valid=1,
                          detected=1,bearing_cdeg=2600,head_to_body_now_rad=0,steering_bias_rad=bias,
                          yaw_rate_rad_s=1,field_cap_mps=.1),(1,1,0,.01,.01))]
        self.assertEqual(compare(pair(.2),pair(.05),.04,.1,5)["comparable_checkpoints"],0)
        self.assertEqual(compare(pair(0),pair(.05),.04,.1,5)["comparable_checkpoints"],1)
        for first,second,expected in ((.2,.05,1),(.2,.2,0),(0,.05,0),(.2,0,0)):
            report=compare(pair(first),pair(second),.04,.1,5,arc_reference=True)
            self.assertEqual(report["matched_changed_arc_checkpoints"],expected)
        self.assertEqual(compare(pair(.2),pair(.05),.01,.1,5,arc_reference=True)["comparable_checkpoints"],0)

    def test_build_guards(self):
        args=[sys.executable,"tools/build_body_bench.py"]
        for dep in ("core","device","examples","components","cmsis"):
            args.extend(["--"+dep,"."])
        for incompatible in ([],["--shadow-interior-arc","--powered-navigation"],
                             ["--shadow-interior-arc","--powered-wheel"],["--shadow-interior-arc","--imu-capture"],
                             ["--shadow-interior-arc","--radio-channel","42"]):
            p=subprocess.run(args+["--shadow-arc-percent","10",*incompatible],cwd=ROOT,capture_output=True,text=True)
            self.assertEqual(p.returncode,2)
            self.assertNotIn("Missing build dependency",p.stderr)

    def test_shadow_gate(self):
        # Preprocess just the board file to exercise its mode guards without an SDK.
        source=(ROOT/"firmware/body/rt1186_bench.c").read_text(encoding="utf-8")
        body=re.sub(r"^#include .*?$","",source,flags=re.M)
        def preprocess(*flags):
            return subprocess.run(["gcc","-E","-P","-x","c",*flags,"-"],text=True,input=body,capture_output=True)
        shadow="-DRT1186_SHADOW_INTERIOR_ARC"
        self.assertIn("RUN_REQ_PIN, 1u",preprocess().stdout)
        p=preprocess(shadow)
        self.assertEqual(p.returncode,0)
        self.assertIn("nav_request = 3u",p.stdout)
        self.assertNotIn("request == 1u",p.stdout)
        writes=re.findall(r"RGPIO_PinWrite\(RGPIO4, RUN_REQ_PIN, (.*?)\);",p.stdout)
        self.assertEqual(writes,["0u","0u"])
        for mode in ("POWERED_WHEEL_BENCH","POWERED_NAVIGATION","IMU_CAPTURE"):
            self.assertNotEqual(preprocess(shadow,"-DRT1186_"+mode).returncode,0)

    @unittest.skipUnless((ROOT/MANIFEST).exists(),"ELFs distributed in the bring-up archive")
    def test_images(self):
        self.assertEqual(verify()["images"],6)
        with self.assertRaises(ValueError):
            compare_images((ROOT/REDUCED).read_bytes(),(ROOT/ARC).read_bytes())
