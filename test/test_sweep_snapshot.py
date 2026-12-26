"""SWP1 capture validation, repeatability, clock fitting and error handling."""
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
from zlib import crc32

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import check_sweep_capture as sc
from measure_sweep_clock import analyze_targets, estimate, measure


def tone(hz=39000,ppm=500,seq=0,second=0):
    for j in range(600):
        t=(80*j+2*min(j%75,75-j%75))/(12000000*(1+ppm/1e6))
        for c in range(8):
            dx=1.18-c*math.pi/4
            phi=math.tau*(t+c*6.2e-7)
            yield round(2025+(70+3*seq)*max(0,math.cos(dx))*math.cos(phi*hz+seq*.7)+
                        second*math.cos(phi*(hz+500)))


def raw(samples):
    return sc.RAW.pack(*[(0x82000000 if i%8==7 else 0x81000000 | (i%8)<<20) | x<<3
                         for i,x in enumerate(samples)])


def reseal(data):
    tmp=bytearray(data)
    struct.pack_into("<I",tmp,116,sc.dump_crc(tmp))
    return bytes(tmp)


def patch(data,offset,value):
    tmp=bytearray(data)
    struct.pack_into("<I",tmp,offset,value)
    return reseal(tmp)


def dark():
    start=0xffffc000
    stamps=[(start+20+80*j+2*min(j%75,75-j%75))&sc.MAX for j in range(600)]
    elapsed=20+47922+112
    h=sc.HEADER.pack(sc.OK,0,sc.MAX,12000000,96000000,600,8,start,(start+elapsed)&sc.MAX,0,0,0,
                     0,4800,600,0,1,0,1,1,200000,0,0,0,0,0,0,crc32(sc.coefficients()),
                     crc32(bytes(448)),0,stamps[-1],1,elapsed*8,25000,100,(100-elapsed*8)&0xffffff)
    return reseal(h+sc.STAMPS.pack(*stamps)+raw([2048]*4800))


class SweepFixture(unittest.TestCase):
    def test_swd_and_replay(self):
        data=dark()
        self.assertEqual(sc.SIZE,21744)
        self.assertEqual(sc.HEADER.size,144)
        with tempfile.TemporaryDirectory() as d:
            exe=sc.build("gcc",d)
            result=sc.replay(data,exe,d)
            self.assertEqual(result["first_to_last_ticks"],47922)
            self.assertIsNone(result["bearing_deg"])
            self.assertEqual(result["min_adc"],[2048]*8)
            dest=Path(d)/"channels.csv"
            sc.export_csv(dest,data)
            with dest.open(newline="") as f:
                logs=list(csv.DictReader(f))
            self.assertEqual(len(logs),600)
            self.assertEqual(logs[-1]["relative_ticks"],"47922")
            self.assertEqual(logs[0]["interval_ticks"],"")
            self.assertRaises(FileExistsError,sc.export_csv,dest,data)
            self.assertRaisesRegex(ValueError,"Q5",sc.replay,patch(data,112,1234),exe,d)
            self.assertRaisesRegex(ValueError,"decision",sc.replay,patch(data,88,1),exe,d)
            self.assertRaisesRegex(ValueError,"Q5",sc.replay,reseal(data[:-19200]+raw(tone(40000))),exe,d)

    def test_mutations(self):
        data=dark()
        for offset,value in ((0,0),(4,1),(8,0),(12,12000001),(16,48000000),(20,599),(24,7),(36,1),
                             (40,2),(44,1),(48,1),(52,4799),(56,599),(60,3),(64,0),(68,2),(72,2),(76,0),
                             (80,0),(84,1),(88,4),(92,1),(96,0x7fc00000),(108,0),(120,1),(124,0),
                             (128,0),(132,0),(136,0),(140,1),(144,0),(144+4*151,1),
                             (144+2400,0x81000000),(144+2400+4*7,0x81001234),(sc.SIZE-4,0x82010000)):
            with self.subTest(offset=offset):
                self.assertRaises(ValueError,sc.validate,patch(data,offset,value))
        for invalid in (data[1:],data+b"x",data[:-1]+b"x"):
            self.assertRaises(ValueError,sc.validate,invalid)
        self.assertRaisesRegex(ValueError,"spacing",sc.validate,patch(patch(data,0,sc.FAILED),4,8))

    def test_host_correction(self):
        with tempfile.TemporaryDirectory() as d:
            for bad in [True,-30501,30501,250.1]:
                self.assertRaises(ValueError,sc.build,"gcc",d,bad)
            for ppm in (-30000,-4000,0,4000,30000):
                exe=sc.build("gcc",d,ppm)
                row,q5=sc.decode(list(tone(40000,ppm,1)),exe,d)
                self.assertEqual(row[:3],["0","0","1"])
                self.assertAlmostEqual(math.degrees(float(row[3])),math.degrees(1.18),delta=.25)
                self.assertEqual(len(q5),112)
                if ppm==0:
                    baseline=sc.build("gcc",d)
                    self.assertEqual((row,q5),sc.decode(list(tone(40000,0,1)),baseline,d))
                shot=list(tone(40000,ppm,1))
                shot[303]=4095
                self.assertEqual(sc.decode(shot,exe,d)[0][:3],["1","0","0"])

    def test_clock_fit(self):
        data=dark()[:-19200]
        for ppm in (-30000,-500,-250,0,500,4000,30000):
            r=estimate(reseal(data+raw(tone(39200,ppm,2))),39200)
            self.assertAlmostEqual(r["timer_ppm"],ppm,delta=3)
        for values in (tone(39000,0,0,80), [2048]*4800, [2048 if i%8 else 2176-(i%17)*15 for i in range(4800)]):
            self.assertRaises(ValueError,estimate,reseal(data+raw(values)),39000)
        for invalid in (float("nan"),float("inf"),30000):
            self.assertRaises(ValueError,estimate,dark(),invalid)
        self.assertRaises(ValueError,measure,[(39000,[]),(39050,[])],10,None,None)

    def test_modes(self):
        command=[sys.executable,"tools/build_head_bench.py","--sdk",".","--cmsis",".","--sweep-snapshot"]
        for flags in [[],["--direct-3v3","--radio-channel","42"],
                      *[["--direct-3v3","--"+f] for f in ("calibration","alias-diagnostic","snapshot",
                         "dual-snapshot","profile-snapshot","coherent-150k","uart-150k","nrf24l01",
                         "queued-uart","carrier-check","bearing-check","reject-10k","reference-fold")]]:
            r=subprocess.run(command+flags,capture_output=True,cwd=ROOT)
            self.assertEqual(r.returncode,2)
            self.assertIn(b"--sweep-snapshot requires",r.stderr)

    def test_arm(self):
        try:
            import check_sweep_arm as arm
            import verify_sweep_image as verify
        except ImportError as exc:
            self.skipTest(str(exc))
        elf=verify.DEFAULT/(verify.NAME+".elf")
        if not elf.is_file():
            self.skipTest("ARM build is included in the bring-up ZIP")
        self.assertEqual(verify.inspect(verify.DEFAULT),json.loads(elf.with_suffix(".json").read_bytes()))
        self.assertEqual(sha256(elf.read_bytes()).hexdigest(),verify.inspect(verify.DEFAULT)["elf_sha256"])
        def capture(hz,ppm,n):
            cpu=arm.Sweep(elf)
            return cpu.finish(cpu.capture(tone(hz,ppm,n)))
        with tempfile.TemporaryDirectory() as d:
            exe=sc.build("gcc",d)
            groups=[(hz,[capture(hz,500,n) for n in range(3)]) for hz in (39000,41000)]
            report=measure(groups,20,exe,d)
            self.assertAlmostEqual(report["timer_ppm"],500,delta=3)
            shot=capture(40000,500,1)
            fit=analyze_targets(groups,20,"gcc",d,[shot,dark()])
            self.assertAlmostEqual(fit["host_fit_ppm"],500,delta=3)
            a,b=fit["comparisons"]
            self.assertAlmostEqual(a["host_only"]["bearing_deg"],math.degrees(1.18),delta=.25)
            self.assertEqual(a["sha256"],sha256(shot).hexdigest())
            self.assertFalse(b["host_only"]["detected"])
            self.assertIsNone(b["delta_deg"])
            for shots in ([groups[1][1][1]],[shot,shot]):
                self.assertRaisesRegex(ValueError,"repeats",analyze_targets,groups,20,"gcc",d,shots)
            self.assertRaisesRegex(ValueError,"Repeated",measure,[(39000,groups[0][1]),(41000,groups[0][1])],20,exe,d)
            self.assertRaisesRegex(ValueError,"disagreement",measure,[groups[0],
                (41000,[capture(41000,-500,n) for n in range(3)])],20,exe,d)
        arm.run(elf,"gcc")


if __name__=="__main__":
    unittest.main()
