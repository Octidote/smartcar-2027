"""No RF hardware required. Exercise NRF1 driver, SWD checks and build isolation."""
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from check_nrf_capture import (BENCH, QUEUE, HEAD, RX, TRACE, ROW, SEED, SESSION, WINDOWS, inspect,
                               fold, encode)


def synthetic(lit=True):
    n=WINDOWS
    quality,angle=(93,-17900) if lit else (0,0)
    trace=bytearray(TRACE.pack(SESSION,42,n,0))
    digest=SEED
    start=0xfffff000
    for i in range(1,n+1):
        end=(start+4*(i-1)) & 0xffffffff
        trace.extend(ROW.pack(end,i,3,angle,quality,min(i,3) if lit else 0,0,int(lit),0))
        digest=fold(digest,encode(i,int(lit),3,angle,quality))
    return [BENCH.pack(9,n,n if lit else 0,0,0,0,24000,0,0,80,0),
            QUEUE.pack(4,200,4200,5000,0,0,0),HEAD.pack(n,0,43000,n,SESSION,42,digest,n),
            RX.pack(1,0,0,0,0,12000,n,0,0,4,end,end+100,n,3,angle,quality),trace]


class Nrf(unittest.TestCase):
    def test_full(self):
        self.assertEqual(inspect(*synthetic(),bearing=180)["locked"],2498)
        self.assertEqual(inspect(*synthetic(False))["detections"],0)
        for mode,angle in [(False,45),(True,0),(True,None),(True,float("nan"))]:
            self.assertRaises(ValueError,inspect,*synthetic(mode),bearing=angle)

    def test_corruption(self):
        data=synthetic()
        for n in range(5):
            self.assertRaises(ValueError,inspect,*[d[:-1] if i==n else d for i,d in enumerate(data)],bearing=180)
        for index,change in [(0,0),(0,8),(0,16),(1,20),(2,4),(2,16),(2,20),(2,24),(2,28),(3,1),(3,2),
                             (3,4),(3,12),(3,16),(3,20),(3,24),(3,28),(3,36),(4,0),(4,8),(4,12),
                             (4,20),(4,22),(4,24),(4,26),(4,27),(4,28),(4,30),(4,31)]:
            with self.subTest(record=index,offset=change):
                changed=list(data)
                changed[index]=bytearray(data[index])
                changed[index][change]^=1
                self.assertRaises(ValueError,inspect,*changed,bearing=180)
        self.assertRaises(ValueError,inspect,*data,bearing=180,channel=40)

    def test_driver(self):
        with tempfile.TemporaryDirectory() as temp:
            exe=Path(temp)/"mock.exe"
            subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror","-Wconversion","-Wshadow",
                "-pedantic","-DRADIO_NRF24L01","-Ifirmware/common","-Ifirmware/body","-Ifirmware/head",
                "firmware/common/si24_link.c","firmware/body/si24_observation.c",
                "firmware/head/observation_link.c","firmware/common/head_link.c","firmware/body/mission.c",
                "test/si24_check.c","-lm","-o",exe],cwd=ROOT,check=True)
            self.assertIn("nRF24L01 mock",subprocess.check_output([exe],text=True))

    def test_modes(self):
        for side,names,modes in [("head",["sdk","cmsis"],[[],["--radio-channel","42"],
                ["--direct-3v3"], *[["--direct-3v3","--radio-channel","42",flag] for flag in (
                    "--coherent-150k","--queued-uart","--calibration","--snapshot","--carrier-check")]]),
                ("body",["core","device","components","examples","cmsis"],[[],
                *[["--radio-channel","42",flag] for flag in (
                    "--powered-wheel","--powered-navigation","--imu-capture","--shadow-interior-arc")]])]:
            for flags in modes:
                args=[sys.executable,f"tools/build_{side}_bench.py","--nrf24l01"]
                for name in names:
                    args.extend(["--"+name,"."])
                p=subprocess.run(args+flags,cwd=ROOT,capture_output=True)
                self.assertEqual(p.returncode,2)
                self.assertNotIn(b"Missing build dependency",p.stderr)

    def test_shipped_layout(self):
        p=ROOT/"firmware/head/build/head-nrf24l01-ch42-direct-3v3.json"
        if not p.exists():
            self.skipTest("ARM images distributed in bring-up ZIP")
        info=json.loads(p.read_bytes())
        self.assertEqual(info["receiver"]["swd"]["nrf_trace"]["bytes"],40016)
        self.assertEqual(info["transmitter"]["swd"]["nrf_stats"]["bytes"],32)


if __name__=="__main__":
    unittest.main()
