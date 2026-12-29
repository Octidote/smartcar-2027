"""Host integration for the unpowered NRF1 navigation fixture. All inputs are synthetic."""
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools"))
from build_nrf_shadow import hashes, OUT
import check_nrf_shadow as shadow
import check_nrf_capture as nrf

from nrf_shadow_host import FAULT, GAP, IDLE, FRAME, START, build, simulate


def packet(i, angle=0, quality=93, age=3):
    return nrf.encode(i, int(quality > 0), age, angle, quality)


def tx(packets):
    digest, hits, n = nrf.SEED, 0, len(packets)
    for raw in packets.values():
        digest = nrf.fold(digest, raw)
        hits += raw[0]&1
    return (nrf.BENCH.pack(9,n,hits,0,0,0,24000,0,0,80,0), nrf.QUEUE.pack(4,200,4200,5000,0,0,0),
            nrf.HEAD.pack(n,0,43000,n,nrf.SESSION,42,digest,n))


def burst(angle=0, quality=93, count=2500):
    return {i*4: packet(i,angle,quality) for i in range(1,count+1)}


class Shadow(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.exe = [build(cls.tmp.name, physical) for physical in (False, True)]

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_full_burst_and_wrap(self):
        for physical in [False, True]:
            for angle, bright in [(0, True), (4500, True), (-9000, True), (0, False)]:
                pkts = burst(angle, 93 if bright else 0)
                data = simulate(self.exe[int(physical)], pkts)
                summary, ticks = shadow.inspect(*data, *tx(pkts), physical, angle/100 if bright else None)
                self.assertEqual(summary["ram_requests"], 30 if bright else 0)
                self.assertFalse(summary["power_approved"])
                self.assertEqual(ticks[-1]["mode"], 5)
                self.assertFalse(ticks[-1]["flags"] & shadow.REQUEST)
                self.assertEqual(ticks[11]["mode"], 1 if not bright else 2 if angle else 3)
                self.assertAlmostEqual(ticks[11]["yaw_rad_s"], 1.8 if angle>0 else -1.8 if angle<0 else 0, places=5)
                self.assertEqual(ticks[11]["time_ms"], 56)

    def test_darkness_then_reacquisition(self):
        pkts = burst()
        for n in range(25,31):
            pkts[n*4] = packet(n,0,0)
        report,ticks = shadow.inspect(*simulate(self.exe[0],pkts), *tx(pkts), False, 0)
        hold = [shadow.elapsed(t["time_ms"],START) for t in ticks if t["mode"] == 4]
        self.assertEqual(hold,[104,109,114,119,124,129])
        self.assertEqual(report["modes"]["hold"],6)
        self.assertAlmostEqual(ticks[25]["speed_mps"], .004, places=5)

    def test_timeout_and_weak_frames(self):
        h,ticks,_,_ = shadow.unpack(*simulate(self.exe[0],burst(count=25),until=250))
        self.assertEqual(h["reason"],1)
        hold = next(t for t in ticks if t["mode"] == 4)
        self.assertEqual(hold["rx_age_ms"],84)
        self.assertEqual(hold["flags"] & shadow.REQUEST,0)
        self.assertRaises(ValueError,shadow.inspect,*simulate(self.exe[0],burst(count=25),until=250),
                          *tx(burst(count=25)),False,0)
        _,ticks,_,_ = shadow.unpack(*simulate(self.exe[0],burst(0,54,55),until=250))
        self.assertFalse(any(t["flags"] & shadow.REQUEST for t in ticks))

    def test_rejection_and_hold(self):
        good = burst(count=60)
        foreign = bytearray(good[104])
        foreign[2] ^= 1
        foreign[-2:] = struct.pack("<H",nrf.binascii.crc_hqx(foreign[:-2],0xffff))
        ranged = bytearray(good[104])
        ranged[12] = 100
        ranged[-2:] = struct.pack("<H",nrf.binascii.crc_hqx(ranged[:-2],0xffff))
        for bad in [good[100],good[96],bytes(16),packet(26,age=94),foreign,ranged,packet(2501),packet(26,age=0)]:
            pkts = {**good,104:bytes(bad)}
            h,ticks,_,_ = shadow.unpack(*simulate(self.exe[0],pkts,until=370))
            self.assertEqual((h["reason"],h["rejected"],h["missed"],h["gaps"]),(1,1,1,1))
            self.assertEqual(ticks[19]["mode"],4)
            self.assertFalse(any(t["flags"] & shadow.REQUEST for t in ticks[19:22]))
            self.assertEqual(ticks[22]["mode"],3)

    def test_stale_sensor_no_fallback(self):
        pkts = burst(count=59)
        for overrides in [{104:(FRAME,0,1,0)}, {t:(FRAME if t%4==0 else IDLE,0,0,1) for t in range(96,106)},
                          {102:(IDLE,0,0,2)}]:
            h,ticks,_,_ = shadow.unpack(*simulate(self.exe[1],pkts,until=230,overrides=overrides))
            self.assertEqual(h["reason"],3)
            self.assertEqual(h["ready"],0)
            self.assertLess(len(ticks),21)

    def test_latched_stop_and_gap(self):
        pkts = burst(count=60)
        for event,reason in [((FRAME,1,0,0),7),((FAULT,0,0,0),2),((GAP,0,0,0),1)]:
            h,ticks,_,_ = shadow.unpack(*simulate(self.exe[0],pkts,until=370,overrides={104:event}))
            self.assertEqual(h["reason"],reason)
            if reason == 1:
                self.assertEqual(ticks[19]["mode"],4)
                self.assertEqual(h["gaps"],1)
            else:
                self.assertEqual(h["ticks"],19)
                self.assertEqual(h["ready"],0)
        h,_,_,_ = shadow.unpack(*simulate(self.exe[0],pkts,until=370,skip=[104]))
        self.assertEqual((h["reason"],h["tick_late"]),(4,1))
        h,_,_,_ = shadow.unpack(*simulate(self.exe[0],{},until=60001))
        self.assertEqual(h["reason"],5)

    def test_strict_capture(self):
        pkts = burst()
        data = [*simulate(self.exe[0],pkts),*tx(pkts)]
        for i in range(5):
            wrong = list(data)
            wrong[i] = wrong[i][:-1]
            self.assertRaises(ValueError, shadow.inspect,*wrong, False, 0)
        for index,off in [(0,8),(0,12),(0,32),(0,48),(0,80+16),(0,80+33),
                          (0,80+41*52+33),(0,80+22*52+33),(1,22),(1,0),(4,24)]:
            wrong = list(data)
            raw = bytearray(wrong[index])
            raw[off] ^= 8
            wrong[index] = bytes(raw)
            self.assertRaises(ValueError, shadow.inspect,*wrong, False, 0)
        self.assertRaises(ValueError, shadow.inspect,*data, True, 0)
        self.assertRaises(ValueError, shadow.inspect,*data, False, 90)
        self.assertRaises(ValueError, shadow.inspect,*data, False, None)

    def test_no_powered_variants(self):
        for flag in ("RT1186_POWERED_NAVIGATION", "RT1186_POWERED_WHEEL_BENCH", "RT1186_WHEEL_LOOP_BENCH"):
            run = subprocess.run(["gcc","-std=c11","-fsyntax-only","-Ifirmware/common","-Ifirmware/body",
                                  "-DRADIO_NRF24L01","-DSI24_BENCH_CHANNEL=42","-DNRF_SHADOW_SENSORS=0",
                                  "-D"+flag,"firmware/body/nrf_shadow.c"],cwd=ROOT,capture_output=True)
            self.assertNotEqual(run.returncode,0)
            self.assertIn(b"No motor builds",run.stderr)
        manifest=OUT/"nrf-shadow.json"
        if manifest.exists():
            self.assertEqual(hashes(),json.loads(manifest.read_bytes())["sources_lf"])


if __name__ == "__main__":
    unittest.main()
