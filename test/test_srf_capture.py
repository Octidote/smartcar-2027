"""All optical samples and bus transitions here are generated, never bench readings."""
from pathlib import Path
import struct
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import check_srf_capture as pair
import check_nrf_bus as bus
from nrf_shadow_host import build, simulate
from test_nrf_bus import LIMITS, levels, transactions_for
from test_swc_capture import fixture


def fixture_pair(exe, *, lit=True):
    hits = 250 if lit else 0
    capture = fixture(tag=int.from_bytes(b"SRC1","little"), hits=hits, end=12020000)
    start, last = pair.META.unpack_from(capture)[5:7]
    first_tx = (start + 48000 - 78 + 11000) & 0xffffffff
    last_tx = last + 11000
    digest = pair.wire.SEED
    frames = {}
    for i in range(1,251):
        raw = pair.encode(i,int(lit),4,0,87 if lit else 0)
        frames[i*4] = raw
        digest = pair.wire.fold(digest,raw)
    tx = bytearray(pair.TX.pack(pair.SESSION,1,pair.SESSION,42,250,250,0,digest,11000,1400,14000,
                                first_tx,last_tx,last_tx+3000,pair.META.unpack_from(capture)[-1],0))
    struct.pack_into("<I",tx,60,pair.tx_checksum(tx))
    return (*simulate(exe,frames,until=1120),capture,tx),frames


class PairedSweep(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp=tempfile.TemporaryDirectory()
        cls.exe=[build(cls.tmp.name,physical,sweep=True) for physical in (False,True)]
        cls.bright,cls.packets=fixture_pair(cls.exe[0])
        cls.dark,_=fixture_pair(cls.exe[0],lit=False)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_pair_and_lighting(self):
        for physical in (False,True):
            for lit in (False,True):
                dumps,_=fixture_pair(self.exe[int(physical)],lit=lit)
                info,rows,ticks=pair.inspect(*dumps,physical,dark=not lit,bearing=0 if lit else None)
                self.assertEqual((len(rows),len(ticks)),(250,42))
                self.assertEqual(info["ram_requests"],30 if lit else 0)
                self.assertEqual(info["issues"],[])
                self.assertFalse(info["power_approved"] or info["one_way_delay_measured"])
                self.assertTrue(pair.inspect(*dumps,physical,dark=lit,bearing=None if lit else 0)[0]["issues"])
                with self.assertRaises(ValueError):
                    pair.inspect(*dumps,not physical,diagnostic=True)
        for args in [{},{"bearing":0,"dark":True},{"bearing":float("nan")},{"bearing":-181}]:
            with self.assertRaises(ValueError):
                pair.inspect(*self.bright,**args)

    def test_cross_run_damage_and_incomplete(self):
        for index in range(4):
            for replacement in (self.dark[index],self.bright[index][:-1]):
                data=list(self.bright)
                data[index]=replacement
                with self.assertRaises(ValueError):
                    pair.inspect(*data,bearing=0)
        data=list(self.bright)
        data[2]=fixture()
        with self.assertRaises(ValueError):
            pair.inspect(*data,diagnostic=True)
        with self.assertRaises(ValueError):
            pair.body.unpack(*self.bright[:2])
        with self.assertRaises(ValueError):
            pair.acquisition(self.bright[2])

    def test_timing_checksum_and_rx_corruption(self):
        for i,n in [(0,0),(3,40),(4,249),(5,251),(6,18),(7,1),(8,18000),(9,11000),
                    (10,24000),(11,13000),(12,12345),(13,12001000),(14,0),(15,1)]:
            tx=bytearray(self.bright[3])
            struct.pack_into("<I",tx,4*i,n)
            if i!=15:
                struct.pack_into("<I",tx,60,pair.tx_checksum(tx))
            with self.assertRaises(ValueError,msg=str(i)):
                pair.inspect(*self.bright[:3],tx,bearing=0)
        for j in (0,1,2,3,4,5,6,7,8):
            frames=bytearray(self.bright[1])
            offset=pair.wire.TRACE.size+195*pair.wire.ROW.size
            p=list(pair.wire.ROW.unpack_from(frames,offset))
            p[j]^=16
            pair.wire.ROW.pack_into(frames,offset,*p)
            with self.assertRaises(ValueError,msg=str(j)):
                pair.inspect(self.bright[0],frames,*self.bright[2:],diagnostic=True)

    def test_coincident_bus(self):
        channels=transactions_for(self.packets)
        self.assertEqual(len(bus.align(channels,self.bright[1],sweep=True,**LIMITS)),250)
        with self.assertRaises(ValueError):
            bus.align(channels,self.bright[1],**LIMITS)
        with self.assertRaises(ValueError):
            bus.align(channels,self.dark[1],sweep=True,**LIMITS)
        with tempfile.TemporaryDirectory() as directory:
            dest=Path(directory)
            for name,data in zip(pair.FILES,self.bright,strict=True):
                (dest/(name+".bin")).write_bytes(data)
            raw=dest/"digital.csv"
            with raw.open("w",newline="",encoding="utf-8") as w:
                levels(channels,w,250)
            report,rows=bus.analyze(raw,dest,"fixed",0,sweep=True,**LIMITS)
            self.assertEqual(report["session"],"SRF1")
            self.assertEqual(len(rows),250)
            self.assertLess(report["bus_high_us_max"],900)
            self.assertFalse(report["power_approved"] or report["one_way_delay_measured"])
            with self.assertRaises(ValueError):
                bus.analyze(raw,dest,"receiver",0,sweep=True,**LIMITS)


if __name__ == "__main__":
    unittest.main()
