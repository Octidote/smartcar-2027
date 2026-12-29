"""SWC1 records below are synthetic, not measured optical evidence."""
from pathlib import Path
from hashlib import sha256
import json
import math
import struct
import sys
import unittest
import zlib

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from check_swc_capture import OK, ERROR, MASK, META, ROW, SIZE, KEYS, checksum, inspect
from check_sweep_capture import coefficients
from build_sweep_continuous import hashes, DEFAULT, STEM


def fixture(*, hits=250, change=None, **edits):
    start=MASK-32
    first=start+16
    last=(first+12000000-78)&MASK
    h=dict(zip(KEYS,(OK,1,0,MASK,start,first,last,last+9000,2000,2000,250,hits,0,0,1,
                     300,800,8000,8800,zlib.crc32(coefficients()),0,0,0,0),strict=True))
    h.update(edits)
    data=bytearray(META.pack(*(h[k] for k in KEYS)))
    for i in range(250):
        sample=[(first+48000*(i+1)-78)&MASK,8800,4 if i<hits else 0,1,
                0.,40. if i<hits else 0.,.87 if i<hits else 0.]
        if change and i==224:
            sample[change[0]]=change[1]
        data.extend(ROW.pack(*sample))
    struct.pack_into("<I",data,92,checksum(data))
    return data


class SWC1(unittest.TestCase):
    def test_origins(self):
        report,rows=inspect(fixture(),bearing=0)
        self.assertEqual(report["first_to_last_ticks"],12000000-78)
        self.assertEqual(len(rows),250)
        self.assertEqual(report["max_angle_error_deg"],0)
        self.assertFalse(report["optical_issues"] or report["timer_frequency_measured"] or report["power_approved"])
        self.assertFalse(inspect(fixture(hits=0),dark=True)[0]["optical_issues"])
        self.assertEqual(report["sha256"],sha256(fixture()).hexdigest())
        self.assertEqual(rows[0]["elapsed_from_first_ticks"],47922)
        self.assertEqual(rows[-1]["elapsed_from_first_ticks"],11999922)

    def test_signal_separate(self):
        for mode in [{"dark":True},{"bearing":-23}]:
            self.assertTrue(inspect(fixture(),**mode)[0]["optical_issues"])
        self.assertTrue(inspect(fixture(hits=2),bearing=0)[0]["optical_issues"])
        with self.assertRaises(ValueError):
            inspect(fixture(),bearing=math.nan)
        with self.assertRaises(ValueError):
            inspect(fixture(),dark=True,bearing=0)

    def test_corrupt(self):
        data=fixture()
        for d in [data[:-1],data+b"x",bytearray(SIZE)]:
            with self.assertRaises(ValueError):
                inspect(d)
        for i in (0,1,4,24,90,92,99,1000,5095):
            d=data.copy()
            d[i]^=1
            with self.assertRaises(ValueError):
                inspect(d)
        for k,v in [("tag",0),("version",2),("processed",1999),("produced",2001),("end",0),("last",0),
                    ("max_age",18000),("max_copy",5900),("max_delay",9000),("max_process",18001),
                    ("weights_crc",0),("adc_flags",2),("trigger_flags",8),("dma_flags",4),("high_water",3)]:
            with self.assertRaises(ValueError,msg=k):
                inspect(fixture(**{k:v}))
        for k,v in [(0,2),(1,0),(2,7),(2,3),(3,4),(4,math.nan),(5,0),(6,1.1)]:
            with self.assertRaises(ValueError):
                inspect(fixture(change=(k,v)))
        with self.assertRaisesRegex(ValueError,"DMA buffer ownership"):
            inspect(fixture(tag=ERROR,error=5))

    def test_manifest(self):
        path=DEFAULT/(STEM+".json")
        if path.exists():
            info=json.loads(path.read_bytes())
            self.assertEqual(info["sources_lf"],hashes())
            self.assertEqual(info["swd"]["bytes"],SIZE)
            self.assertGreaterEqual(info["stack_bytes"],3072)
            self.assertEqual(info["image_sha256"],sha256(path.with_suffix(".bin").read_bytes()).hexdigest())
            self.assertEqual(info["elf_sha256"],sha256(path.with_suffix(".elf").read_bytes()).hexdigest())


if __name__=="__main__":
    unittest.main()
