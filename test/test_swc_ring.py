"""Synthetic one-second dump bank, compared across the CLI and offline browser implementation."""
import csv
import json
from pathlib import Path
from math import radians
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from zipfile import ZipFile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from test_swc_capture import fixture
from check_swc_capture import META, ROW, checksum
import check_swc_ring as ring


def sample(angle,*,hits=250,quality=.95,change=None,**edits):
    data=fixture(hits=hits,**edits)
    for i in range(hits):
        ptr=META.size+i*ROW.size+8
        value=angle if not change or i!=change[0] else change[1]
        struct.pack_into('<fff',data,ptr,radians(ring.wrap(value)),53.,quality)
    struct.pack_into('<I',data,92,checksum(data))
    return data


def save(dir,front=True,*,profile=None):
    manifest=dir/'inputs.csv'
    grid=ring.GRID+(ring.FRONT if front else ())
    attrs={} if profile is None else dict(tag=0x31465753,weights_crc=profile)
    with manifest.open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(ring.HEADER)
        for i,angle in enumerate(grid):
            name=ring.NAMES[i]+'.bin'
            writer.writerow(['卓越,"角度复核"',angle,name,.5 if i else None])
            data=sample((angle or 0)+22.5,hits=250 if i else 0,**attrs)
            (dir/name).write_bytes(data)
    return manifest


def compare(test,a,b):
    if isinstance(a,dict):
        test.assertEqual(a.keys(),b.keys())
        for k,v in a.items():
            compare(test,v,b[k])
    elif isinstance(a,list):
        for x,y in zip(a,b,strict=True):
            compare(test,x,y)
    elif isinstance(a,float):
        test.assertAlmostEqual(a,b,places=8)
    else:
        test.assertEqual(a,b)


class Ring(unittest.TestCase):
    def test_page_export_roundtrip(self):
        with TemporaryDirectory() as dest:
            p=Path(dest)
            manifest=save(p)
            (p/'a02.bin').write_bytes(sample(112.5,change=(3,126.2)))
            (p/'a09.bin').write_bytes(sample(-135,hits=185))
            (p/'a11.bin').write_bytes(sample(-90,quality=.544))
            (p/'p05.bin').write_bytes(sample(30.404))
            args=['node','test/swc_ring_check.js',dest,'-22.5','LAB-SYNTH','','test']
            result=json.loads(subprocess.check_output(args,cwd=ROOT))
            a=ring.evaluate(manifest,mount=-22.5,board='LAB-SYNTH')
            compare(self,a,result)
            self.assertEqual(a['status'],'review')
            self.assertEqual(a['flagged'],3)
            with ZipFile(p/'js-export.zip') as z:
                self.assertIsNone(z.testzip())
                self.assertEqual(set(z.namelist()),{n+'.bin' for n in ring.NAMES}|
                                 {'inputs.csv','progress.json','browser.json'})
                self.assertEqual(json.loads(z.read('browser.json')),result)
                for file in p.glob('*.bin'):
                    self.assertEqual(z.read(file.name),file.read_bytes())
                second=p/'browser-inputs.csv'
                second.write_bytes(z.read('inputs.csv'))
                compare(self,a,ring.evaluate(second,mount=-22.5,board='LAB-SYNTH'))

    def test_bad_files_and_short_groups(self):
        with TemporaryDirectory() as dest:
            p=Path(dest)
            manifest=save(p,front=False)
            basic=ring.evaluate(manifest,mount=-22.5)
            self.assertEqual(basic['status'],'within_targets')
            self.assertFalse(basic['power_approved'])
            self.assertEqual(ring.evaluate(manifest,mount=-22.5,front=True)['status'],'incomplete')
            (p/'a00.bin').write_bytes((p/'a03.bin').read_bytes())
            (p/'a01.bin').write_bytes(b'')
            (p/'a04.bin').write_bytes(fixture(tag=0x314b4c43))
            a=ring.evaluate(manifest,mount=-22.5)
            self.assertEqual(a['valid'],13)
            self.assertEqual(a['status'],'incomplete')
            self.assertEqual(a['rows'][8]['longest_chain'],250)
            self.assertIn('Reused',a['rows'][1]['problem'])
            self.assertIn('Reused',a['rows'][4]['problem'])
            self.assertTrue(all('problem' in a['rows'][i] for i in (1,2,4,5)))

    def test_manifest_errors(self):
        with TemporaryDirectory() as dest:
            path=save(Path(dest))
            raw=path.read_text('utf-8-sig')
            alias=raw.replace(',-22.5,',',337.5,')
            path.write_text(alias,'utf8')
            self.assertEqual(ring.evaluate(path,mount=-22.5)['valid'],21)
            for src,dst in [('a15.bin','A00.bin'),('a01.bin','../a01.bin'),(',0.0,',',360000,'),
                            (',22.5,',',-337.4,'),('dark.bin,','dark.bin,2'),(',0.5',',11.25'),
                            (',0.5',',0'),(',0.5',',nan'),(',0.5',','),('卓越','other'),
                            (',45.0,',',-180,'),('capture','log'),('a03.bin','C:abc.bin')]:
                with self.subTest(src=src,dst=dst):
                    self.assertIn(src,raw)
                    path.write_text(raw.replace(src,dst,1),'utf8')
                    with self.assertRaises(ValueError):
                        ring.evaluate(path)

    def test_bearing_and_quality(self):
        a=ring.rate(sample(179.98),-180,.5,0)
        self.assertAlmostEqual(a['median_error'],-.02)
        self.assertAlmostEqual(a['worst'],.52)
        a=ring.rate(sample(0,quality=.54499),0,.5,0)
        self.assertEqual((a['usable'],a['hits'],a['longest_gap']),(0,250,250))
        self.assertIsNone(a['p95'])
        b=ring.rate(sample(0,quality=.545),0,.5,0)
        self.assertEqual(b['usable'],250)
        self.assertEqual(b['candidate_windows'],248)
        self.assertEqual(b['first_chain_end'],3)
        self.assertEqual(ring.rate(sample(22.5,hits=245),0,.5,-22.5)['issues'],[])
        a=ring.rate(sample(0,hits=239),0,.5,0)
        self.assertEqual(a['issues'],['low_detection','long_gap'])
        self.assertEqual(a['gap_windows'],[240,250])
        a=ring.rate(sample(6),0,.5,0)
        self.assertEqual(a['issues'],['p95'])
        a=ring.rate(sample(0,change=(173,11.5)),0,.5,0)
        self.assertEqual(a['issues'],[])
        self.assertEqual(a['worst_window'],174)
        a=ring.rate(sample(0,change=(173,23)),0,.5,0)
        self.assertEqual(a['issues'],['peak','sector'])
        self.assertEqual(ring.rate(sample(179,hits=3,change=(1,-179)),None,None,0)['issues'],
                         ['dark_detection','false_chain'])
        a=ring.rate(sample(0,hits=3,change=(1,45.01)),None,None,0)
        self.assertEqual(a['longest_chain'],1)
        self.assertEqual(a['issues'],['dark_detection'])

    def test_profile_mismatch(self):
        with TemporaryDirectory() as dest:
            path=save(Path(dest),profile=7795)
            self.assertEqual(ring.evaluate(path,profile_crc=7795,mount=-22.5)['status'],'within_targets')
            for bad in (None,7794):
                self.assertEqual(ring.evaluate(path,profile_crc=bad,mount=-22.5)['valid'],0)

    def test_page_and_record(self):
        import build_swc_ring
        for file,expected in build_swc_ring.build().items():
            self.assertEqual(len(file.read_bytes()),len(expected))
            self.assertTrue(file.read_bytes()==expected)


if __name__=='__main__':
    unittest.main()
