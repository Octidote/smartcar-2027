"""No physical CLK1 capture is bundled. Independently synthesize trigger edge times."""
from hashlib import sha256
import json
from pathlib import Path
import random
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import check_clk_probe as probe
from build_sweep_continuous import CLK_OUT, CLK_STEM, hashes
from check_swc_capture import inspect
from test_swc_capture import fixture

DUMP=fixture(tag=int.from_bytes(b'CLK1','little'))
LIMITS=dict(sample_msps=25, edge_ns=43, reference_ppm=25)


def events(ppm=0, phase=27, extra=0, width=12, samples=25, offset=0, n=1750, change=0):
    # Integrate the rates from scratch. The schedule repeats every 75 scans.
    ticks=0
    times=[]
    for i in range(phase,phase+n):
        position=i%75
        period=80+2*(int(position<37)-int(position>37))+extra
        scale=12e6*(1+(ppm+(change if i>n//2 else 0))*1e-6)
        start=ticks
        times.extend([start+width/scale,start+period/scale])
        ticks+=period/scale
    return [round(v*samples*1e6)/(samples*1e6)+offset for v in times]


def digital(times, initial=0):
    yield 'time_s,clk1\n'
    yield f'{times[0]-3e-7:.12f},{initial}\n'
    for t in times:
        initial=1-initial
        yield f'{t:.12f},{initial}\n'


def volts(times, rate=25):
    yield 'time_s,clk1_v\n'
    j=0
    for i in range(round(times[-1]*rate*1e6)+2):
        t=i/(rate*1e6)
        if j<len(times) and times[j]<=t:
            j+=1
        level=3.28 if j%2 else .023
        yield f'{t:.12f},{level}\n'


class CLK1(unittest.TestCase):
    def test_all_phases_and_signs(self):
        randoms=random.Random(927)
        for i in range(75):
            ppm=randoms.choice([-30000,-555,-500,-100,0,400,500,750,29860])
            t=events(ppm,phase=i,offset=-.003+i*.001,n=1250)
            r=probe.analyze(digital(t,initial=i%2),DUMP,**LIMITS)
            self.assertEqual(r['falling']['phase'],(i+(i%2==0))%75)
            self.assertEqual(r['rising']['phase'],(i+(i%2==1))%75)
            self.assertLess(abs(r['timer_ppm']-ppm),7)
            self.assertLess(r['bound_ppm'][0],ppm)
            self.assertGreater(r['bound_ppm'][1],ppm)
            self.assertEqual(r['review_clock'],abs(ppm)>=500)
            self.assertFalse(r['power_approved'] or r['compensation_applied'] or r['same_run_proven'])

    def test_analog_and_partial_edges(self):
        t=events(-1800,phase=10,n=1560)
        report=probe.analyze(volts(t),DUMP,**LIMITS)
        self.assertAlmostEqual(report['timer_ppm'],-1800,delta=5)
        for prefix in (0,1,25,47):
            for suffix in (-1,-2,-63):
                a=probe.analyze(digital(t[prefix:suffix]),DUMP,**LIMITS)
                self.assertAlmostEqual(a['timer_ppm'],-1800,delta=5)
        with self.assertRaisesRegex(ValueError,'sample spacing'):
            probe.analyze(volts(t),DUMP,**{**LIMITS,'sample_msps':20,'edge_ns':52})

    def test_invalid_settings_and_sessions(self):
        with self.assertRaisesRegex(ValueError,'SWC1'):
            inspect(DUMP)
        with self.assertRaises(ValueError):
            inspect(DUMP,probe=True,radio=True)
        for dump in (fixture(),fixture(tag=int.from_bytes(b'SRC1','little')),DUMP[:-1],DUMP+b'x',
                     fixture(tag=0x314b4c43,processed=1999)):
            with self.assertRaises(ValueError):
                probe.analyze([],dump,**LIMITS)
        for patch in [dict(edge_ns=39),dict(edge_ns=65),dict(sample_msps=10),dict(reference_ppm=0),
                      dict(reference_ppm=float('nan')),dict(reference_ppm=1001)]:
            with self.assertRaises(ValueError):probe.settings(**{**LIMITS,**patch})

    def test_missing_edge_and_wrong_rate(self):
        t=events()
        for bad in (t[:2000],events(extra=1),events(extra=-1),events(width=20),events(ppm=40000),t[:500]+t[502:],
                    t[:987]+t[988:], t[:1414]+[t[1413]]+t[1414:],
                    [i/150000+(1e-6 if j==0 else 4e-6) for i in range(2000) for j in range(2)]):
            with self.assertRaises(ValueError):
                probe.analyze(digital(bad),DUMP,**LIMITS)
        for i in (0,754,len(t)-5,len(t)-1):
            faulty=t.copy()
            faulty[i]+=2e-7
            with self.assertRaises(ValueError):
                probe.analyze(digital(faulty),DUMP,**LIMITS)
        for raw in (['time_s,bad\n'],['time_s,clk1\n','NaN,1\n'],['time_s,clk1\n','0,1\n','1,1\n'],
                    ['time_s,clk1_v\n','0,5.0\n'],['time_s,clk1\n','0,x\n']):
            with self.assertRaises(ValueError):probe.analyze(raw,DUMP,**LIMITS)

    def test_complete_record(self):
        with tempfile.TemporaryDirectory() as directory:
            csv=Path(directory)/'clk.csv'
            binary=csv.with_suffix('.bin')
            csv.write_text(''.join(digital(events(950,samples=20,n=148000))),encoding='utf-8-sig')
            binary.write_bytes(DUMP)
            res=probe.inspect_files(csv,binary,sample_msps=20,edge_ns=52,reference_ppm=40)
            self.assertEqual(res['csv_sha256'],sha256(csv.read_bytes()).hexdigest())
            self.assertTrue(res['review_clock'])
            self.assertAlmostEqual(res['timer_ppm'],950,delta=.1)
            self.assertGreater(res['measured_span_s'],.95)

    def test_separate_binary_if_present(self):
        base=CLK_OUT/(CLK_STEM+'.json')
        if base.exists():
            record=json.loads(base.read_bytes())
            self.assertEqual(record['sources_lf'],hashes())
            self.assertIn('CLK1',record['target'])
            self.assertEqual(record['swd']['bytes'],5096)
            for suffix,key in (('.bin','image_sha256'),('.elf','elf_sha256')):
                self.assertEqual(record[key],sha256(base.with_suffix(suffix).read_bytes()).hexdigest())


if __name__=='__main__':
    unittest.main()
