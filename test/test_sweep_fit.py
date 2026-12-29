"""Three input pairs, per-board SWF1 provenance, rotation and host-reference checks."""
from copy import deepcopy
from pathlib import Path
import struct
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import fit_sweep_board as fit
import check_swc_capture as stream
from check_sweep_capture import coefficients
from test_clk_probe import events, digital, fixture


def prepare(folder, ppm=5200):
    pairs=[]
    for i,delta in enumerate((0,9,-11)):
        f=folder/f'{i}.csv'
        b=folder/f'{i}.bin'
        f.write_text(''.join(digital(events(ppm+delta,phase=17+i,n=1604,samples=50))),encoding='utf8')
        b.write_bytes(fixture(tag=0x314b4c43,max_copy=411+i))
        pairs.append((f,b))
    return pairs


def estimate(pairs,name='PCB2-TEST',**overrides):
    args={'sample_msps':50,'reference_ppm':20,'edge_ns':23}
    return fit.calibrate(name,pairs,**{**args,**overrides})


class Fit(unittest.TestCase):
    def test_repeated_shifted_or_unstable_records(self):
        with tempfile.TemporaryDirectory() as tmp:
            pairs=prepare(Path(tmp))
            value=estimate(pairs)
            self.assertAlmostEqual(value['estimate_ppm'],5200,delta=3)
            self.assertLess(value['max_deviation_ppm'],40)
            self.assertRaises(ValueError,estimate,pairs,'/test')
            self.assertRaises(ValueError,estimate,pairs[:-1])
            self.assertRaisesRegex(ValueError,'100 ppm',estimate,pairs,reference_ppm=95)
            for p in (pairs[1], (pairs[0][0],pairs[1][1]), (pairs[1][0],pairs[0][1])):
                with self.assertRaisesRegex(ValueError,'Repeated'):
                    estimate([pairs[0],p,pairs[1]])
            f,b=pairs[-1]
            f.write_text(''.join(digital(events(5200,phase=17,n=1604,samples=50,offset=.013))),encoding='utf8')
            self.assertRaisesRegex(ValueError,'Repeated',estimate,pairs)
            f.write_text(''.join(digital(events(6000,phase=19,n=1604,samples=50))),encoding='utf8')
            self.assertRaisesRegex(ValueError,'100 ppm',estimate,pairs)
            b.write_bytes(fixture())
            self.assertRaisesRegex(ValueError,'CLK1',estimate,pairs)

    def test_zero_and_extremes(self):
        with tempfile.TemporaryDirectory() as tmp:
            for ppm in (-30500,-10000,0,10000,30500):
                m=fit.make_profile({'estimate_ppm':ppm,'board':'synthetic'},tmp)
                self.assertEqual(len(m['weights']),2400)
                self.assertEqual(len(m['rotation']),128)
                self.assertLess(m['metadata']['q5_abs_bound'],130000)
                self.assertEqual(struct.unpack_from('<8i',m['rotation']),(65536,0)*4)
                if ppm==0:
                    self.assertEqual(m['weights'],coefficients())
                    self.assertEqual(struct.unpack('<32i',m['rotation']),(65536,0)*16)
                else:
                    self.assertNotEqual(m['weights'],coefficients())
            self.assertRaises(ValueError,fit.make_profile,{'estimate_ppm':30501},tmp)
            broken=bytearray(m['weights']);broken[0]^=1
            self.assertRaises(ValueError,fit.projection_bound,broken,m['rotation'])
            self.assertRaises(ValueError,fit.projection_bound,m['weights'],bytes(128))

    def test_profile_identity_and_mixed_conditions(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            pairs=prepare(folder)
            meta=estimate(pairs)
            profile=fit.make_profile(meta,tmp)
            data=fixture(tag=0x31465753,weights_crc=profile['metadata']['profile_crc'])
            path=folder/'swf1.bin'
            path.write_bytes(data)
            result=fit.read_run(path,profile,bearing=0.)
            self.assertFalse(result['power_approved'] or result['optical_issues'])
            self.assertEqual(result['format'],'SWF1')
            self.assertTrue(fit.read_run(path,profile,dark=True)['optical_issues'])
            for opt in ({},{'probe':True},{'radio':True},{'profile_crc':-1}):
                with self.assertRaises(ValueError):stream.inspect(data,**opt)
            for key in ('board','records','estimate_ppm'):
                changed=deepcopy(meta)
                if key=='records':
                    changed[key][0]['csv_sha256']='0'*64
                elif key=='estimate_ppm':
                    changed[key]+=1
                else:changed[key]='DIFFERENT'
                other=fit.make_profile(changed,tmp)
                with self.assertRaisesRegex(ValueError,'profile'):
                    fit.read_run(path,other)
            self.assertRaises(ValueError,fit.builder.select_stem,True,False,profile)
            self.assertRaises(ValueError,fit.builder.select_stem,False,True,profile)


if __name__=='__main__':
    unittest.main()
