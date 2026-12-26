"""Offline phase veto tests. No board or UART required."""
import cmath
from contextlib import redirect_stdout
import io
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools"))
from calibrate_scan_phase import calibrate, fit, relative, wrap
from compare_phase_mix import boards, responses, synth_pair, simulate, report, group
from compare_scan_phase import course, matrix, route_report, rows
from test_head_snapshot import dual_record


def synthetic(folder, gains, repeats):
    header = struct.pack("<4s7I",b"RAW2",160000,640,8,150000,288,1200,12000000)
    for c in range(8):
        d = folder/f"D{c+1}-D{1+(c+1)%8}"
        d.mkdir(parents=True)
        for j in repeats:
            (d/f"{j}.bin").write_bytes(header+synth_pair(gains,700,c,j))


class Calibration(unittest.TestCase):
    def test_independent(self):
        gains = responses(boards()[1])[0]
        with tempfile.TemporaryDirectory() as tmp:
            train, check = Path(tmp)/"train", Path(tmp)/"check"
            synthetic(train, gains, range(3))
            synthetic(check, gains, [4])
            r = calibrate(train, check)
            for c, deg in enumerate(r["phase_deg"]):
                target = cmath.phase(gains[c]/gains[0])+math.tau*c*40000*700e-9
                self.assertLess(abs(math.degrees(wrap(math.radians(deg)-target))), 1.5)
            self.assertLess(max(r["holdout_max_deg"]), 2)
            self.assertEqual(r["records"], 24)
            path = check/"D1-D2/4.bin"
            buf = bytearray((train/"D1-D2/0.bin").read_bytes())
            struct.pack_into("<I",buf,24,173)
            path.write_bytes(buf)
            with self.assertRaisesRegex(ValueError,"share ADC"):
                calibrate(train, check)
            path.write_bytes(buf[:32]+bytes(2)+buf[34:])
            with self.assertRaisesRegex(ValueError,"unclipped"):
                calibrate(train, check)
            path.unlink()
            self.assertRaises(ValueError,calibrate,train,check)

    def test_frequency_and_rejections(self):
        for hz in (39750,40000,40250):
            z = relative(dual_record(80,22.5,hz)[32:], 0)
            self.assertAlmostEqual(math.degrees(z), 8.1, delta=.35)
        for hz in (110000,190000):
            self.assertRaises(ValueError,relative,dual_record(80,22.5,hz)[32:],0)
        self.assertRaises(ValueError,relative,dual_record(1,22.5)[32:],0)
        raw = bytearray(dual_record(80,22.5)[32:])
        for scan in range(640):
            p = scan*16
            v, = struct.unpack_from("<H",raw,p)
            struct.pack_into("<H",raw,p,v+round(20*math.cos(math.tau*110000*scan/160000)))
        with self.assertRaisesRegex(ValueError,"contamination"):
            relative(raw,0)
        for edge in ([.5]*3,[0,0,.5],[float("nan")]*3,[]):
            self.assertRaises(ValueError,fit,[[0]*3]*7+[edge])


class Comparison(unittest.TestCase):
    def test_matrix(self):
        for mode in ("phase","margin"):
            data = rows(ROOT/f"test/scan-{mode}-matrix.csv")
            self.assertEqual(matrix(mode=="margin"),data)
            self.assertEqual(sum(int(r["windows"]) for r in data),84096)

    def test_mixed(self):
        for mode in ("phase","margin"):
            data = rows(ROOT/f"test/scan-{mode}-mix.csv")
            with redirect_stdout(io.StringIO()):
                report(data)
            for bad in (data[1:], data+[data[0]], [dict(data[0], board="8"),*data[1:]]):
                self.assertRaises(ValueError,report,bad)
            self.assertEqual(simulate([1],margin=mode=="margin"),[r for r in data if r["board"]=="1"])
            self.assertTrue(any(group(r)=="mixed" and r["mode"]=="calibrated" and
                                int(r["triple_wrong"]) for r in data))

    def test_route(self):
        for mode in ("phase","margin"):
            path = ROOT/f"test/scan-{mode}-routes.csv"
            groups, pairs = route_report(path)
            self.assertEqual(groups[0]["completed"],480)
            self.assertEqual(pairs["lost"], int(mode=="phase"))
            replay = course(("CD",560), margin=mode=="margin", orders="34521")
            self.assertEqual([{k:str(v) for k,v in r.items()} for r in replay],
                             [r for r in rows(path) if r["layouts"]=="CD" and r["order"]=="34521"])


if __name__ == "__main__":
    unittest.main()
