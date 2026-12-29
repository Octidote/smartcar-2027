"""Synthetic event-list vectors only. No oscilloscope capture included."""
from contextlib import contextmanager
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from check_interlock_c import FIELDS, SOURCES, REPORT, assess, bridge, report, step


def events(echo_case=False, **replace):
    changes = dict(link_closed=[6000,12000],run_req=[1200,35000],armed_q=[6046,37000.2],
                   sleep_l=[1200.3,6046 if echo_case else 6002],sleep_r=[1200.3,6046 if echo_case else 6002],
                   echo=[1200.5,6002 if echo_case else 6003],fault_n=[6045.8,6080],arm_clk=[37000])
    changes.update(replace)
    times=sorted({0,39000,*(v for values in changes.values() for v in values)})
    initial=(1,0,1,0,0,0,1,0)
    rows=[]
    for time in times:
        bits=[bit ^ (sum(v <= time for v in changes[k]) % 2) for k, bit in zip(FIELDS,initial,strict=True)]
        rows.append([f"{time:.3f}e-6",*bits])
    return rows


@contextmanager
def capture(rows, fields=FIELDS):
    with TemporaryDirectory() as temp:
        path=Path(temp)/"synthetic.csv"
        with path.open("w",encoding="utf-8-sig",newline="") as f:
            out=csv.writer(f)
            out.writerow(("time_s",*fields))
            out.writerows(rows)
        yield path


class InterlockTests(unittest.TestCase):
    def test_model(self):
        result=report()
        self.assertEqual(result,json.loads(REPORT.read_bytes()))
        self.assertFalse(result["hardware_verified"] or result["assembly_released"])
        self.assertEqual(result["logic"]["truth_rows"],256)
        self.assertEqual(result["logic"]["valid_command_single_opens"],18)
        rc=result["rc"]
        self.assertLess(rc["steady_bleed_max_v"],.5)
        self.assertGreater(min(rc["trigger_conditional_us"]),10)
        self.assertLess(max(rc["trigger_conditional_us"]),130)
        self.assertAlmostEqual(step(0,2,1,1),.69314718056)
        self.assertAlmostEqual(step(2,0,1,1),.69314718056)
        with self.assertRaises(ValueError):
            step(0,1,1.5,12)

    def test_pwm_mode(self):
        self.assertEqual([bridge(1,1,*x) for x in [(0,0),(1,0),(0,1),(1,1)]],
                         ["coast","in1","in2","brake"])
        self.assertEqual(bridge(1,0,1,1),"coast")
        self.assertEqual(bridge(0,1,1,1),"sleep")

    def test_four_open_cases(self):
        for source in SOURCES:
            with capture(events(source=="echo")) as path:
                x=assess(path,source,10,.25)
                self.assertTrue(x["observed_sequence"])
                self.assertFalse(x["motor_release"])
                self.assertGreater(x["minimum_latch_after_repair_ms"],20)
                self.assertGreater(x["edge_upper_us"]["clear"],46)
                with self.assertRaises(ValueError):
                    assess(path,"permit_l" if source=="echo" else "echo",10,.25)

    def test_reject_dropouts_wrong_delays_and_automatic_restart(self):
        for change in (dict(fault_n=[]),dict(fault_n=[6003.1,6006]),
                       dict(sleep_l=[1200.4]),dict(sleep_r=[1200.4,6050]),
                       dict(sleep_l=[1200.4,6002,12000,35001]),dict(link_closed=[6000,6004]),
                       dict(echo=[1200.3,6003,6100,6150]),dict(run_req=[1200,13000]),
                       dict(armed_q=[6046,12000]),dict(arm_clk=[6003]),
                       dict(echo=[1206,6003]),dict(echo=[1199,6003]),
                       dict(fault_n=[6045.8,6048]),dict(fault_n=[6045.8,18000]),
                       dict(arm_clk=[37000,37001,37002]),dict(armed_q=[6046]),
                       dict(echo=[1200.5,6003.5],fault_n=[6013.55,6100],armed_q=[6013.6,37001])):
            with self.subTest(change=change),capture(events(**change)) as path:
                with self.assertRaises(ValueError):
                    assess(path,"permit_r",10,.25)

    def test_invalid_sampling_or_broken_data(self):
        with capture(events()) as path:
            for rate, skew in ((0,.1),(float("nan"),0),(10,-.1),(10,2.1),(4,.1)):
                with self.assertRaises(ValueError):
                    assess(path,"permit_l",rate,skew)
        for value in ("nan","1.1","",0):
            rows=events()
            rows[2][0]=value
            with capture(rows) as path,self.assertRaises(ValueError):
                assess(path,"permit_l",10,.2)
        with capture(events(),tuple(reversed(FIELDS))) as path,self.assertRaises(ValueError):
            assess(path,"permit_l",10,.2)
        rows=events()
        rows[-2][1]="OL"
        with capture(rows) as path,self.assertRaises(ValueError):
            assess(path,"permit_l",10,.2)
