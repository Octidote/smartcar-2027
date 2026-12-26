"""Clock synthesis, transfer, C mission and field comparison regression."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from compare_clock_mission import CLOCKS, analyze, course, finish, matrix, routes, rows, simulate
from compare_finish_link import run

DATA = ROOT/"test"


def strings(data):
    return [{k:str(v) for k,v in r.items()} for r in data]


class ClockMission(unittest.TestCase):
    def test_transfer(self):
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp)/"check.exe"
            subprocess.run(["gcc","-O2","-std=c11","-Wconversion","-Werror","-Wshadow","-Wall","-Wextra",
                            "-pedantic","-Ifirmware/head","-Ifirmware/common","-Ifirmware/body",
                            "-DHEAD_BENCH_150K","-DHEAD_BENCH_QUEUED","-DTEST_STREAM_COHERENT",
                            "-DTEST_STREAM_STAGGER","-DTEST_SWEEP_CLOCK","test/clock_basis_check.c",
                            "firmware/body/mission.c","firmware/head/observation_link.c","firmware/common/head_link.c",
                            "-lm","-o",exe],check=True,cwd=ROOT)
            self.assertIn("mission checks OK",subprocess.check_output([exe],text=True))

    def test_cold(self):
        prior = rows(DATA/"scan-phase-mix.csv")
        for hold, wanted in [(False,[(9917,8112,2301),(6907,5,0),(46080,0,0)]),
                              (True,[(12884,24430,5683),(8297,8,5),(75618,0,0)])]:
            for clock,counts in zip(CLOCKS,wanted,strict=True):
                data = rows(DATA/f"mission-{'holdout-' if hold else ''}{clock}.csv")
                result = analyze(data,hold)
                actual = result["mixed","original","cold"]
                self.assertEqual((actual["any_correct"],actual["any_wrong"],actual["any_wrong_forward"]),counts)
                self.assertEqual(actual["trials"],76800 if hold else 46080)
                if not hold and clock=="uniform":
                    self.assertEqual([{k:r[k] for k in prior[0]} for r in data if r["track"]=="cold"],prior)
                if hold and clock=="sweep":
                    self.assertEqual(simulate([1],replay=True,clock=clock,holdout=True),
                                     [r for r in data if r["board"]=="1"])
                    for track,expected in (("warm",76447),("cold_gap",72885),("warm_gap",74877)):
                        a = result["mixed","original",track]
                        self.assertEqual((a["any_correct"],a["any_wrong"]),(expected,0))
                    for changed in (data[1:],data+[data[0]], [dict(data[0],seen="0"),*data[1:]],
                                    [dict(data[0],any_wrong_forward="81"),*data[1:]]):
                        self.assertRaises(ValueError,analyze,changed,hold)

    def test_noise(self):
        recorded = rows(DATA/"clock-sweep-matrix.csv")
        self.assertEqual([{"lit_scans":"",**r} for r in matrix()],recorded)
        for label,n in (("noise",52992),("images",31104),("cutoff",23040)):
            self.assertEqual(sum(int(r["windows"]) for r in recorded if r["sweep"]==label),n)
        for freq,n in ((40000,3427),(110000,0),(190000,0),(640000,342)):
            self.assertEqual(sum(int(r["detected"]) for r in recorded if r["sweep"]=="images" and
                                 abs(110000+int(r["offset_hz"])-freq)<=200),n)

    def test_field(self):
        path = DATA/"clock-sweep-routes.csv"
        end = DATA/"clock-sweep-finish.csv"
        base,trial,delta=routes(path)
        self.assertEqual((base["completed"],trial["completed"],delta["longer"]),(480,480,256))
        self.assertEqual((base["wrong"],trial["wrong"]),(267,202))
        before,after=finish(end)
        self.assertEqual((before["at5"],after["at5"],after["old"],after["mixed"]),(56,54,53,1))
        self.assertEqual((after["completed"],after["resumed"],max(after["last"])),(480,0,5))
        samples = [(path,course(("CD",560),"34521")),
                   (end,run((3,"jitter",(-2,2,"CD",560,50,"34521",0)),sweep_clock=True))]
        for source,replayed in samples:
            self.assertEqual(strings(replayed),[r for r in rows(source)
                                                if r["layouts"]=="CD" and r["order"]=="34521"])
        with tempfile.TemporaryDirectory() as temp:
            dest = Path(temp)/"tampered.csv"
            for source,fn,changes in ((path,routes,dict(bias_deg="1")),(path,routes,dict(triggers="4")),
                                      (end,finish,dict(first_rx_rel_ms="8")),(end,finish,dict(resumed="1"))):
                data=rows(source)
                data[0].update(changes)
                with dest.open("w",encoding="ascii",newline="") as stream:
                    w=csv.DictWriter(stream,fieldnames=list(data[0]))
                    w.writeheader()
                    w.writerows(data)
                self.assertRaises(ValueError,fn,dest)


if __name__=="__main__":
    unittest.main()
