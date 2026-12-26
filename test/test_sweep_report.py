"""Regression checks for the self-contained PCB2 comparison."""
from pathlib import Path
import json
import re
import shutil
import subprocess
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import build_sweep_report as report


class ReportTest(unittest.TestCase):
    def test_rebuild(self):
        doc=report.OUTPUT.read_text(encoding="utf8")
        self.assertEqual(doc,report.render())
        self.assertNotRegex(doc,r"(?:src|href)=[\"'](?:https?:|//)")
        data=json.loads(re.search(r'id="scores" type="application/json">([^<]+)</script>',doc)[1])
        self.assertEqual(len(data["scenarios"]),34)
        self.assertEqual(set(data["sources"]),{"160","all","confirm"})
        for name,d in data["scenarios"].items():
            f,a,p=d["fixed"],d["active"],d["pairs"]
            n={"bench":60,"all":1920,"confirm":420}[name.split("/")[0]]
            self.assertEqual(f["runs"],n)
            self.assertEqual(a["runs"],n)
            self.assertEqual(p["both"]+p["lost"],f["completed"])
            self.assertEqual(p["both"]+p["gained"],a["completed"])
            self.assertLessEqual(p["both"]+p["lost"]+p["gained"],n)
            self.assertEqual(sum(p[k] for k in ("shorter","same","longer")),p["both"])
            self.assertEqual(p["time_ms"] is None,p["both"]==0)
            self.assertEqual(p["median_delta_ms"] is None,p["both"]==0)
        cases=data["scenarios"]
        self.assertEqual(cases["bench/stock/6/0.025"]["pairs"]["both"],0)
        self.assertEqual(cases["all/40/servo60"]["pairs"]["examples"],
                         [["D","31542",0,4,5],["D","31425",3,5,3]])
        self.assertEqual(cases["confirm/stock/0/fixed6"]["fixed"]["completed"],319)
        self.assertEqual(cases["confirm/stock/6/fixed6"]["pairs"]["both"],390)

    def test_pair_keys(self):
        self.assertRaises(ValueError,report.comparison,{}, {})
        self.assertRaises(ValueError,report.comparison,{"one":{}},{"two":{}})

    @unittest.skipUnless(shutil.which("node"),"Optional Node.js runtime unavailable")
    def test_controls(self):
        subprocess.run(["node",ROOT/"test/sweep_report_check.js",report.OUTPUT],
                       cwd=ROOT,check=True,timeout=12)


if __name__=="__main__":
    unittest.main()
