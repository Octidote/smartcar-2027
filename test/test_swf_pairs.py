"""Independent consistency checks for paired nominal/clock-fitted observations."""
import csv
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import check_swf_arm as bench


class Comparison(unittest.TestCase):
    def test_fresh_stimulus(self):
        for group in bench.GROUPS:
            words,angle=bench.stimulus(group,38,15000)
            self.assertEqual(len(words),4800)
            self.assertGreater(min(words),1900)
            self.assertLess(max(words),2200)
            self.assertEqual((words,angle),bench.stimulus(group,38,15000))
            self.assertNotEqual(words,bench.stimulus(group,38,0)[0])
            self.assertEqual(angle,135 if group in ("bright","weak","mixed") else None)

    def test_classify(self):
        def row(angle):
            return dict(clipped=False,detected=angle is not None,bearing_deg=angle,interference=0)
        rows=[row(a) for a in (-179,-157.5,-149,None,135,None)]
        score=bench.score(rows,[181,180,180,30,None,None])
        self.assertEqual([score[k] for k in bench.FIELDS[4:9]],[2,1,1,1,1])
        self.assertEqual(score["max_error_deg"],"31.0000")
        self.assertRaises(ValueError,bench.score,rows,[1])
        self.assertRaises(ValueError,bench.score,[row(float("nan"))],[0])
        bad=row(None)
        bad["clipped"]=True
        self.assertRaises(ValueError,bench.score,[bad],[None])

    def test_summary(self):
        with bench.REFERENCE.open(encoding="utf8",newline="") as f:
            reader=csv.DictReader(f)
            self.assertEqual(tuple(reader.fieldnames),bench.FIELDS)
            records=list(reader)
        self.assertEqual(len(records),60)
        data={(int(row["clock_ppm"]),row["condition"],row["version"]):row for row in records}
        self.assertEqual(len(data),len(records))
        for _,ppm in bench.CLOCKS:
            for group in bench.GROUPS:
                a,b=(data[(ppm,group,v)] for v in ("SWC1","SWF1"))
                self.assertEqual(a["adc_sha256"],b["adc_sha256"])
                self.assertRegex(a["adc_sha256"],r"^[0-9a-f]{64}$")
                for r in (a,b):
                    self.assertEqual(r["windows"],"50")
                    index=7 if group in ("no_lamp","image_only") else 4
                    self.assertEqual(sum(int(r[k]) for k in bench.FIELDS[4:9]),50)
                    self.assertEqual(sum(int(r[k]) for k in bench.FIELDS[index:9 if index==7 else 7]),50)
                if ppm==0:
                    self.assertEqual(a,dict(b,version="SWC1"))
        # Preserve known limits instead of hiding an imperfect test case.
        self.assertGreater(int(data[(15000,"weak","SWF1")]["missed"]),0)
        self.assertGreater(int(data[(-30000,"mixed","SWC1")]["wrong_sector"]),0)


if __name__=="__main__":
    unittest.main()
