"""Reproducible sensitivity check. Candidate weights stay out of the firmware."""
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import compare_sweep_response as model


class Response(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data=model.rows(model.SAVED)

    def test_boundary_case(self):
        gain,restored,counts=model.paired_limit()
        self.assertAlmostEqual(gain*restored,.947,places=6)
        self.assertEqual(counts,{"peak":34})

    def test_negative_control(self):
        table=model.validate(self.data)
        self.assertEqual(len(table),1440)
        def wrong(m,scene="mixed",track="warm"):
            return sum(r["any_wrong"] for (_,_,mode,s,t),r in table.items() if (mode,s,t)==(m,scene,track))
        self.assertEqual(wrong("fixed"),1990)
        self.assertEqual(wrong("restored"),2409)
        self.assertEqual(wrong("restored18"),1228)
        for mode in model.MODES:
            self.assertEqual(wrong(mode,"alias","cold"),0)
            self.assertEqual(wrong(mode,"alias","warm"),108)
        self.assertGreater(table[15000,-100,"restored18","mixed","cold"]["any_wrong"],
                           table[15000,-100,"fixed","mixed","cold"]["any_wrong"])

    def test_invalid_reports(self):
        self.assertRaises(ValueError,model.validate,self.data[:-1])
        for field,val in [("ppm",20000),("any_wrong",900000),("mode","other"),("estimate_ppm",0),
                          ("track","warm"),("trials",2500),("any_enabled",0),("worst_run",7),
                          ("any_correct",int(self.data[0]["any_correct"])-1)]:
            with self.subTest(field=field):
                self.assertRaises(ValueError,model.validate,[dict(self.data[0],**{field:val}),*self.data[1:]])


if __name__=="__main__":
    unittest.main()
