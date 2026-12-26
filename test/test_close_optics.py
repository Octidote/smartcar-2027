import csv
from math import acos, degrees, dist
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from check_close_optics import adjacent, geometry, screen, segment_hits
from compare_window_flare import compare, contour, load_archive, pad_gap, pour_screen
from build_mechanical_model import ray_edges


class CloseOptics(unittest.TestCase):
    def test_intersections(self):
        for mask in (3,129,192):
            self.assertTrue(adjacent(mask))
        for mask in (0,1,5,128,85):
            self.assertFalse(adjacent(mask))
        self.assertTrue(segment_hits(0,0,1,0,[(.5,0,1,0)]))
        self.assertFalse(segment_hits(0,0,1,0,[(1.01,0,2,0)]))
        self.assertTrue(segment_hits(0,0,1,0,[(.5,-1,.5,1)]))
        windows,edges = geometry()
        for channel in (1,7):
            x,y,z,_,_ = windows[channel][0]
            hit = sorted(z+(-251.4062-z)*t for t in ray_edges(
                (x,y),(250-x,-y),[((a,b),(c,d)) for a,b,c,d in edges]))
            self.assertEqual(len(hit),2)
            self.assertAlmostEqual(hit[0],-1.559,delta=.001)
            self.assertAlmostEqual(hit[1],-.951,delta=.001)

    def test_screen(self):
        board = geometry()
        with (ROOT/"test/head-close-optics.csv").open(encoding="ascii") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows),340)
        for r in rows:
            self.assertLessEqual(int(r["clear_pairs"]),int(r["front_pairs"]))
        for i in (1,16,47,176,323):
            row = rows[i]
            result = screen(*board, *(int(row[k]) for k in ("shell_mm","rise_mm","pitch_deg","distance_mm")))
            self.assertEqual(row,{k:str(v) for k,v in result.items()})
        for d in (40,44,50,53):
            result = screen(*board,240,0,0,d,steps=36000)
            coverage = min(1,max(0,degrees(acos(36.8267/d))/22.5-1))
            self.assertAlmostEqual(result["front_pairs"]/36000,coverage,delta=.0004)
            self.assertEqual(result["front_pairs"],result["clear_pairs"])

    def test_gerber(self):
        pts,pads = load_archive()
        old = contour(36.95,.6)
        self.assertEqual(len(pts),512)
        self.assertLess(max(min(dist(a,b) for b in old) for a in pts),.0001)
        self.assertAlmostEqual(pad_gap(geometry(pts)[1],pads),.3219,delta=.0001)
        self.assertEqual(pour_screen(geometry(contour(36.75,2))[1])[::2],[16,16])

    def test_candidates(self):
        with (ROOT/"test/head-flare-review.csv").open(encoding="ascii") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows),224)
        self.assertEqual(rows,[{k:str(v) for k,v in r.items()} for r in compare()])
        for row in rows:
            self.assertLessEqual(int(row["tolerance_grid"]),int(row["nominal"]))
            if float(row["slope"]) >= .95:
                self.assertEqual(row["nominal"],"91")
