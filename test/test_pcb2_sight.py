"""Cross-check browser rays using independent global rotations and slab intersections."""
import json
from math import radians, cos, sin, dist, hypot
from pathlib import Path
import random
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from build_pcb2_sight import make_model, render, render_gap, TARGET, GAP
from check_close_optics import clear_window, geometry
from build_mechanical_model import PCB_THICKNESS


BASE = dict(diameter=240, center=120, height=266.9062, light=15, pitch=0, trim=0, azimuth=0,
            distance=300, margin=5)


def run_js(inputs):
    source = """
    const {model,inputs}=JSON.parse(require("fs").readFileSync(0,"utf8"));
    const api=require("./tools/pcb2_sight.js"),engine=api.make(model);
    console.log(JSON.stringify(inputs.map(a=>{
      try{
        const fn=engine.prepare(a),r=fn();
        if(a.sweep){const s=api.scan(fn,a.distance);return [s.nominal,s.seen,s.pairs]}
        return [r.mask,r.possible,r.rows.map(w=>[w.gap,w.front,w.edge,w.code])];
      }catch(e){return "invalid"}
    })));
    """
    data = json.dumps({"model": make_model(), "inputs": inputs})
    return json.loads(subprocess.check_output(["node", "-e", source], input=data.encode(), cwd=ROOT))


class EightRays(unittest.TestCase):
    def test_page_and_singleton(self):
        self.assertEqual(TARGET.read_bytes(), render())
        self.assertEqual(GAP.read_bytes(), render_gap())
        runs = run_js([{**BASE, "distance": d} for d in [150, 200, 250, 300]] +
                      [{**BASE, "azimuth": 22.5}, {**BASE, "azimuth": -22.5}])
        for row, gap in zip(runs, [-26.20, -9.22, 3.01, 11.59]):
            self.assertAlmostEqual(row[2][0][0], gap, delta=.01)
        self.assertEqual([r[0] for r in runs], [0, 0, 0, 1, 3, 129])
        self.assertEqual([r[2][0][3] for r in runs[:4]], ["shell", "shell", "near", "clear"])
        self.assertTrue(runs[3][2][1][2] and runs[3][2][7][2])

    def test_pose_sweep(self):
        runs = run_js([{**BASE, "distance": d, "pitch": p, "sweep": True}
                       for p in (0, -5, 5) for d in (200, 250, 300)])
        self.assertEqual(runs[:3], [[0, 0, 0], [360, 0, 0], [360, 360, 304]])
        self.assertEqual(runs[3:6], runs[6:])
        self.assertEqual(runs[5], [360, 360, 242])

    def test_missing_or_inside(self):
        trials = [{**BASE, k: v} for k, v in [("height", None), ("center", 110), ("diameter", 320),
                  ("margin", -1), ("shift", 81), ("shift", None), ("pitch", 16), ("height", 239), ("light", -1), ("distance", 0)]]
        invalid = run_js(trials)
        self.assertEqual(invalid[:-1], ["invalid"] * (len(trials)-1))
        self.assertEqual(invalid[-1][0], 0)
        self.assertTrue(all(r[3] == "inside" for r in invalid[-1][2]))

    def test_global_pose_oracle(self):
        rng = random.Random(71)
        inputs = []
        for _ in range(320):
            d = rng.choice([240, 250])
            inputs.append({**BASE, "diameter": d, "center": d/2, "height": d + rng.uniform(24, 33),
                           "shift": rng.uniform(-55, 55), "pitch": rng.uniform(-9, 9), "trim": rng.uniform(-3, 3),
                           "distance": rng.uniform(140, 950), "azimuth": rng.uniform(-180, 180),
                           "light": rng.uniform(4, 32), "margin": rng.uniform(0, 7)})
        windows, edges = geometry()
        for a, result in zip(inputs, run_js(inputs), strict=True):
            m = a["margin"]
            h = a["height"] - a["center"] - .5 - PCB_THICKNESS/2
            pa, tilt, az = map(radians, [a["pitch"], a["pitch"]+a["trim"], a["azimuth"]])
            q = (a["distance"]*cos(az), a["distance"]*sin(az), a["light"]-a["center"])
            ox = a["shift"]*cos(pa)+h*sin(pa)+.5*PCB_THICKNESS*sin(tilt)
            oz = -a["shift"]*sin(pa)+h*cos(pa)+.5*PCB_THICKNESS*cos(tilt)
            c, s = cos(tilt), sin(tilt)
            lamp = ((q[0]-ox)*c-(q[2]-oz)*s, q[1], (q[0]-ox)*s+(q[2]-oz)*c)
            expected = possible = 0
            for j, (window, local) in enumerate(windows):
                x, y, z, _, _ = window
                p = (ox+x*c+z*s, y, oz-x*s+z*c)
                length = dist(p, q)
                # The law of cosines yields the projection onto the segment.
                projection = (hypot(*p)**2 + length**2 - hypot(*q)**2)/(2*length)
                shortest = hypot(*p) if projection <= 0 else hypot(*q) if projection >= length else (
                    max(0., hypot(*p)**2-projection**2)**.5)
                gap = shortest - a["diameter"]/2
                status = clear_window(window, lamp, edges, local)
                measured, front, edge, _ = result[2][j]
                self.assertAlmostEqual(gap, measured, places=7)
                self.assertEqual((front, edge), (status > 0, status == 1))
                if status == 2 and gap > 0:
                    possible |= 1 << j
                    if gap > m:
                        expected |= 1 << j
            self.assertEqual(result[:2], [expected, possible])


if __name__ == "__main__":
    unittest.main()
