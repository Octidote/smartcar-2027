"""The phone worksheet must feed both existing CSV readers, with the right axes."""
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from build_overhead import PAGE, render
from align_odometry_video import VIDEO, align, anchor_intervals, read_csv
from check_head_tracking import CONDITIONS, FIELDS, evaluate, read_trials


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return (y*w-z*v, z*u-x*w, x*v-y*u)


def dot(a, b):
    return sum(p*q for p, q in zip(a, b, strict=True))


class Tracking(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fixture = json.loads(subprocess.check_output(
            ['node', 'test/overhead_check.js', '--fixture'], cwd=ROOT))

    def test_html(self):
        self.assertEqual(PAGE.read_bytes(), render())

    def test_tangent_rays(self):
        f = self.fixture
        h, radius = f["cal"]["H"], f["cal"]["R"]
        for row, frame in zip(f["rows"], f["raw"]["frames"], strict=True):
            centre = (row["x"]-500, row["y"]-320, radius-h)
            for u, v in frame["rim"]:
                ray = (u-60-500, 700-v-320, -h)
                self.assertAlmostEqual(math.hypot(*cross(ray, centre))/math.hypot(*ray), radius)

    def test_full_wheel_vectors(self):
        r, outer, y, x = 118, 120, 36, 20
        a = math.sqrt(r*r-y*y)
        z = -math.sqrt(a*a-x*x)
        for sample in self.fixture['kin']:
            t, pitch, spin = sample['theta'], sample['pitch'], sample['k']
            forward = (x*math.cos(pitch)+z*math.sin(pitch), 0, z*math.cos(pitch)-x*math.sin(pitch))
            tangent = (-forward[2]/a, 0, forward[0]/a)
            relative = (-sample['left']/outer, 0, (spin-1)*t)
            for sign in (1, -1):
                loc = (forward[0], sign*y, forward[2])
                axle = cross(tangent, [u/r for u in loc])
                slip = cross(relative, loc)
                self.assertAlmostEqual(dot(slip, tangent)*sign, sample['halfDiff'])
                self.assertAlmostEqual(-dot(slip, axle), sample['drag'])
            # A straight shell has angular displacement s / R. The carrier pitch
            # enters the relative angular displacement with the opposite sign.
            step, dp = 88, .15
            v = cross((0, step/outer-dp, 0), loc)
            self.assertAlmostEqual(-dot(v, tangent)/sample['forwardScale'], step-outer*dp)

    def test_video_alignment(self):
        trace = [dict(session=4, index=i+1, elapsed_ms=i*5) for i in range(361)]
        anchors = anchor_intervals(trace, [
            dict(index=1, video_ms=0, video_margin_ms=.5, trace_margin_ms=.5),
            dict(index=361, video_ms=1800, video_margin_ms=.5, trace_margin_ms=.5)])
        with TemporaryDirectory() as folder:
            file = Path(folder)/'data.csv'
            file.write_text(self.fixture['csv']['video'], 'utf8', newline='')
            video = read_csv(file, VIDEO)
        rows = align(trace, anchors, video, .15, 1.8)
        for row, point in zip(rows, self.fixture['rows'], strict=True):
            session, index, x, y, heading, margin, error = row
            self.assertEqual(session, 4)
            self.assertEqual(index, point['ms']/5+1)
            self.assertAlmostEqual(x, point['x']/1000)
            self.assertAlmostEqual(y, point['y']/1000)
            self.assertAlmostEqual(heading, point['body'])
            self.assertGreater(margin, .002)
            self.assertGreater(error, math.radians(1))

    def test_tracking_reader(self):
        with TemporaryDirectory() as work:
            csvfile = Path(work)/'head.csv'
            csvfile.write_text(self.fixture['csv']['head'], 'utf8', newline='')
            with csvfile.open(encoding='utf8', newline='') as f:
                records = csv.DictReader(f)
                self.assertEqual(tuple(records.fieldnames), FIELDS)
                self.assertTrue(all(x['source'] == 'video, "synthetic"' for x in records))
            with self.assertRaises(ValueError):
                read_trials(csvfile)  # single condition is insufficient
            with csvfile.open('a', encoding='utf8', newline='') as f:
                writer = csv.writer(f)
                for k in CONDITIONS:
                    if k != 'left':
                        for t in range(3):
                            writer.writerow([k, k, t*100, 0, 0, 2, 'synthetic'])
            report = evaluate(read_trials(csvfile), 5)
            self.assertAlmostEqual(report['max_observed_tracking_error_deg'], 6.9616532676+2)
            self.assertAlmostEqual(report['static_head_to_body_yaw_rad'], 0)
