"""Independent Python projection, grade, energy and axis conversion checks."""
from argparse import Namespace
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from measure_beacon_grade import measure
from size_drivetrain import read_energy_tracks, sampled_crossing_energy


class SideView(unittest.TestCase):
    def test_python_cli_matches_standalone_app(self):
        raw=subprocess.check_output(['node','test/lamp_path_check.js','--fixture'],cwd=ROOT)
        fixture=json.loads(raw)
        args=Namespace(plane_margin_m=.00015,pixel_margin=.25,extent_m=.17,
                       max_step_m=.015,between_points_deg=1.)
        with TemporaryDirectory() as temp:
            ref,points=Path(temp)/'reference.csv',Path(temp)/'points.csv'
            for file,material in zip((ref,points),fixture['csv'],strict=True):
                file.write_text(material,'utf8',newline='')
            result=measure(ref,points,args)
        page=fixture['path']
        self.assertAlmostEqual(result['measured_path_grade_deg'],page['measured_path_grade_deg'])
        self.assertAlmostEqual(result['largest_reference_residual_m'],page['largest_reference_residual_m'])
        for a,b in zip(read_energy_tracks(result),read_energy_tracks(page),strict=True):
            self.assertEqual(a['trial'],b['trial'])
            self.assertEqual(a['points'],b['points'])
            self.assertAlmostEqual(a['uphill_secant_upper_deg'],b['uphill_secant_upper_deg'])
            for x,y in zip(a['energy_samples'],b['energy_samples'],strict=True):
                for k in x:
                    self.assertAlmostEqual(x[k],y[k],places=10)
        for group in fixture['power']['result']:
            mass,drag=1.20,group['drag']
            effective=mass+.4*.43*(120**5-118**5)/(120**3-118**3)/120**2
            demand=120*(mass*9.80665*math.sin(math.radians(result['measured_path_grade_deg']))+drag)
            self.assertAlmostEqual(group['row']['req']['torque'],demand,places=7)
            self.assertAlmostEqual(group['reference'][0],.5*effective*.18**2,places=8)
            checks=sampled_crossing_energy(result['trials'],mass,effective,.18,-drag)
            for a,b in zip(checks,group['energy'],strict=True):
                self.assertEqual(a['trial'],b['trial'])
                self.assertAlmostEqual(a['peak_sampled_energy_deficit_j'],b['work'],delta=.000006)


if __name__=='__main__':
    unittest.main()
