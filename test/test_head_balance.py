"""Shape, datum and independent force residuals for the unpowered 240 x 2 trial."""
from collections import Counter, defaultdict
from hashlib import sha256
import json
from math import cos, dist, fsum, hypot, isfinite, radians, sin, sqrt
from pathlib import Path
import struct
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from build_rearward_drive import SPEC, rolling_geometry
from build_small_pull_fixture import TARGET as JIG
from check_head_balance import CORNERS, G, OUTPUT, interaction, NOMINAL
from check_motor_face import assess
from test_mast_trial import cross, dot, minus

DIR = ROOT/'hardware/结构'
SEAT, DRIVE = DIR/'小磁座试样', DIR/'传动后移试样'
MODEL = json.loads(OUTPUT.read_bytes())
AUDIT = json.loads((DRIVE/'后移复核.json').read_bytes())


def summary(file):
    return json.loads(file.read_bytes())['stl']


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


class TrialGeometry(unittest.TestCase):
    def test_closed_parts(self):
        files = {root/name: info for root, page in ((SEAT,'小磁座复核'), (JIG,'夹具复核'))
                 for name, info in summary(root/(page+'.json')).items()}
        files.update({DRIVE/name: dict(sha256=sha) for name, sha in AUDIT['sha256'].items()
                      if name.endswith('.stl')})
        self.assertEqual(len(files),14)
        fits = json.loads((DRIVE / "C版轴端与线束.json").read_bytes())["fits"]
        self.assertEqual(sorted(fit["h"] for fit in fits), [16, 18, 20])
        for fit in fits:
            files[DRIVE / fit["name"]] = dict(sha256=fit["sha256"], lo=[-11.8, -10.8, 0],
                                               hi=[11.8, 10.8, 23 - fit["h"]])
        self.assertEqual(len(files), 17)
        dual = json.loads((DRIVE / "两档共用垫检查.json").read_bytes())
        self.assertEqual(dual["dimensions_mm"], [23.6, 21.6, 3])
        files[DRIVE / dual["name"]] = dict(sha256=dual["sha256"], lo=[-11.8, -10.8, 0],
                                           hi=[11.8, 10.8, 3])
        self.assertEqual(len(files), 18)
        self.assertEqual(set(files),{p for d in (SEAT,JIG,DRIVE) for p in d.glob('*.stl')})
        for file, info in files.items():
            with self.subTest(name=file.name):
                self.assertEqual(digest(file),info['sha256'])
                data=file.read_bytes()
                total=struct.unpack_from('<I',data,80)[0]
                self.assertEqual(len(data),84+total*50)
                edges, adjacent, volumes=Counter(),defaultdict(set),[]
                for tri in struct.iter_unpack('<12fH',data[84:]):
                    self.assertTrue(all(map(isfinite,tri)))
                    normal,a,b,c=(tri[i:i+3] for i in range(0,12,3))
                    axis=cross(minus(b,a),minus(c,a))
                    self.assertGreater(hypot(*axis),1e-9)
                    self.assertGreater(dot(axis,normal)/hypot(*axis),.99998)
                    self.assertEqual(tri[-1],0)
                    for p,q in ((a,b),(b,c),(c,a)):
                        edges[p,q]+=1
                        adjacent[p].add(q)
                    volumes.append(dot(a,cross(b,c))/6)
                self.assertTrue(all(k==1 and edges[b,a]==1 for (a,b),k in edges.items()))
                done,stack=set(),[next(iter(adjacent))]
                while stack:
                    v=stack.pop()
                    if v not in done:
                        done.add(v)
                        stack.extend(adjacent[v]-done)
                self.assertEqual(done,set(adjacent))
                for i,axis in enumerate(zip(*done)):
                    self.assertAlmostEqual(min(axis),info.get('lo',[0]*3)[i],delta=.0001)
                    if 'hi' in info:
                        self.assertAlmostEqual(max(axis),info['hi'][i],delta=.0001)
                self.assertEqual(info.get('lo',[0]*3)[2],0)
                self.assertGreater(fsum(volumes),0)
                if 'volume_mm3' in info:
                    self.assertAlmostEqual(fsum(volumes),info['volume_mm3'],delta=.006)

    def test_reuse_and_axes(self):
        self.assertEqual(len(AUDIT['reuse']),6)
        for file, expected in AUDIT['reuse'].items():
            self.assertEqual(digest(DIR/file),expected,file)
        self.assertEqual(digest(DRIVE/'后移复核.json'),MODEL['drive']['sha256'])
        self.assertEqual(AUDIT['degree'],14)
        self.assertGreaterEqual(AUDIT['min_gap_mm'],1.2)
        self.assertFalse(AUDIT['conflicts'])
        self.assertFalse(AUDIT['fixture']['variants']['front']['allowFull'])
        self.assertTrue(AUDIT['fixture']['variants']['rear']['allowFull'])
        self.assertTrue(AUDIT['fixture']['variants']['center']['allowFull'])
        self.assertGreater(AUDIT['fixture']['collision'],9)
        self.assertEqual(len(AUDIT['fixture']['spacers']),6)
        for q in AUDIT['axes']['rolling']:
            self.assertEqual(json.loads(json.dumps(rolling_geometry(SPEC,q['side']))),q)
            vel=cross(q['n'],(0.,1.,0.))
            self.assertAlmostEqual(dot(vel,q['shaft']),0,delta=1e-8)
            self.assertAlmostEqual(q['forward_lever_mm'],118*hypot(*vel),delta=1e-8)
            self.assertAlmostEqual(q['f'][1],0)
            self.assertGreater(abs(q['spin_axial_mm_per_rad']),20.)
        for q in AUDIT['axes']['original']:
            self.assertAlmostEqual(abs(q['straight_axial_mm_per_m']),51.594,places=3)
        for a,b in zip(AUDIT['fixture']['spacers'][:3],[2.775,2.05,3.225],strict=True):
            self.assertAlmostEqual(a['to']-a['from'],b)
        self.assertGreater(min(q['gap'] for q in AUDIT['fixture']['rear']['radialStack']),.8)

    def test_poweroff_contact_reach(self):
        raw=json.loads((DRIVE/'后移网格.json').read_bytes())
        nodes={p['id']:p for p in raw['objects']}
        for side,base,shaft in [(1,0,111),(-1,2,115)]:
            q=rolling_geometry(SPEC,side)
            tread=nodes[base]['pos']
            points=[tread[j:j+3] for j in range(0,len(tread),3)]
            outer=max(points,key=lambda p:hypot(*p))
            self.assertAlmostEqual(hypot(*outer),118.35,places=4)
            self.assertLess(dist(outer,[x*118.35 for x in q['n']]),.0001)
            center=nodes[shaft]['origin']
            for i,k in ((1,21.525),(2,28.575),(3,36.3)):
                p=nodes[shaft+i]['origin']
                self.assertAlmostEqual(dot(minus(p,q['hub']),q['shaft']),k,places=5)
                self.assertLess(hypot(*cross(minus(p,center),q['shaft'])),.0001)


class MagneticForce(unittest.TestCase):
    def test_field_symmetry_and_refinement(self):
        for setup in CORNERS.values():
            for dx in (0,.375,1.2):
                a,b=interaction(setup,dx),interaction(setup,-dx)
                self.assertAlmostEqual(a.fx,-b.fx)
                self.assertAlmostEqual(a.my,-b.my)
                self.assertAlmostEqual(a.fz,b.fz)
                self.assertLess(a.fz,0)
                if dx:
                    self.assertLess(a.my,0)
        self.assertGreater(interaction(NOMINAL,6).fz,0)
        self.assertLess(MODEL['refinement']['my'],.015)
        self.assertGreater(MODEL['old_pull_n'],MODEL['cases'][2]['inside']['g']*G)
        self.assertLess(MODEL['cases'][2]['cases']['tight']['rear_n'],0)
        self.assertGreater(MODEL['cases'][2]['cases']['nominal']['rear_n'],0)

    def test_translation_and_torque(self):
        # Re-evaluate the JavaScript solutions in fixed world axes with the
        # magnetic-force integral, without using the JS lookup or force solver.
        script="""const B=require('./tools/head_balance.js'),
        M=require('./hardware/结构/小磁座试样/磁力与轮压估算.json'),out=[];
        for(const n of [2,3,4,5,6])for(const [k,t] of Object.entries(M.pitch)){
          const {inside:a,head:b}=M.cases[n];
          for(const [acc,drag] of [[0,0],[.1,.08],[.3,0],[-.18,.05],[-.7,0]]){
            const req=B.demand(a,b,M.drive,M.drive.shell_g,acc,drag);
            out.push([n,k,acc,drag,B.solve(a,b,t,req)]);
          }
        }console.log(JSON.stringify(out))"""
        rows=json.loads(subprocess.check_output(['node','-e',script],cwd=ROOT))
        self.assertEqual(len(rows),75)
        used=0
        for i,k,acc,drag,state in rows:
            if state is None:
                continue
            used+=1
            case=MODEL['cases'][i]
            a,b=(case[key] for key in ('inside','head'))
            theta,rot=(radians(state[t]) for t in ('pitch','slip'))
            phi=theta+rot
            w,r,f,h=(state[t] for t in ('wheel','rear','front','back'))
            self.assertEqual(min(w,r,f,h)>0,state['possible'])
            shell=SPEC.shell_mass_g/1000
            # Independently approximate the thick shell with 200 thin layers.
            radii=[118+(j+.5)*.01 for j in range(200)]
            inertia=shell*2/3*fsum(u**4 for u in radii)/fsum(u**2 for u in radii)
            tau=120*(acc*(shell+(a['g']+b['g'])/1000+inertia/120**2)+drag)
            t=tau/(2*sqrt(118**2-36**2))
            mag=interaction(CORNERS[k],state['slip'])
            def world(angle,x,z):
                return x*cos(angle)+z*sin(angle), -x*sin(angle)+z*cos(angle)
            def check_body(mass,angle,force,mag_sign):
                x,z=world(angle,mass['mx'],mass['mz'])
                horizontal,vertical=world(angle,*force)
                fx,fz=world(theta,mag_sign*mag.fx,mag_sign*mag.fz)
                self.assertAlmostEqual(horizontal+fx,acc*mass['g']/1000,delta=.00012)
                self.assertAlmostEqual(vertical+fz,G*mass['g'],delta=.00012)
                torque=x*G-z*acc/1000+mag_sign*mag.my
                self.assertAlmostEqual(torque,tau if mag_sign<0 else 0,delta=.008)
            c=sqrt(118**2-20**2-36**2)
            check_body(a,theta,((-40*w+52*r)/118+2*t*c/hypot(c,20),
                                (2*c*w+sqrt(118**2-52**2)*r)/118+40*t/hypot(c,20)),-1)
            check_body(b,phi,((f-h)*26/120,(f+2*h)*sqrt(120**2-26**2)/120),1)
        self.assertGreaterEqual(used,60)


class PlateFit(unittest.TestCase):
    def test_two_conventions(self):
        dims=dict(thread='M3',holes_from_shaft_mm=[[0,-8.5],[0,8.5]],
                  pilot_diameter_mm=7.8,pilot_height_mm=1.0,shaft_diameter_mm=4.,
                  minimum_tapped_depth_mm=4.,minimum_required_engagement_mm=2.5)
        old=assess(dict(**dims,screw_under_head_length_mm=6.,washer_stack_mm=.3),.05)
        self.assertTrue(old['mounting_screen_pass'])
        self.assertAlmostEqual(old['screw_projection_mm'][0],3.05)
        base=dict(**dims,screw_overall_length_mm=5.,washer_stack_mm=0.,head_diameter_mm=5.6,
                  plate_thickness_mm=2.5,recess_mm=[[.45]*3,[.45]*3],unthreaded_allowance_mm=.2)
        q=assess(base,.05)
        self.assertTrue(q['full_design_slot_travel_fits'])
        self.assertTrue(q['mounting_screen_pass'])
        self.assertAlmostEqual(q['screw_projection_mm'][0],2.8)
        self.assertAlmostEqual(q['screw_projection_mm'][1],3.1)
        self.assertAlmostEqual(q['useful_engagement_lower_mm'],2.55)
        for patch in [dict(head_diameter_mm=6.6),dict(minimum_tapped_depth_mm=3.1),
                      dict(recess_mm=[[.45]*3,[.5,.4,-.1]]), dict(unthreaded_allowance_mm=.4),
                      dict(holes_from_shaft_mm=[[0,-8.5],[0,8.7]]), dict(pilot_diameter_mm=8.3)]:
            self.assertFalse(assess({**base,**patch},.05)['mounting_screen_pass'],patch)
        for patch in [dict(screw_under_head_length_mm=6.), dict(washer_stack_mm=.1),
                      dict(recess_mm=[[.45,float('nan'),.45],[.45]*3]),dict(recess_mm=[.4]),
                      dict(screw_overall_length_mm=True),dict(screw_overall_length_mm=0)]:
            with self.assertRaises(ValueError):
                assess({**base,**patch},.05)
        for error in (float('inf'),-1,0,True):
            with self.assertRaises(ValueError):
                assess(base,error)


if __name__=='__main__':
    unittest.main()
