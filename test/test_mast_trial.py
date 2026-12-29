"""Independent binary STL tests for the optional 240 x 2 mast trial."""
from collections import Counter, defaultdict
from hashlib import sha256
import json
import math
from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from pcb2_underside import TARGET, read_pads

OUT = TARGET.parent
REPORT = json.loads((OUT/'复核.json').read_bytes())
ARTIFACTS = REPORT['stl']


def minus(x, y):
    return tuple(a-b for a, b in zip(x, y, strict=True))


def cross(a, b):
    return tuple(a[i-2]*b[i-1]-a[i-1]*b[i-2] for i in range(3))


def dot(a, b):
    return math.fsum(x*y for x, y in zip(a, b, strict=True))


def faces(name):
    data = (OUT / name).read_bytes()
    return struct.iter_unpack('<12fH', data[84:])


def vertical(name, x, y):
    """Independent ray intersection in design coordinates, unflipped parts only."""
    info = ARTIFACTS[name]
    assert info['rotationX'] == 0
    a, b, c = info['rotatedOrigin_mm']
    x, y = x-a, y-b
    hits = set()
    for t in faces(name):
        _, _, _, u, v, w, l, m, n, p, q, r, _ = t
        area = (l-u)*(q-v)-(m-v)*(p-u)
        if abs(area) < 1e-10:
            continue
        s = ((x-u)*(q-v)-(y-v)*(p-u))/area
        z = ((l-u)*(y-v)-(m-v)*(x-u))/area
        if min(s,z,1-s-z) >= -1e-8:
            hits.add(round(c+w+s*(n-w)+z*(r-w), 4))
    return sorted(hits)


class Printed(unittest.TestCase):
    def test_all_files(self):
        self.assertEqual(len(ARTIFACTS), 8)
        for file, info in ARTIFACTS.items():
            with self.subTest(file=file):
                raw = (OUT/file).read_bytes()
                self.assertEqual(sha256(raw).hexdigest(), info['sha256'])
                self.assertEqual(struct.unpack_from('<I',raw,80)[0], info['faces'])
                self.assertEqual(len(raw), 84+50*info['faces'])
                edges, graph, volumes = Counter(), defaultdict(set), []
                for triangle in faces(file):
                    self.assertTrue(all(map(math.isfinite, triangle)))
                    normal, a, b, c = (triangle[i:i+3] for i in range(0,12,3))
                    n = cross(minus(b,a), minus(c,a))
                    self.assertGreater(math.hypot(*n), 1e-9)
                    self.assertGreater(dot(n,normal)/math.hypot(*n), .99999)
                    self.assertEqual(triangle[-1], 0)
                    for left, right in ((a,b),(b,c),(c,a)):
                        graph[left].add(right)
                        edges[(left,right)] += 1
                    volumes.append(dot(a,cross(b,c))/6)
                self.assertTrue(all(n==1 and edges[b,a]==1 for (a,b),n in edges.items()))
                seen, todo = set(), [next(iter(graph))]
                while todo:
                    item=todo.pop()
                    if item not in seen:
                        seen.add(item)
                        todo.extend(graph[item]-seen)
                self.assertEqual(seen, set(graph))
                self.assertAlmostEqual(math.fsum(volumes),info['volume_mm3'],delta=.003)
                for axis, length in zip(zip(*seen), info['dimensions_mm'], strict=True):
                    self.assertAlmostEqual(min(axis), 0, delta=.0001)
                    self.assertAlmostEqual(max(axis), length, delta=.0001)

    def test_tape(self):
        deck='头部穿带底板.stl'
        for x in (7.5,-7.5):
            for y in (-12,-6,0,6,12):
                self.assertEqual(vertical(deck,x,y),[132,132.8,134,134.8])
            for y in (-13.5,13.5):
                self.assertEqual(vertical(deck,x,y),[])
        for name, x, y, *_ in read_pads()['mounts']:
            self.assertEqual(vertical(deck,x,y),[],name)
        self.assertEqual(vertical(deck,0,3.5),[])
        self.assertEqual(vertical(deck,0,5.9),[132,133.6])
        self.assertEqual(vertical(deck,0,7.4),[132,134.8])
        self.assertEqual(vertical('走带试片.stl',0,0),[0,.8,2,2.8])

    def test_solder(self):
        item = 'PCB4留槽托架.stl'
        for x,y in [(-8,10),(-8,-10),(-9,0),(10,0)]:
            self.assertEqual(vertical(item,x,y),[-6.8969,-4.05])
        self.assertEqual(vertical(item,0,0),[])
        self.assertEqual(vertical(item,12,0),[-6.8969,-3.2969])
        self.assertEqual(REPORT['printedCarrier']['floor_mm'],2.8469)
        self.assertGreater(REPORT['printedCarrier']['marginAfter_mm'],.8)

    def test_ordered_board(self):
        self.assertEqual(json.loads(TARGET.read_bytes()),json.loads(json.dumps(read_pads())))
        g=REPORT['head']['bottom']
        self.assertEqual(g['pinTest'][0][:3],['strap 2',0,0])
        self.assertGreater(g['pinTest'][0][3],.29)
        self.assertAlmostEqual(g['raisedPins'][0][2],.9062,4)
        for name in ('J202','J203','J301','R206'):
            self.assertGreater(g['byGroup'][name]['near'][0][2],3)

    def test_static_only(self):
        self.assertEqual([v['yaw'] for v in REPORT['trials']], [0,-22.5])
        for v in REPORT['trials']:
            d=v['audit']
            self.assertEqual(len(v['contacts']),15)
            self.assertEqual(len(v['lowest']),23)
            self.assertEqual(len(d['bearing']),10)
            self.assertGreater(min(i['shell_mm'] for i in v['lowest']),2.4)
            self.assertEqual([p['end'] for p in d['path_mm']],
                [[0,0,18],[11,0,18],[11,36,18],[11,36,180]])
            self.assertGreater(d['path_mm'][-1]['nearest'][2],3.6)
            core=d['core']
            self.assertEqual(core['stages'][-1],[13,41,170])
            self.assertGreater(min(s[0][2] for s in core['route']),.57)
            self.assertEqual(core['tab'][0][0],'PCB4 marking tab')
            self.assertTrue(all(q[3]>0 for q in core['bigger']))
            self.assertEqual(len([q for q in core['leaveAll'] if q[3]>0]),2)
            self.assertTrue(all(r['blocked'] for r in d['rear']))
            self.assertEqual(d['max_pack'][2],.65)
            self.assertAlmostEqual(d['strap_mast'][2],.70)
        self.assertLess(REPORT['trials'][1]['audit']['prior_route'][2],.21)
        self.assertEqual(len(REPORT['head']['caster']),6)
        self.assertTrue(all(v['holder_mm3']>3 for v in REPORT['legacyWasherOverlap']))

    def test_caster(self):
        d=json.loads((OUT/'滚珠座复核.json').read_bytes())
        self.assertEqual(len(d['results']),2)
        self.assertLess(d['spread'],.003)
        for result in d['results']:
            self.assertEqual(len(result['limits']),4)
            for q in result['limits']:
                self.assertLess(q['flush38'],-.1)
                self.assertGreater(min(q['tube30'],q['lift38'],q['flush30']),.22)
        self.assertGreater(d['dimensions']['grip'],d['dimensions']['suppliedLength'])
        self.assertGreater(d['dimensions']['shellLowerBound'],1.6)
        self.assertGreater(d['dimensions']['tubeThreadBeyond'],.7)


if __name__ == '__main__':
    unittest.main()
