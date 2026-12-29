"""Flat 25 mm pitch pull-test fixture for 10 x 10 x 2 mm nonmagnetic blanks first."""
import argparse
from hashlib import sha256
from itertools import product
from math import cos, radians, sin
from tempfile import TemporaryDirectory
from pathlib import Path
import json

from build_magnet_pull_fixture import spacer
from build_mechanical_model import ROOT, check_meshes, export_stl, solid_boxes

TARGET = ROOT/'hardware/结构/小磁座试样/方片拉力夹具'
FLOOR = 1.
GAPS = (7.5, 8., 8.5)
PITCH = 25.
HALF = PITCH/2


def opening(x, y, size, z=-.2, end=4):
    return ((x-size/2,x+size/2),(y-size/2,y+size/2),(z,end))


def plastic(name, pieces, cuts):
    return solid_boxes(name, 'Flat test fixture', pieces, cuts)[0]


def tray():
    # Bottom surface is the datum. All pockets and cover fasteners are
    # independent of the central recessed pull loop and spacer support ring.
    pieces = [((-28,28),(-17,17),(0,FLOOR)), ((-6.6,6.6),(-8,8),(0,4.8))]
    holes = [((-2.2,2.2),(-7,7),(-.2,1.8))]
    for sign in (-1,1):
        x = HALF*sign
        holes.append(opening(0,5*sign,3.4,end=5))
        pieces.append(((x-6.35,x+6.35),(-12.6,12.6),(0,3.5)))
        holes.append(opening(x,0,10.6,z=FLOOR))
        for y in (-9,9):
            holes += [opening(x,y,2.4), opening(x,y,4.6,end=1.85)]
        pieces.append((tuple(sorted([sign*18,sign*28])),(-4,4),(0,3.5)))
        holes.append(opening(sign*24,0,3.6))
    return plastic('Square fixture tray',pieces,holes)


def cover():
    return plastic('Square fixture keeper', [((-5.8,5.8),(-11.9,11.9),(0,1.5))],
                   [opening(0, y, 2.4) for y in (-9,9)])


def verify():
    parts = {'方片托盘-两件.stl': (tray(),2), '方片压盖-四件.stl': (cover(),4)}
    for gap in GAPS:
        h = gap-2*FLOOR
        parts[f'框{h:.1f}-面距{gap:.1f}.stl'] = (spacer(h)[0],1)
    check_meshes([p for p,_ in parts.values()])
    assert 1.85+6-3.5-1.5-1.6 > 1  # remaining thread with M2 x 6 and 1.6 thick nut
    assert 9-4.6/2-5.3 >= 1.39
    # Four 1 x 1 mm witness patches continue to bear against the upper
    # tray at the exact orientations used in the worksheet. Test each
    # rectangle against the face openings as well as the outline.
    contacts = ((-20.75,0),(20.75,0),(0,-13.75),(0,13.75))
    limit = 100
    for yaw, shift in product((0,20,-20),(-1.,0.,1.)):
        c, s = cos(radians(yaw)), sin(radians(yaw))
        for a,b in contacts:
            x, y = c*a+s*(b-shift), -s*a+c*(b-shift)
            margin = min(28-abs(x),17-abs(y),max(abs(x)-2.2,abs(y)-7),
                         max(abs(abs(x)-24)-1.8,abs(y)-1.8),
                         max(abs(abs(x)-HALF)-2.3,abs(abs(y)-9)-2.3))
            limit = min(limit,margin)
            assert margin > .71, (x,y,margin)
    return parts,limit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write',action='store_true')
    opts=parser.parse_args()
    parts, margin = verify()
    info = {'floor_mm': FLOOR, 'pitch_mm': PITCH, 'gap_mm': GAPS,
            'witness_mm': round(margin,5), 'stl': {}}
    with TemporaryDirectory() as folder:
        for name,(solid,count) in parts.items():
            file=Path(folder)/name
            export_stl(solid,file)
            info['stl'][name]={'copies':count,'sha256':sha256(file.read_bytes()).hexdigest(),
                               'mass_solid_g':round(solid.mass_g,4),
                               'bounds_mm':solid.bounds()}
        info['total_print_g']=round(sum(p.mass_g*n for p,n in parts.values()),3)
        (Path(folder)/'夹具复核.json').write_text(json.dumps(info,ensure_ascii=False,indent=2)+'\n',
                                               'utf8', newline='\n')
        for f in Path(folder).iterdir():
            target=TARGET/f.name
            if opts.write:
                TARGET.mkdir(parents=True,exist_ok=True)
                target.write_bytes(f.read_bytes())
            if target.read_bytes()!=f.read_bytes():
                raise ValueError('Update '+str(target))
        print('Two trays, four covers and three spacers. Solid PETG g:',info['total_print_g'],
              'witness patch margin mm:',info['witness_mm'])


if __name__=='__main__':
    main()
