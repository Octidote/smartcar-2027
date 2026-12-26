"""Check only the specific EasyEDA PCB2 Gerber dialect used in these exports."""
import argparse
from collections import defaultdict
from hashlib import sha256
from io import BytesIO
import json
from math import atan2, ceil, cos, dist, floor, hypot, pi, radians, sin
from pathlib import Path
import re
from zipfile import ZipFile

from check_close_optics import geometry, inside, segment_hits
from compare_edge_courses import SHAPES
from compare_window_flare import contour, load_archive, pad_gap, pcb2, point_gap, rotate, xy

LAYERS = ("Gerber_TopLayer.GTL","Gerber_BottomLayer.GBL","Gerber_InnerLayer1.G1","Gerber_InnerLayer2.G2")
DRILLS = ("Drill_PTH_Through.DRL","Drill_NPTH_Through.DRL","Drill_PTH_Through_Via.DRL")
ARC_TOL = .0001


def instructions(s):
    # Ignore time comments, unreferenced tools and tool numbering. Keep
    # every used aperture definition and all non-pour drawing operations.
    s = re.sub(r'G04 Copper Start\*.*?G04 Copper End\*','',s,flags=re.S)
    tools = dict(re.findall(r'%ADD(\d+)([^*]+)\*%',s))
    return [tools[line[4:-1]] if line.startswith('G54D') else line for line in s.splitlines()
            if line and not line.startswith(("G04","%ADD"))]


def arc(a,b,i,j,cw):
    centre = a[0]+i,a[1]+j
    r = hypot(i,j)
    mismatch = abs(dist(b,centre)-r)
    if r == 0 or mismatch > .00005:
        raise ValueError(f"Inconsistent arc radii {mismatch}")
    initial = atan2(-j,-i)
    end = atan2(b[1]-centre[1],b[0]-centre[0])
    direction = -1 if cw else 1
    sweep = direction*((direction*(end-initial))%(2*pi) or 2*pi)
    steps = max(1,ceil(abs(sweep)*(r/(8*ARC_TOL))**.5))
    p = a
    for n in range(1,steps+1):
        t = initial+sweep*n/steps
        q = b if n==steps else (centre[0]+r*cos(t),centre[1]+r*sin(t))
        yield p,q
        p = q


def strokes(s):
    if "%FSLAX45Y45*%" not in s or "%MOMM*%" not in s or "G75*" not in s:
        raise ValueError("Unexpected Gerber format")
    tools = {n:(kind,tuple(map(float,dims.split('X')))) for n,kind,dims in
             re.findall(r'%ADD(\d+)(C|Rect|R|O),([.\dX]+)\*%',s)}
    pos = aperture = None
    region = False
    for line in s.splitlines():
        if not line or line.startswith(("G04","%ADD")) or line in (
            "%FSLAX45Y45*%", "%MOMM*%", "G75*", "M02*", "%LPD*%", "%LPC*%", "%AMRect*21,1,$1,$2,0,0,$3*%"):
            continue
        if line in ("G36*","G37*"):
            region = line == "G36*"
            continue
        if line.startswith("G54D"):
            aperture = tools[line[4:-1]]
            continue
        match = re.fullmatch(r"G0([123])X(\d+)Y(\d+)(?:I(-?\d+)J(-?\d+))?D0([123])\*",line)
        if not match:
            raise ValueError("Unsupported drawing command "+line)
        interp,x,y,i,j,op = match.groups()
        p = xy(x,y)
        if op == "1":
            if not region and aperture[0] != "C":
                raise ValueError("Non-circular stroke")
            width = 0 if region else aperture[1][0]/2
            if interp == "1":
                yield pos,p,width,"region" if region else "line"
            else:
                for a,b in arc(pos,p,int(i)/1e5,int(j)/1e5,interp=="2"):
                    yield a,b,width+ARC_TOL+.00005,"arc"
        elif op == "3":
            kind,dims = aperture
            if kind=="C":
                yield p,p,dims[0]/2,"round"
            else:
                # Circumscribe obrounds by their bounding rectangles. Also
                # retain all clear-polarity primitives for a pessimistic check.
                w,h,*angle = dims
                corners = [(p[0]+dx,p[1]+dy) for dx,dy in
                           (rotate(a*w/2,b*h/2,radians(angle[0] if angle else 0))
                            for a,b in ((1,1),(-1,1),(-1,-1),(1,-1)))]
                for a,b in zip(corners,corners[1:]+corners[:1]):
                    yield a,b,0,"rectangle"
        pos = p


def bins(a,b,pad):
    for i in range(floor(min(a[0],b[0])-pad),floor(max(a[0],b[0])+pad)+1):
        for j in range(floor(min(a[1],b[1])-pad),floor(max(a[1],b[1])+pad)+1):
            yield i,j


def layer_screen(s,edges):
    idx = defaultdict(set)
    for edge in edges:
        for cell in bins(edge[:2],edge[2:],0):
            idx[cell].add(edge)
    centre_distance = min(point_gap((0,0),edge[:2],edge[2:]) for edge in edges)
    limit,kind = 1.0,"at_least_1mm"
    primitives = 0
    checked = set()
    if not inside(0,0,edges):
        raise ValueError("Board does not contain its origin")
    for a,b,r,label in strokes(s):
        primitives += 1
        if max(hypot(*a),hypot(*b))+r+limit < centre_distance:
            continue
        for p in (a,b):
            if hypot(*p)>=centre_distance and p not in checked:
                if not inside(*p,edges):
                    raise ValueError(f"Copper outside board at {p}")
                checked.add(p)
        near = set()
        for cell in bins(a,b,r+limit):
            near.update(idx[cell])
        for edge in near:
            c,d=edge[:2],edge[2:]
            if segment_hits(*a,b[0]-a[0],b[1]-a[1],[edge]):
                raise ValueError("Copper crosses outline")
            gap=min(point_gap(a,c,d),point_gap(b,c,d))
            if a!=b:
                gap=min(gap,point_gap(c,a,b),point_gap(d,a,b))
            gap-=r
            if gap<=0:
                raise ValueError("Non-positive clearance")
            if gap<limit:
                limit,kind=gap,label
    if not primitives:
        raise ValueError("No copper primitives")
    return dict(screened_gap_mm=round(limit,5),closest=kind,segments=primitives)


def checked_outline(z,expected):
    drawing = z.read("Gerber_BoardOutlineLayer.GKO").decode("ascii")
    if "%FSLAX45Y45*%" not in drawing or "%MOMM*%" not in drawing:
        raise ValueError("Unexpected board units")
    points = [xy(x,y) for x,y in re.findall(r"G01X(\d+)Y(\d+)D0[12]\*",drawing)]
    if len(points)!=513 or points[0]!=points[-1] or drawing.count("D02*")!=1 or "G02X" in drawing or "G03X" in drawing:
        raise ValueError("Unexpected outline")
    points.pop()
    error = min(max(dist(p,expected[(direction*j)%512]) for j,p in enumerate(points)) for direction in (-1,1))
    if error>.0001:
        raise ValueError("Notch mismatch")
    return points,error


def check(data,variant):
    original,pads = load_archive()
    expected = original if variant=="stock" else contour(*SHAPES[variant])
    with ZipFile(BytesIO(pcb2())) as src,ZipFile(BytesIO(data)) as z:
        if z.testzip() or set(z.namelist())!=set(src.namelist()) or len(z.namelist())!=len(src.namelist()):
            raise ValueError("Unexpected archive")
        if src.read("FlyingProbeTesting.json")!=z.read("FlyingProbeTesting.json"):
            raise ValueError("Probe data changed")
        for drill in DRILLS:
            def ops(archive):
                return [line for line in archive.read(drill).splitlines() if not line.startswith(b";")]
            if ops(src)!=ops(z):
                raise ValueError(drill+" changed")
        for name in (*LAYERS,"Gerber_TopSolderMaskLayer.GTS","Gerber_BottomSolderMaskLayer.GBS",
                     "Gerber_TopPasteMaskLayer.GTP","Gerber_BottomPasteMaskLayer.GBP",
                     "Gerber_TopSilkscreenLayer.GTO","Gerber_BottomSilkscreenLayer.GBO"):
            if instructions(src.read(name).decode("ascii"))!=instructions(z.read(name).decode("ascii")):
                raise ValueError(name+" changed outside pours")
        points,error = checked_outline(z,expected)
        edges=geometry(points)[1]
        return dict(variant=variant,sha256=sha256(data).hexdigest(),vertex_error_mm=round(error,7),
                    pad_gap_mm=round(pad_gap(edges,pads),5),probe_drills_and_nonpour_match=True,
                    layers={n:layer_screen(z.read(n).decode("ascii"),edges) for n in LAYERS})


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wide",type=Path)
    parser.add_argument("extra",type=Path)
    args=parser.parse_args()
    print(json.dumps([check(pcb2(),"stock"),check(args.wide.read_bytes(),"wide"),
                      check(args.extra.read_bytes(),"extra")],indent=2))
