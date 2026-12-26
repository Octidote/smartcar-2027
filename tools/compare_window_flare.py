"""Check experimental PCB2 notch flares against the archived Gerber. No EDA writes."""
import argparse
import csv
from io import BytesIO
from itertools import product
from math import asin, atan, atan2, cos, dist, hypot, pi, radians, sin, tan
from pathlib import Path
import re
from zipfile import ZipFile

from check_close_optics import clear_window, geometry, head_interface, inside, segment_hits
from build_mechanical_model import CasterJoint, HEAD_STANDOFF_HEIGHT, PCB_THICKNESS, Spec

ROOT = Path(__file__).resolve().parents[1]


def pcb2():
    board = ROOT/"hardware"/"PCB"
    path = next(board.rglob("PCB2.zip"), None)
    if path:
        return path.read_bytes()
    path, = board.rglob("*四板首件核对包.zip")
    with ZipFile(path) as bundle:
        name, = [n for n in bundle.namelist() if n.endswith("/PCB2.zip")]
        return bundle.read(name)


def xy(x,y):
    return int(x)/100000-101.6, int(y)/100000-101.6


def load_archive():
    with ZipFile(BytesIO(pcb2())) as z:
        border = z.read("Gerber_BoardOutlineLayer.GKO").decode("ascii")
        copper = z.read("Gerber_TopLayer.GTL").decode("ascii")
    if not all("%FSLAX45Y45*%" in g and "%MOMM*%" in g for g in (border,copper)):
        raise ValueError("Unsupported Gerber units")
    points = [xy(x,y) for x,y in re.findall(r"G01X(\d+)Y(\d+)D0[12]\*",border)]
    expected = head_interface()["outline"]
    if (len(points) != len(expected)+1 or points[-1] != points[0] or
            max(dist(a,b) for a,b in zip(points,expected)) > .0001):
        raise ValueError("Contour does not match PCB2")
    apertures = {a:tuple(map(float,dim.split("X"))) for a,dim in
                 re.findall(r"%ADD(2[2-7])(?:R|Rect),([\d.X]+)\*%",copper)}
    pads = []
    for a,x,y in re.findall(r"G54D(2[2-7])\*\s*G01X(\d+)Y(\d+)D03\*",copper):
        cx,cy = xy(x,y)
        w,h,*rotation = apertures[a]
        if w != h or w not in (.9,1.5) or not 35 < hypot(cx,cy) < 36:
            raise ValueError("Unexpected pad geometry")
        pads.append([(cx+dx,cy+dy) for dx,dy in
                     (rotate(i*w/2,j*h/2,radians(rotation[0] if rotation else 0))
                      for i,j in ((1,1),(-1,1),(-1,-1),(1,-1)))])
    if len(pads) != 24:
        raise ValueError("Expected three pads per channel")
    return points[:-1],pads


def rotate(x,y,a):
    return x*cos(a)-y*sin(a),x*sin(a)+y*cos(a)


def contour(start,slope):
    # Mirrors the 0.65 mm transition radius in relieve_head_optical_edge.js.
    half,root,blend = .69,36.73,.65
    a,b = atan(.045),atan(slope)
    turn = asin(half/root)
    root_x = root-half*sin(turn)
    if not root_x <= start < 38:
        raise ValueError("Invalid flare origin")
    y0 = half*cos(turn)+(start-root_x)*tan(a)
    angles = [a+(b-a)*i/6 for i in range(7)]
    wall = [(start+blend*(sin(t)-sin(a)),y0+blend*(cos(a)-cos(t))) for t in angles]
    x,y = wall[-1]
    lo,hi = x,38
    for _ in range(40):
        mid = (lo+hi)/2
        if hypot(mid,y+(mid-x)*slope)>38:
            hi = mid
        else:
            lo = mid
    wall.append((lo,y+(lo-x)*slope))
    mouth = atan2(wall[-1][1],lo)
    root_arc = [-pi/2-turn-(pi-2*turn)*i/24 for i in range(25)]
    notch = [(u,-v) for u,v in reversed(wall)]+[(root+half*cos(t),half*sin(t)) for t in root_arc]+wall
    arc = [mouth+(pi/4-2*mouth)*i/24 for i in range(1,24)]
    section = notch+[(38*cos(t),38*sin(t)) for t in arc]
    return [rotate(u,v,k*pi/4) for k in range(8) for u,v in section]


def point_gap(p,a,b):
    x,y = p[0]-a[0],p[1]-a[1]
    dx,dy = b[0]-a[0],b[1]-a[1]
    f = max(0,min(1,(x*dx+y*dy)/(dx*dx+dy*dy)))
    return hypot(x-f*dx,y-f*dy)


def pour_screen(edges):
    # Lower bound on problems, not a DRC. Inspect vertices of filled regions
    # only, with no interpolation between endpoints or around circular arcs.
    counts = []
    with ZipFile(BytesIO(pcb2())) as z:
        for layer in ("Gerber_BottomLayer.GBL","Gerber_InnerLayer1.G1"):
            data = z.read(layer).decode("ascii")
            if "%FSLAX45Y45*%" not in data or "%MOMM*%" not in data:
                raise ValueError("Unexpected region units")
            points = {xy(x,y) for region in re.findall(r"G36\*(.*?)G37\*",data,re.S)
                      for x,y in re.findall(r"X(\d+)Y(\d+)",region)}
            near = [(x,y) for x,y in points if hypot(x,y) >= 35.7]
            if not near:
                raise ValueError("Expected copper pours around the notches")
            outside = sum(not inside(x,y,edges) for x,y in near)
            nearest = min(point_gap((x,y),(a,b),(c,d)) for x,y in near for a,b,c,d in edges
                          if abs(x-a)<3 and abs(y-b)<3)
            counts.extend((outside,round(nearest,5)))
    return counts


def pad_gap(edges,pads):
    gap = 38
    for pad in pads:
        for a,b in zip(pad,pad[1:]+pad[:1]):
            for x,y,u,v in edges:
                if min(x,u)>max(a[0],b[0])+gap or max(x,u)<min(a[0],b[0])-gap:
                    continue
                if min(y,v)>max(a[1],b[1])+gap or max(y,v)<min(a[1],b[1])-gap:
                    continue
                if segment_hits(*a,b[0]-a[0],b[1]-a[1],[(x,y,u,v)]):
                    return 0
                c,d = (x,y),(u,v)
                gap = min(gap,point_gap(a,c,d),point_gap(b,c,d),point_gap(c,a,b),point_gap(d,a,b))
    return gap


def pair_sector(board, distance, diameter, source, steps=90):
    """Test D1 and D2 over their shared 45 degree sector, nominal board on axis."""
    windows,edges = board
    spec = Spec(diameter=diameter)
    lamp_z = source-spec.outside-CasterJoint(spec.outside,spec.head_roller_pitch,0).top-HEAD_STANDOFF_HEIGHT-PCB_THICKNESS
    nominal = robust = 0
    offsets = list(product((-.15,0,.15),(-.28,0,.28),(-.15,0,.15)))
    for j in range(steps+1):
        bearing = (pi/4)*j/steps
        lamp = (distance*cos(bearing),distance*sin(bearing),lamp_z)
        if not all(clear_window(w,lamp,edges,local)==2 for w,local in windows[:2]):
            continue
        nominal += 1
        # Reuse segments within 4 mm of the nominal window only for rays
        # that stay within this bound even after shifting the origin.
        def visible(w,local,dr,dt,dz):
            x,y,z,u,v = w
            shifted = (x+dr*u-dt*v, y+dr*v+dt*u, z+dz, u, v)
            span = hypot(lamp[0]-shifted[0],lamp[1]-shifted[1])*(shifted[2]+PCB_THICKNESS)/(shifted[2]-lamp_z)
            subset = local if span+hypot(dr,dt) < 4 else edges
            return clear_window(shifted,lamp,edges,subset)==2
        if all(visible(w,local,*offset) for w,local in windows[:2] for offset in offsets):
            robust += 1
    return nominal,robust


def compare():
    old,pads = load_archive()
    rows = []
    for start,slope in ((36.95,.6),(36.95,.73),(36.95,.95),(36.95,1.35),(36.85,1.5),(36.80,1.6),(36.75,2.0)):
        shape = contour(start,slope)
        if slope == .6 and max(min(dist(p,q) for q in shape) for p in old) > .0001:
            raise ValueError("Original notch model does not match archived outline")
        board = geometry(shape)
        gap = pad_gap(board[1],pads)
        out_b, gap_b, out_g, gap_g = pour_screen(board[1])
        if not all(inside(x,y,board[1]) for pad in pads for x,y in pad):
            raise ValueError("Pad outside board")
        for w,local in board[0]:
            x,y,_,u,v = w
            for dr,dt in product((-.15,0,.15),(-.28,0,.28)):
                if inside(x+dr*u-dt*v,y+dr*v+dt*u,board[1]):
                    raise ValueError("Window begins over substrate")
        for diameter,source,d in product((240,250),(0,15),(75,100,150,200,250,300,350,400)):
            nominal, robust = pair_sector(board,d,diameter,source)
            rows.append(dict(start_mm=start,slope=slope,mouth_mm=round(-2*shape[0][1],4),gap_mm=round(gap,5),
                             gbl_outside=out_b,gbl_sample_gap_mm=gap_b,g1_outside=out_g,g1_sample_gap_mm=gap_g,
                             shell_mm=diameter,source_mm=source,distance_mm=d,points=91,nominal=nominal,
                             tolerance_grid=robust))
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output path")
    rows = compare()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open("x",encoding="ascii",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(len(rows),"geometric comparisons, no changes to production files")
