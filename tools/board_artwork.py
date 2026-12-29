"""Inspect EasyEDA Pro's metric Gerbers, including openings, legends and pours.

The reader supports only the export profile used by this project. It rejects
unsupported commands. Paths and dimensions are in mm, referenced to (4",4").
Requires shapely >= 2.1. This does not cover FAB CAM edits.
"""
from collections import defaultdict
from functools import lru_cache
import math
import re

import shapely as geo
from shapely import affinity

ORIGIN = 101.6
COORD = re.compile(r"G0([123])X(-?\d+)Y(-?\d+)(?:I(-?\d+)J(-?\d+))?D0([123])\*")
APERTURE = re.compile(r"%ADD(\d+)([A-Za-z0-9]+)(?:,([.0-9X-]+))?\*%")
MACROS = {
    "%AMRect*21,1,$1,$2,0,0,$3*%",
    "%AMRoundRect*1,1,$1,$2,$3*1,1,$1,$4,$5*1,1,$1,0-$2,0-$3*1,1,$1,0-$4,0-$5*20,1,$1,$2,$3,$4,$5,0*20,1,$1,$4,$5,0-$2,0-$3,0*20,1,$1,0-$2,0-$3,0-$4,0-$5,0*20,1,$1,0-$4,0-$5,$2,$3,0*4,1,4,$2,$3,$4,$5,0-$2,0-$3,0-$4,0-$5,$2,$3,0*%",
}


def require(ok, message):
    if not ok:
        raise ValueError(message)


@lru_cache(maxsize=300)
def aperture(kind, dims):
    """Build a centred flash, or return diameter for a circular stroke."""
    if kind == "C":
        diameter, = dims
        require(diameter > 0, "Empty circular aperture")
        return diameter
    if kind in ("R", "Rect"):
        if kind == "Rect":
            width, height, angle = dims
        else:
            width, height = dims
            angle = 0
        box = geo.box(-width / 2, -height / 2, width / 2, height / 2)
        return affinity.rotate(box, angle, origin=(0, 0)) if angle else box
    if kind == "RoundRect":
        diameter, x, y, a, b = dims
        hull = geo.MultiPoint([(x,y), (a,b), (-x,-y), (-a,-b)]).convex_hull
        return hull.buffer(diameter / 2, quad_segs=24)
    if kind == "O":
        width, height = dims
        a, b = max(0, (width-height)/2), max(0, (height-width)/2)
        return geo.LineString([(-a,-b),(a,b)]).buffer(min(width,height)/2, quad_segs=32)
    raise ValueError(f"Unsupported aperture {kind}")


def arc(start, end, delta, cw):
    """G75 arcs, 0.45 µm maximum chord error for these boards."""
    x, y = start
    dx, dy = delta
    a, b = x+dx, y+dy
    radius = math.hypot(dx, dy)
    require(radius > 0 and abs(radius - math.dist((a, b), end)) <= .0015, f"Invalid arc {start, end, delta}")
    first = math.atan2(-dy, -dx)
    last = math.atan2(end[1]-b, end[0]-a)
    direction = -1 if cw else 1
    length = ((last-first) * direction) % math.tau
    if start == end:
        length = math.tau
    count = max(2, math.ceil(length / max(1.e-5, 2*math.acos(1-min(.00045/radius, .002)))))
    step = length*direction/count
    return [(a+radius*math.cos(first+step*i), b+radius*math.sin(first+step*i))
            for i in range(1, count)] + [end]


def regions(points):
    """EasyEDA writes holes as bridged contours. Retain even/odd faces."""
    require(len(points) > 2 and math.dist(points[-1], points[0]) < .001, "Open filled contour")
    poly = geo.Polygon(points)
    if not poly.is_valid:
        poly = geo.make_valid(poly, method="linework")
    return geo.union_all([g for g in geo.get_parts(poly) if geo.get_dimensions(g) == 2])


def read_plots(data):
    """Return a stream of (object group, dark, geometry)."""
    lines = [s.strip() for s in data.decode("ascii").splitlines() if s.strip()]
    require(lines[-1:] == ["M02*"] and {"%FSLAX45Y45*%", "%MOMM*%", "G75*"}.issubset(lines),
            "Expected a complete FS45 metric multi-quadrant plot")
    defs = {}
    macros = {}
    brush = None
    section = ""
    xy = None
    fill = None
    dark = True
    stroke = []
    for i, line in enumerate(lines):
        # Adjacent stroke segments are joined before offsetting for speed.
        if stroke and not (line.startswith(("G01X", "G02X", "G03X")) and line.endswith("D01*")):
            yield section, dark, geo.LineString(stroke).buffer(brush / 2, quad_segs=24)
            stroke = []
        if line in ("%FSLAX45Y45*%", "%MOMM*%", "G75*") or line in MACROS:
            continue
        if line.startswith("G04 "):
            if line.endswith(" Start*"):
                section = line[4:-7]
            elif line.endswith(" End*"):
                section = ""
            continue
        if line.startswith("%AMPolygonMacro1*4,1,") and line.endswith(",0*%"):
            params = line[:-4].split(",")
            vertices = int(params[2])
            coords = list(map(float, params[3:]))
            require(len(coords) == 2*(vertices+1), "Invalid polygon macro")
            macros["PolygonMacro1"] = regions(list(zip(coords[::2],coords[1::2])))
            continue
        match = APERTURE.fullmatch(line)
        if match:
            code, kind, raw = match.groups()
            if raw is None:
                defs[code] = macros[kind]
            else:
                require(kind not in ("Rect", "RoundRect") or any(
                    s.startswith("%AM"+kind+"*") and s in MACROS for s in lines),
                    "Missing or unsupported aperture macro")
                defs[code] = aperture(kind, tuple(map(float, raw.split("X"))))
            continue
        if line in ("%LPD*%", "%LPC*%"):
            dark = line == "%LPD*%"
            continue
        if line.startswith("G54D") and line.endswith("*"):
            brush = defs[line[4:-1]]
            continue
        if line == "G36*":
            require(fill is None, "Nested region")
            fill = []
            continue
        if line == "G37*":
            require(fill, "Empty region")
            yield section, dark, regions(fill)
            fill = None
            continue
        if line == "M02*":
            require(i == len(lines)-1 and fill is None and not stroke, "Truncated plot")
            continue
        match = COORD.fullmatch(line)
        require(match, f"Unsupported Gerber command on line {i+1} {line[:80]}")
        mode, x, y, dx, dy, op = match.groups()
        target = (int(x)/1e5 - ORIGIN, int(y)/1e5 - ORIGIN)
        if op == "3":
            require(brush is not None and fill is None, "Invalid flash")
            if isinstance(brush, float):
                flash = geo.Point(target).buffer(brush/2, quad_segs=32)
            else:
                flash = affinity.translate(brush, *target)
            yield section, dark, flash
        elif op == "2":
            if fill is not None:
                require(not fill, "Multiple contours not supported")
                fill.append(target)
        else:
            require(xy, "Missing plot start")
            vertices = [target] if mode == "1" else arc(xy, target, (int(dx)/1e5,int(dy)/1e5), mode=="2")
            if fill is not None:
                fill.extend(vertices)
            else:
                require(isinstance(brush,float), "Expected circular stroke")
                if not stroke:
                    stroke.append(xy)
                stroke.extend(vertices)
        xy = target


def merge(plots):
    """Union same-polarity objects, then combine exposures in file order."""
    image = geo.Polygon()
    positive = True
    batch = []
    for _, flag, shape in plots:
        if flag != positive:
            group = geo.union_all(batch)
            image = image.union(group) if positive else image.difference(group)
            batch.clear()
            positive = flag
        batch.append(shape)
    group = geo.union_all(batch)
    return image.union(group) if positive else image.difference(group)


def split_plot(data):
    groups = defaultdict(list)
    for plot in read_plots(data):
        groups[plot[0]].append(plot)
    return {k:merge(value) for k,value in groups.items()}
