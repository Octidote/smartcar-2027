"""Screen for two adjacent front-facing PCB2 windows using the actual routed outline."""
import argparse
import csv
from math import cos, sin, radians, hypot
from pathlib import Path

from build_mechanical_model import CasterJoint, HEAD_STANDOFF_HEIGHT, PCB_THICKNESS, Spec, head_interface


def segment_hits(x, y, dx, dy, edges):
    # The window centre starts in the open notch. For a subsegment outside
    # the board also test its entry point separately (see clear_window).
    for ax,ay,bx,by in edges:
        u,v = bx-ax,by-ay
        if dx == dy == 0:
            if (abs((ax-x)*v-(ay-y)*u) <= 1e-12 and min(ax,bx) <= x <= max(ax,bx)
                    and min(ay,by) <= y <= max(ay,by)):
                return True
            continue
        det = dx*v-dy*u
        cross = (ax-x)*dy-(ay-y)*dx
        if abs(det) <= 1e-12:
            if (abs(cross) <= 1e-12 and max(min(x,x+dx),min(ax,bx)) <= min(max(x,x+dx),max(ax,bx))
                    and max(min(y,y+dy),min(ay,by)) <= min(max(y,y+dy),max(ay,by))):
                return True
            continue
        t = ((ax-x)*v-(ay-y)*u)/det
        s = cross/det
        if -1e-10 <= t <= 1+1e-10 and -1e-10 <= s <= 1+1e-10:
            return True
    return False


def inside(x, y, edges):
    return sum((ay > y) != (by > y) and x < ax+(y-ay)*(bx-ax)/(by-ay)
               for ax,ay,bx,by in edges) % 2 == 1


def clear_window(window, source, outline, local):
    x,y,z,nx,ny = window
    dx,dy,dz = source[0]-x,source[1]-y,source[2]-z
    if dx*nx+dy*ny <= 0:
        return 0
    if dz >= 0 or source[2] >= 0:
        raise ValueError("Expected a light below the PCB")
    entry = -z/dz
    leave = min(1.0, -(z+PCB_THICKNESS)/dz)
    # Start at the centre of the window, known outside the polygon. If the
    # projected ray reaches no edge before the underside, it is clear.
    if hypot(dx,dy)*leave > 4:
        local = outline
    if not segment_hits(x,y,dx*leave,dy*leave,local):
        return 2
    tx,ty = x+dx*entry,y+dy*entry
    if inside(tx,ty,outline) or segment_hits(tx,ty,dx*(leave-entry),dy*(leave-entry),local):
        return 1
    return 2


def geometry(points=None):
    board = head_interface()
    if points is None:
        points = board["outline"]
    outline = [(*a,*b) for a,b in zip(points,points[1:]+points[:1])]
    windows = []
    for ref,x,y,az,z in board["windows"]:
        if inside(x,y,outline) or z <= 0:
            raise ValueError(f"Invalid window {ref}")
        local = [(ax,ay,bx,by) for ax,ay,bx,by in outline
                 if min(ax,bx) <= x+4 and max(ax,bx) >= x-4 and min(ay,by) <= y+4 and max(ay,by) >= y-4]
        windows.append(((x,y,z,cos(radians(az)),sin(radians(az))),local))
    if [row[0] for row in board["windows"]] != [f"D{k}" for k in range(1,9)]:
        raise ValueError("Expected D1..D8 in circumferential order")
    return windows,outline


def adjacent(mask):
    return bool(mask & ((mask << 1) | (mask >> 7)))


def screen(windows, outline, diameter, rise, pitch, distance, source_mm=15, steps=1440):
    spec = Spec(diameter=diameter)
    board_z = CasterJoint(spec.outside, spec.head_roller_pitch, 0).top+HEAD_STANDOFF_HEIGHT+PCB_THICKNESS+rise
    c,s = cos(radians(pitch)),sin(radians(pitch))
    lamp_z = source_mm-spec.outside
    front = clear = 0
    checks = {}
    for i in range(steps):
        angle = 360*i/steps
        x,y = distance*cos(radians(angle)),distance*sin(radians(angle))
        # Inverse rotation into the tilted board frame about the shell centre.
        source = (x*c+lamp_z*s,y,lamp_z*c-x*s-board_z)
        visible = open_mask = 0
        for ch,(window,local) in enumerate(windows):
            status = clear_window(window,source,outline,local)
            if status:
                visible |= 1<<ch
            if status == 2:
                open_mask |= 1<<ch
        front += adjacent(visible)
        clear += adjacent(open_mask)
        if angle in (0,22.5,90,180,270):
            checks[f"clear_mask_{angle:g}"] = f"{open_mask:02X}"
    return dict(shell_mm=diameter,rise_mm=rise,pitch_deg=pitch,source_mm=source_mm,distance_mm=distance,
                directions=steps,front_pairs=front,clear_pairs=clear,clear_percent=round(100*clear/steps,3),**checks)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Select a new output path")
    board = geometry()
    rows = [screen(*board,d,r,p,x) for d in (240,250) for r in (0,4) for p in (0,5,-5,10,-10)
            for x in (35,40,42,44,45,48,50,52,53,55,60,65,75,100,150,200,250)]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="ascii", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(len(rows), "conditions; geometric screen only, no shell transmission or signal threshold")


if __name__ == "__main__":
    main()
