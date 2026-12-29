"""Static, no-motion, point-light sensitivity experiment on three actual PCB2 outlines.

All synthetic ARM windows share exactly the same source geometry, scan times and
noise across outlines. The board masks alone change. No real capture is included.
"""
import argparse
import csv
from dataclasses import dataclass
from hashlib import sha256
from io import BytesIO, StringIO
from itertools import product
import json
from math import cos, sin, radians, hypot, pi, remainder, sqrt
import random
from zipfile import ZipFile

from build_pcb2_bench import ORIGINAL, OUT, ROOT, require
from build_pcb2_sight import make_model
from check_close_optics import adjacent, clear_window, inside
from verify_pcb_manufacturing import read_outline

TRIAL = OUT.parent / "光窗对照试样"
SAVED = ROOT / "test/pcb2-side-arm.csv"
DISTANCES = (200, 240, 250, 260, 275, 300, 350, 400, 600, 1000)
OFFSETS = (0, 2.5, 5, 11.25, 22.5)
# A shifted starting channel and mirrored orientation exercise D8/D1 wrap.
ANGLES = ((0, 1), (1, -1), (3, 1), (5, -1), (7, 1))
SHELL_RADIUS = 120.
SOURCE_HEIGHT = 15.
PEAK = 32.
MARGIN = 5.
FITS = tuple(product((0., -.15, .15), (0., -.28, .28), (0., -.15, .15)))


@dataclass(frozen=True)
class Window:
    pos: tuple
    edges: tuple


def outlines():
    """Require the exact manufacturing copy and review-only variants, no wildcard paths."""
    hashes = json.loads((TRIAL / "checks.json").read_bytes())
    require(hashes["bundle_stock_sha256"] == ORIGINAL, "Stock artwork changed")
    for key in ("stock", "wide", "extra"):
        path = OUT / "PCB2.zip" if key == "stock" else TRIAL / (key+"-review.zip")
        data = path.read_bytes()
        expected = ORIGINAL if key == "stock" else hashes[path.name]
        require(sha256(data).hexdigest() == expected, "Changed outline "+key)
        with ZipFile(BytesIO(data)) as archive:
            poly = read_outline(archive.read("Gerber_BoardOutlineLayer.GKO"))
        require(len(poly) == 512, "Outline length")
        yield key, tuple(tuple(v-101.6 for p in edge for v in p) for edge in poly)


def windows(model, polygon, offset):
    dr, dt, dz = offset
    for _, x, y, az, z in model["windows"]:
        nx, ny = cos(radians(az)), sin(radians(az))
        x, y, z = x+dr*nx-dt*ny, y+dr*ny+dt*nx, z+dz
        require(z > 0 and not inside(x,y,polygon), "Window origin inside board")
        edges = tuple((a,b,c,d) for a,b,c,d in polygon if
                      min(a,c) <= x+4 and max(a,c) >= x-4 and min(b,d) <= y+4 and max(b,d) >= y-4)
        yield Window((x,y,z,nx,ny), edges)


def trace(emitters, polygon, board_z, distance, angle):
    """Evaluate rays from all eight shifted lens centres to one fixed light point."""
    source = (distance*cos(radians(angle)), distance*sin(radians(angle)), SOURCE_HEIGHT-board_z)
    visible = reserved = no_edge = 0
    gains = []
    for i, lens in enumerate(emitters):
        x,y,z,nx,ny = lens.pos
        dx,dy,dz = source[0]-x, source[1]-y, source[2]-z
        zn = z+board_z-SHELL_RADIUS
        den = dx*dx + dy*dy + dz*dz
        t = max(0., min(1., -(x*dx+y*dy+zn*dz)/den))
        gap = hypot(x+t*dx, y+t*dy, zn+t*dz)-SHELL_RADIUS
        status = clear_window(lens.pos, source, polygon, lens.edges)
        if status and gap > 1e-8:
            no_edge |= 1 << i
        if status == 2 and gap > 1e-8:
            visible |= 1 << i
            if gap > MARGIN+1e-8:
                reserved |= 1 << i
        # A synthetic lobe, not Vishay calibration and not a range equation.
        gains.append(PEAK*max(0., (nx*dx+ny*dy)/sqrt(den))**1.3)
    return visible, reserved, no_edge, gains


def exposures(model, polygon):
    board_z = model["presets"]["240"]-model["windows"][0][4]
    layouts = [tuple(windows(model, polygon, offset)) for offset in FITS]
    for distance, offset, (base, sign) in product(DISTANCES, OFFSETS, ANGLES):
        angle = (45*base + sign*offset) % 360
        shots = [trace(layout, polygon, board_z, distance, angle) for layout in layouts]
        nominal, reserved, no_edge, gains = shots[0]
        # Union and intersection refer to sampled positions, not probabilities.
        # Each detector can move independently. An exhaustive bound is not implied.
        common, union = 255, 0
        for visible, _, _, _ in shots:
            common &= visible
            union |= visible
        require(common & ~nominal == 0 and nominal & ~union == 0 and
                nominal & ~no_edge == 0 and reserved & ~nominal == 0, "Visibility subsets")
        yield dict(distance_mm=distance, offset_deg=offset, angle_deg=angle,
                   nominal=nominal, reserve5=reserved, no_edge=no_edge,
                   common27=common, union27=union), gains


def samples(mask, gains, index):
    rng = random.Random(3241500+index)
    phase = (index % len(ANGLES))*.72
    for j in range(600):
        k = j % 75
        trigger = (80*j + 2*min(k,75-k))/12e6
        for c in range(8):
            t = trigger+c*620e-9
            tone = sin(2*pi*40000*t+phase)
            background = 6*sin(2*pi*10000*t+.5) + rng.uniform(-.6,.6)
            yield round(2048+background+(gains[c]*tone if mask & (1 << c) else 0))


def execute(batch):
    """Exercise one compiled 250-window acquisition, also used for the yaw comparison."""
    from check_swc_arm import Stream, blocks, DEFAULT, STEM, inspect_binary
    from check_swc_capture import inspect
    compiled = inspect_binary()
    require(compiled == json.loads((DEFAULT / (STEM+".json")).read_bytes()), "Stale SWC1 image")
    require(len(batch) == 250, "One full SWC1 batch is required")
    bench = Stream(DEFAULT / (STEM+".elf"))
    for i, (mask,gains,seed) in enumerate(batch):
        bench.push(blocks(list(samples(mask,gains,seed))))
    summary, rows = inspect(bench.finish())
    require(not summary["clipped"] and summary["windows"] == 250, "SWC1 capture error")
    print("SWC1", compiled["image_sha256"])
    return summary,rows


def render():
    model = make_model()
    result = []
    for variant, polygon in outlines():
        batch = list(exposures(model, polygon))
        summary, rows = execute([(shot["nominal"], gains, i) for i,(shot,gains) in enumerate(batch)])
        for i,((shot,_), row) in enumerate(zip(batch, rows, strict=True)):
            seen = bool(row["detected"])
            angle = row["bearing_deg"]
            err = abs(remainder(angle-shot["angle_deg"],360)) if seen else None
            require(not seen or adjacent(shot["nominal"]), "Unexpected singleton detection")
            result.append(dict(synthetic=1, outline=variant, window=i+1, **shot,
                               adjacent=int(adjacent(shot["nominal"])), detected=int(seen),
                               bearing_deg=round(angle,5) if seen else "",
                               error_deg=round(err,5) if seen else "",
                               interference=row["interference"], peak_counts=round(row["peak_counts"],5)))
        print(variant, summary["hits"], "of 250 synthetic detections",
              sum(adjacent(m["nominal"]) for m,_ in batch), "nominal pairs")
    # No state or metadata from the previous image may affect an identical ADC input.
    for three in zip(result[:250], result[250:500], result[500:], strict=True):
        for a in three:
            for b in three:
                for key in ("distance_mm", "angle_deg", "no_edge"):
                    require(a[key] == b[key], "Mismatched source")
                if a["nominal"] == b["nominal"]:
                    for key in ("detected","bearing_deg","error_deg","interference","peak_counts"):
                        require(a[key] == b[key], "Unequal response to identical input")
    output = StringIO()
    writer = csv.DictWriter(output, fieldnames=list(result[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(result)
    return output.getvalue()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="Write the synthetic reference table")
    args = parser.parse_args()
    table = render()
    if args.write:
        SAVED.write_text(table, encoding="ascii", newline="\n")
    else:
        require(SAVED.read_text(encoding="ascii") == table, "Different synthetic results")
    print("Synthetic point-light experiment only. No motion or hardware test.")
