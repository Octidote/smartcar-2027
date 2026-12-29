"""Review-only paste alternatives for C boards. Never edits fabrication data or produces a board ZIP."""
from __future__ import annotations

import argparse
from collections import Counter
import csv
from hashlib import sha256
from io import StringIO
import json
import math
from pathlib import Path
import re

import shapely as geo
from shapely import affinity

from board_artwork import ORIGIN, read_plots, merge, split_plot, require
from interlock_boards import C_FOLDER, variants

REVIEW = C_FOLDER / "钢网复核"
HIDDEN = {"PCB2": {"C301", "C302", "C303", "C304", "C305", "L301", "Q301",
                   "R301", "R302", "R303", "U301", "R206"},
          "PCB3": {"C412", "C417"}}
RESISTORS = {"PCB1": 22, "PCB2": 44, "PCB3": 17, "PCB4": 12}
SCALES = (.10, .12, .15)
# Fixed local drawing of a paired resistor opening. +x always points to the other pad.
HALF_X, HALF_Y = .403, .431
CORNER = .05
DEPTH, MOUTH = .347, .330
TITLE = "G04 C REVIEW ONLY - direct 3V3 bench - no copper, outline or production approval*"
TOKEN = re.compile(r"^G36\*\n(?:G01X-?\d+Y-?\d+D0[12]\*\n)+G37\*\n|^G01X-?\d+Y-?\d+D03\*\n", re.M)
COLUMNS = ["板号", "面", "位号", "引脚", "处理", "铜面积", "原开口", "原窗外面积", "原铜覆盖",
           "现开口", "现窗外面积", "现铜覆盖", "到阻焊窗边", "到邻接开窗", "最近过孔孔边",
           "面积比0.10", "面积比0.12", "面积比0.15"]


def digest(data):
    return sha256(data).hexdigest()


def selection():
    with (C_FOLDER/"联锁版四板按位号.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    excluded, resistor = {}, Counter()
    for row in rows:
        board, ref = row["板号"], row["位号"]
        if row["阶段"] in ("按需空焊", "PCB2电池供电") or ref=="R206":
            if ref.startswith("J"):
                continue
            excluded.setdefault(board, set()).add(ref)
        if ref.startswith("R"):
            require(row["封装"] == "R0603", "Only R0603 apertures have been reviewed")
            resistor[board] += 1
    require(len(rows) == 272 and excluded == HIDDEN and dict(resistor)==RESISTORS, "C BOM mismatch")


def resistor(pad, other):
    """Symmetric notched aperture with corners clipped. Do not infer a footprint from designator alone."""
    x, y = pad.pos
    u, v = other.pos[0]-x, other.pos[1]-y
    angle = math.atan2(v, u)
    a = round(angle * 4 / math.pi) * math.pi/4
    require(abs(a-angle)<.00003 and abs(math.hypot(u,v)-1.50673)<.0015 and
            pad.ref == other.ref and pad.ref.startswith("R"), f"Resistor axis {pad.key}")
    along, across, chamfer = HALF_X, HALF_Y, CORNER
    inner, tip = along-DEPTH, MOUTH/2
    shape = geo.Polygon([
        (-along+chamfer, -across), (along-chamfer, -across), (along, -across+chamfer),
        (along, -tip), (inner, -tip), (inner, tip), (along, tip), (along, across-chamfer),
        (along-chamfer, across), (-along+chamfer, across), (-along, across-chamfer),
        (-along, -across+chamfer)])
    candidate = affinity.translate(affinity.rotate(shape, a, origin=(0,0), use_radians=True), x, y)
    require(pad.shape.covers(candidate) and abs(pad.shape.area-.6968)<.00002, f"Unexpected land {pad.key}")
    return candidate


def capacitor(pad, other):
    """Keep a symmetric inner relief on the C0805 parts with narrow mask margin."""
    x, y = pad.pos
    angle = math.atan2(other.pos[1]-y, other.pos[0]-x)
    a = round(angle * 4 / math.pi) * math.pi/4
    require(abs(a-angle)<.00003 and abs(math.dist(pad.pos,other.pos)-2)<.001 and
            pad.ref==other.ref and pad.ref.startswith("C"), f"Capacitor axis {pad.key}")
    # Local outer edge -0.704 and inner edge +0.547. Nominal gap 0.906 mm.
    shape = geo.Polygon([(-.654,-.674),(.497,-.674),(.547,-.624),(.547,-.225),
                         (.109,-.225),(.109,.225),(.547,.225),(.547,.624),(.497,.674),
                         (-.654,.674),(-.704,.624),(-.704,-.624)])
    candidate = affinity.translate(affinity.rotate(shape, a, origin=(0,0), use_radians=True), x, y)
    require(pad.shape.covers(candidate) and abs(pad.shape.area-1.9035)<.00004,
            f"Unexpected capacitor {pad.key}")
    return candidate


def as_region(shape):
    require(shape.geom_type == "Polygon" and shape.is_valid and not shape.interiors, "Simple region required")
    commands = ["G36*"]
    for i, (x, y) in enumerate(shape.exterior.coords):
        commands.append(f"G01X{round((x+ORIGIN)*1e5)}Y{round((y+ORIGIN)*1e5)}D0{1 if i else 2}*")
    return "\n".join([*commands, "G37*", ""])


def rewrite(raw, changes):
    """Preserve every declaration, macro and unrelated graphic command verbatim."""
    source = raw.decode("ascii")
    items = list(TOKEN.finditer(source))
    plots = list(read_plots(raw))
    require(len(items) == len(plots) and all(flag for _,flag,_ in plots), "Gerber draw operation mismatch")
    result = [TITLE+"\n"]
    end = 0
    for index, m in enumerate(items):
        result.append(source[end:m.start()])
        if index in changes:
            shape = changes[index]
            if shape is not None:
                require(m.group(0).startswith("G36*") and plots[index][0]=="PolygonModel", "Not a region")
                result.append(as_region(shape))
        else:
            result.append(m.group(0))
        end = m.end()
    require(all(0<=i<len(items) for i in changes), "Unknown edit")
    result.append(source[end:])
    return "".join(result).encode("ascii")


def independent(raw, expected):
    """Check parsed primitives against a second library, before any matching by position."""
    from gerbonara import GerberFile
    from gerbonara.utils import MM
    parsed = GerberFile.from_string(raw.decode("ascii"))
    require(len(parsed.objects)==len(expected), "Independent Gerber object count")
    for obj, ref in zip(parsed.objects, expected, strict=True):
        p, = obj.to_primitives(MM)
        require(p.polarity_dark, "Unexpected clear aperture")
        kind = type(p).__name__
        if kind == "Line":
            shape = geo.LineString([(p.x1,p.y1),(p.x2,p.y2)]).buffer(p.width/2, quad_segs=32)
        elif kind == "Rectangle":
            # Gerbonara 1.6.3 Rectangle.to_arc_poly uses two diagonal corners as a
            # box, collapsing 45/135-degree rectangles. Use its primitive, not that box.
            shape = geo.box(p.x-p.w/2, p.y-p.h/2, p.x+p.w/2, p.y+p.h/2)
            shape = affinity.rotate(shape, p.rotation, origin=(p.x,p.y), use_radians=True)
        else:
            require(kind == "ArcPoly" and not any(p.arc_centers), "Unexpected macro or arc")
            shape = geo.Polygon(p.outline)
        actual = affinity.translate(shape, -ORIGIN, -ORIGIN)
        require(actual.is_valid and ref.symmetric_difference(actual).area < 1e-8,
                "Independent Gerber shape mismatch")


def opened(raw, strict):
    items = list(read_plots(raw))
    require(all(flag and shape.is_valid and shape.area > .001 for _, flag, shape in items),
            "Invalid aperture")
    shapes = [t[2] for t in items]
    require(len(geo.get_parts(merge(items))) == len(items), "Touching or overlapping apertures")
    if strict:
        independent(raw, shapes)
    return shapes


def owner_index(pads, shapes, exact):
    tree = geo.STRtree(shapes)
    owned, owners = {}, set()
    for key, p in pads.items():
        indexes = tree.query(p.shape, predicate="intersects")
        require(len(indexes)==1 and int(indexes[0]) not in owners, f"Missing or shared aperture {key}")
        owned[key] = i = int(indexes[0])
        owners.add(i)
    if exact:
        require(len(owners)==len(shapes), "Unassigned aperture")
    return owned


def minimum(values):
    return round(min(values),6) if values else None


def ratio(shape, thickness):
    return shape.area/(shape.length*thickness)


def neighbor_gap(shape, masks, owner, tree):
    found = tree.query(shape, predicate="dwithin", distance=2)
    near = [shape.distance(masks[j]) for j in found if int(j)!=owner]
    if near:
        return min(near)
    return min(shape.distance(g) for j,g in enumerate(masks) if j!=owner)


def layer(board, side, strict=False):
    face, code = ("Top", "T") if side == 1 else ("Bottom", "B")
    raw = board.files[f"Gerber_{face}PasteMaskLayer.G{code}P"]
    mask = split_plot(board.files[f"Gerber_{face}SolderMaskLayer.G{code}S"])
    masks = list(geo.get_parts(geo.union_all(list(mask.values()))))
    mtree = geo.STRtree(masks)
    saved = opened(raw, strict)
    pads = {p.key:p for p in board.pads.values() if p.layer==side and not p.bore and p.ref!="TPJLC"}
    owner = owner_index(pads, saved, True)
    windows = owner_index(pads, masks, False)
    edits, desired, omitted = {}, {}, {}
    overhang, narrow = set(), set()
    for key, p in pads.items():
        old = saved[owner[key]]
        if old.difference(masks[windows[key]]).area > .001:
            overhang.add(key)
        if p.ref in HIDDEN.get(board.name, set()):
            omitted[key] = p.ref
            edits[owner[key]] = None
        elif p.ref.startswith("C") and old.distance(masks[windows[key]].boundary)<.05:
            narrow.add(key)
            partner = p.ref+("_2" if key.endswith("_1") else "_1")
            desired[key] = edits[owner[key]] = capacitor(p, pads[partner])
        elif p.ref.startswith("R"):
            partner = p.ref+("_2" if key.endswith("_1") else "_1")
            desired[key] = edits[owner[key]] = resistor(p, pads[partner])
        else:
            desired[key] = old
    require(overhang == {k for k,p in pads.items() if p.ref.startswith("R")}, "Review new paste exception")
    clean = rewrite(raw, edits)
    emitted = opened(clean, strict) if desired else []
    require(bool(desired) or not list(read_plots(clean)), "Empty back side should have no prints")
    keys = owner_index({k:pads[k] for k in desired}, emitted, True) if desired else {}
    outputs = {key:emitted[idx] for key,idx in keys.items()}
    # Test point and header masks remain in the neighbor list even though they have no paste.
    bores = geo.union_all([geo.Point(v.pos).buffer(v.bore/2,quad_segs=32) for v in board.vias.values()])
    output_rows, lost, errors, edge_gaps, adj, via = [], [], [], [], [], []
    values, coverage, resistor_fill, inner_gap, equal, cap_gap = [], [], [], [], [], []
    for key, p in sorted(pads.items()):
        old, sm = saved[owner[key]], masks[windows[key]]
        oldfill = old.intersection(p.shape).area/p.shape.area
        over = old.difference(sm).area
        lost.append(over)
        row = [board.name, "正" if side==1 else "背", p.ref, key.split("_")[-1],
               "留空" if key in omitted else "电阻" if key in overhang else "电容" if key in narrow else "保持",
               p.shape.area, old.area, over, oldfill]
        if key in omitted:
            require(all(not p.shape.intersects(t) for t in emitted), f"Paste remains on {key}")
            row += [""]*9
        else:
            out = outputs[key]
            require(out.symmetric_difference(desired[key]).area <
                    (3e-5 if key in overhang or key in narrow else 1e-12), f"Paste mismatch {key}")
            fill = out.intersection(p.shape).area/p.shape.area
            excess = out.difference(sm).area
            own = out.distance(sm.boundary)
            foreign = neighbor_gap(out, masks, windows[key], mtree)
            hole = out.distance(bores)
            require(sm.covers(out) and own>.05 and foreign>.1 and hole>.05 and
                    board.outline.covers(out) and fill>.7 and excess<1e-9, f"Review gap at {board.name}/{key}")
            if key in overhang or key in narrow:
                require(p.shape.buffer(.00002).covers(out), f"Escaped part pad {key}")
                require(abs(fill-oldfill)<.0015, f"Changed copper coverage {key}")
                if key in overhang:
                    resistor_fill.append(fill)
                if key.endswith("_1"):
                    other = outputs[p.ref+"_2"]
                    gap = out.distance(other)
                    ok = .60<=gap<=.80 if key in overhang else .90<=gap<=.92
                    require(ok and abs(out.area-other.area)<.00003, f"Unbalanced {key}")
                    (inner_gap if key in overhang else cap_gap).append(gap)
                    equal.append(abs(out.area-other.area))
            values.append((key,out))
            errors.append(excess)
            edge_gaps.append(own)
            adj.append(foreign)
            via.append(hole)
            coverage.append(fill)
            row.extend([out.area, excess, fill, own, foreign, hole, *(ratio(out,t) for t in SCALES)])
        output_rows.append([round(v,6) if isinstance(v,float) else v for v in row])
    ratio_results = {}
    for t in SCALES:
        scores = sorted((ratio(ap,t),k) for k,ap in values)
        ratio_results[f"{t:.2f}"] = {
            "minimum": [round(scores[0][0],5),scores[0][1]] if scores else None,
            "below_0.66": [k for ar,k in scores if ar<.66]}
    # In-plane offsets in arbitrary direction, assuming no paste spreading or tilt.
    gap_tests = {}
    for shift in (.03,.05,.075,.10,.15):
        gap_tests[f"{shift:.3f}"] = {
            "outside_own_possible": sum(d<shift for d in edge_gaps),
            "touch_other_possible": sum(d<=shift for d in adj),
            "touch_via_bore_possible": sum(d<=shift+.00005 for d in via)}
    report = dict(original_apertures=len(saved), retained_apertures=len(emitted), removed=len(omitted),
                  removed_components=sorted(set(omitted.values())), original_beyond=len(overhang),
                  adjusted=len(overhang-omitted.keys()), cap_adjusted=len(narrow),
                  original_outside_mm2=round(sum(lost),6),
                  outside_mm2=round(sum(errors),8), min_mask_edge_mm=minimum(edge_gaps),
                  min_adjacent_window_mm=minimum(adj), min_via_mm=minimum(via),
                  minimum_coverage=minimum(coverage), minimum_resistor_coverage=minimum(resistor_fill),
                  minimum_inner_mm=minimum(inner_gap), minimum_cap_inner_mm=minimum(cap_gap),
                  max_pair_difference_mm2=round(max(equal),7) if equal else None,
                  thickness_mm=ratio_results, shift_mm=gap_tests,
                  original_sha256=digest(raw), review_sha256=digest(clean) if desired else None)
    return report, output_rows, clean if desired else None


def build(strict=False):
    selection()
    report = dict(revision="C", use="Review only. 3V3 direct bench with RF pull-up, no battery or R206.",
                  released=False, handed_to_manufacturer=False, boards={})
    rows = []
    for _,_,board in variants():
        for side, name in ((1,"Top"), (2,"Bottom")):
            if side==2 and board.name!="PCB2":
                require(not any("BottomPaste" in key for key in board.files), "Check new bottom layer")
                continue
            key = board.name+"-"+name
            stats, part_rows, candidate = layer(board, side, strict)
            report["boards"][key] = stats
            rows.extend(part_rows)
            if candidate:
                yield REVIEW/(key+"-review.GTP"), candidate
    totals = {key:sum(v[key] for v in report["boards"].values()) for key in
              ("original_apertures","original_beyond","retained_apertures","removed","adjusted","cap_adjusted","outside_mm2")}
    require(totals["original_apertures"]==len(rows)==756 and totals["original_beyond"]==190 and
            totals["adjusted"]==182 and totals["cap_adjusted"]==24 and totals["outside_mm2"]==0, "Unexpected source or correction count")
    report["totals"] = totals
    data = StringIO(newline="")
    writer = csv.writer(data, lineterminator="\n")
    writer.writerow(COLUMNS)
    writer.writerows(rows)
    yield REVIEW/"逐孔复核.csv", data.getvalue().encode("utf-8-sig")
    yield REVIEW/"钢网检查.json", (json.dumps(report,indent=2,ensure_ascii=False)+"\n").encode()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--write", action="store_true", help="recreate review artifacts only")
    cli.add_argument("--independent", action="store_true", help="also parse with Gerbonara 1.6.3")
    args = cli.parse_args()
    artifacts = list(build(args.independent))
    if args.write:
        REVIEW.mkdir(exist_ok=True)
    for path, data in artifacts:
        require(path.parent==REVIEW and not path.is_symlink(), "Review path only")
        if args.write:
            path.write_bytes(data)
        else:
            require(path.read_bytes()==data, f"Changed review file {path.name}")
    print(json.loads(artifacts[-1][1])["totals"],"independent",args.independent)


if __name__=="__main__":
    main()
