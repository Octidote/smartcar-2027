"""Inspect the original reserve or a local QR trial. JLC service QR is checked separately."""

import argparse
from collections import Counter
import csv
from datetime import date
import difflib
from hashlib import sha256
import io
from itertools import combinations
import json
import math
from pathlib import Path
import re
from urllib.parse import urlsplit
from zipfile import BadZipFile, ZipFile

from check_pcb_qr_size import url_version
from export_first_article_bom import DETAIL_COLUMNS, assembly_rows, load_documents
from verify_bringup_bundle import MANIFEST, load_manifest


BOARDS = {
    "PCB1": ("df6d071872b34b46", (92.975, 104.058), (93.642, 97.100), 0),
    "PCB2": ("2c80224f17b3390c", (90.370, 128.747), (101.953, 122.622), 0),
    "PCB3": ("e9be92e510ca103f", (133.500, 108.600), (82.600, 83.933), 0),
    "PCB4": ("a0a1eb862ee8e4f8", (78.600, 106.100), (113.600, 92.954), 90),
}
COPPER = "Gerber_TopLayer.GTL"
MASK = "Gerber_TopSolderMaskLayer.GTS"
SILK = "Gerber_TopSilkscreenLayer.GTO"
OUTLINE = "Gerber_BoardOutlineLayer.GKO"
THROUGH = "Drill_PTH_Through.DRL"
VIAS = "Drill_PTH_Through_Via.DRL"
MOUNTS = "Drill_NPTH_Through.DRL"
READ_ME = "PCB下单必读.txt"
GERBER_MEMBERS = {
    COPPER, MASK, SILK, OUTLINE, THROUGH, VIAS, MOUNTS, READ_ME, "FlyingProbeTesting.json",
    "Gerber_BottomLayer.GBL", "Gerber_BottomSilkscreenLayer.GBO", "Gerber_BottomSolderMaskLayer.GBS",
    "Gerber_TopPasteMaskLayer.GTP", "Gerber_BottomPasteMaskLayer.GBP", "Gerber_DocumentLayer.GDL",
    "Gerber_InnerLayer1.G1", "Gerber_InnerLayer2.G2", "Gerber_DrillDrawingLayer.GDD",
}
# Approved envelope, date reserve and non-plated mounting holes of the current export.
BOARD_MECHANICS = {
    "PCB1": ((62, 39), (11, 2.4), 0.0, ()),
    "PCB2": ((75.96032, 75.96032), (12, 2.6), 3.0,
             ((79.6, 88.6), (79.6, 114.6), (123.6, 88.6), (123.6, 114.6))),
    "PCB3": ((63.5, 40), (12, 2.6), 3.2, ((91.6, 86.1), (111.6, 86.1))),
    "PCB4": ((46, 29), (2.0, 7.4), 2.2, ((87.6, 105.6), (115.6, 105.6))),
}
ASSEMBLY_BOM = "hardware/BOM/四板按位号装配.csv"
LAYOUT_BASELINE = "hardware/PCB/制板源布局基线.json"
BOARD_LAYOUT = ("CANVAS", "LAYER", "LAYER_PHYS", "COMPONENT", "POLY", "VIA", "PAD", "PAD_NET",
                "POUR", "POURED", "PRIMITIVE", "REGION", "FILL", "STRING")
FOOTPRINT_LAYOUT = ("PAD", "POLY", "PRIMITIVE", "REGION", "FILL", "STRING")
COORD = r"X(-?\d+)Y(-?\d+)"
# Coordinate commands for the verified PCB4 date cutout, independent of the digits.
PCB4_DATE_EXCLUSION_SHA256 = "d3aab4dbeae7031f8c3a0726972b407ca02eeb6c05d557da8c1e93c8e1715693"
TRIAL_DATE = "20981231"
TRIAL_URLS = {
    "https://example.org/design/pcb1/trial", "https://ex.org/f/pcb2",
    "https://example.org/design/pcb3/trial", "https://e.io/4",
}
# EasyEDA Pro's default 49 mil date font, measured from native exports.
# For each digit, store the points per pen stroke and the first point's
# X offset in hundredths of a mil from the glyph's left edge.
DATE_DIGITS = {
    "0": ((17,), 80), "1": ((4,), 0), "2": ((14,), 13), "3": ((15,), 27),
    "4": ((3, 2), 134), "5": ((17,), 161), "6": ((23,), 161),
    "7": ((2, 2), 188), "8": ((29,), 67), "9": ((23,), 174),
}


def read_plan(path, test_export, boards=BOARDS):
    def unique_keys(pairs):
        obj = dict(pairs)
        if len(obj) != len(pairs):
            raise ValueError("Production JSON repeats an object key")
        return obj

    plan = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=unique_keys)
    if not isinstance(plan, dict) or set(plan) != set(boards):
        raise ValueError(f"JSON must name exactly these boards: {', '.join(boards)}")
    entries = {}
    for board in boards:
        try:
            item = plan[board]
            if not isinstance(item, dict) or item.keys() != {"date", "url", "gerber"}:
                raise ValueError("Each board needs date, url and gerber")
            day, url, gerber = item["date"], item["url"], item["gerber"]
            if not re.fullmatch(r"20\d{6}", day):
                raise ValueError("Date must be YYYYMMDD")
            date.fromisoformat(f"{day[:4]}-{day[4:6]}-{day[6:]}")
            if not isinstance(url, str):
                raise ValueError("Expected a manufacturing URL")
            url_version(url, "M")
            if not test_export and (day == TRIAL_DATE or url in TRIAL_URLS or
                    urlsplit(url).hostname in {"example.com", "example.org", "example.net", "localhost"}):
                raise ValueError("Test date or example URL found; use actual order information")
            if not isinstance(gerber, str) or not gerber.strip():
                raise ValueError("Gerber ZIP path is empty")
            actual_path = (path.parent / gerber).resolve(strict=True)
            if actual_path.suffix.lower() != ".zip" or not actual_path.is_file():
                raise ValueError("Expected a Gerber ZIP file")
            digest = sha256(actual_path.read_bytes()).hexdigest()
            if any(digest == entry[3] for entry in entries.values()):
                raise ValueError("Gerber ZIP content repeats another board's export")
            entries[board] = (day, url, actual_path, digest)
        except (AttributeError, OSError, TypeError, ValueError) as error:
            raise ValueError(f"{board}: {error}") from error
    return entries


def read_gerbers(data):
    with ZipFile(io.BytesIO(data)) as archive:
        members = archive.namelist()
        unexpected = sorted(set(members) - GERBER_MEMBERS)
        if unexpected:
            raise ValueError(f"Unexpected file in native Gerber ZIP: {', '.join(unexpected)}")
        if len(members) != len(set(members)):
            raise ValueError("Repeated file name in native Gerber ZIP")
        names = [name for name in members if name != READ_ME]
        if len(names) != len(set(names)) or not {COPPER, MASK, SILK, "FlyingProbeTesting.json"} <= set(names):
            raise ValueError("Expected native Gerbers, drill files and flying-probe data")
        return {name: archive.read(name) for name in names}


def read_outline(data):
    lines = canonical(data)
    formats = [line for line in lines if line.startswith("%") and line != "%LPD*%"]
    if formats != ["%FSLAX45Y45*%", "%MOMM*%"] or lines[-1:] != ["M02*"]:
        raise ValueError("Unexpected metric board outline format")
    commands = [line for line in lines[:-1] if not line.startswith(("G04 ", "%", "AP ")) and line != "G75*"]
    vertices = []
    for index, line in enumerate(commands):
        operation = "D02" if index == 0 else "D01"
        point = re.fullmatch(rf"G01{COORD}{operation}\*", line)
        if not point:
            raise ValueError("Expected one linear board outline")
        vertices.append(tuple(int(value) / 1e5 for value in point.groups()))
    if len(vertices) < 4 or vertices[0] != vertices[-1] or len(set(vertices[:-1])) != len(vertices) - 1:
        raise ValueError("Expected one closed board outline without repeated vertices")
    return list(zip(vertices, vertices[1:]))


def read_round_drills(data, plated):
    lines = data.decode("ascii").splitlines()
    kind = ";TYPE=PLATED" if plated else ";TYPE=NON_PLATED"
    commands = [line for line in lines if line and not line.startswith(";")]
    if lines[:1] != [kind] or commands[:2] != ["M48", "METRIC,LZ,0000.00000"] or "%" not in commands:
        raise ValueError("Unexpected metric drill format or plating")
    split = commands.index("%")
    if commands[split + 1:split + 3] != ["G05", "G90"] or commands[-1:] != ["M30"]:
        raise ValueError("Expected absolute drill coordinates")
    tools = {}
    for line in commands[2:split]:
        definition = re.fullmatch(r"(T\d+)C(\d+\.\d+)", line)
        if not definition or definition[1] in tools or float(definition[2]) <= 0:
            raise ValueError("Invalid or repeated drill tool definition")
        tools[definition[1]] = float(definition[2])
    diameter, holes = None, {}
    for line in commands[split + 3:-1]:
        if line in tools:
            diameter = tools[line]
            continue
        point = re.fullmatch(r"X(-?\d+(?:\.\d+)?)Y(-?\d+(?:\.\d+)?)", line)
        if not point or diameter is None:
            raise ValueError("Expected a round hole with a declared tool")
        center = tuple(map(float, point.groups()))
        if center in holes:
            raise ValueError("Repeated hole center within a drill file")
        holes[center] = diameter
    if not holes:
        raise ValueError("Drill file contains no holes")
    return holes


def inside_outline(point, outline):
    x, y = point
    return sum((ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay)
               for (ax, ay), (bx, by) in outline) % 2 == 1


def point_to_segment(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    x, y = point[0] - start[0], point[1] - start[1]
    t = min(1.0, max(0.0, (x * dx + y * dy) / (dx * dx + dy * dy)))
    return math.hypot(x - t * dx, y - t * dy)


def inspect_hole_spacing(holes, outline):
    edge_min = math.inf
    for point, diameter in holes.items():
        clearance = min(point_to_segment(point, *segment) for segment in outline) - diameter / 2
        if not inside_outline(point, outline) or clearance <= 0:
            raise ValueError(f"Hole at {point} touches or crosses the outline")
        edge_min = min(edge_min, clearance)
    spacing, first, second = min(
        (math.dist(a, b) - (da + db) / 2, a, b)
        for (a, da), (b, db) in combinations(holes.items(), 2)
    )
    if spacing <= 0:
        raise ValueError(f"Drilled holes at {first} and {second} touch or overlap")
    return {"min_hole_to_outline_mm": round(edge_min, 3),
            "min_hole_to_hole_mm": round(spacing, 3), "closest_pair_centers_mm": [first, second]}


def mark_clearance(center, size, outline, holes):
    x, y = center
    rx, ry = size[0] / 2, size[1] / 2
    left, right, bottom, top = x - rx, x + rx, y - ry, y + ry
    corners = ((left, bottom), (right, bottom), (right, top), (left, top))
    sides = tuple(zip(corners, corners[1:] + corners[:1]))

    def rect_distance(px, py):
        return math.hypot(max(0.0, abs(px - x) - rx), max(0.0, abs(py - y) - ry))

    # Clip each outline segment to the rectangle before measuring separation.
    for start, end in outline:
        first, last = 0.0, 1.0
        for a, b, low, high in zip(start, end, (left, bottom), (right, top), strict=True):
            if a == b:
                if not low <= a <= high:
                    break
                continue
            enter, leave = sorted(((low - a) / (b - a), (high - a) / (b - a)))
            first, last = max(first, enter), min(last, leave)
        else:
            if first <= last:
                raise ValueError("Reserved marking intersects the board edge")
    if not inside_outline(center, outline):
        raise ValueError("Reserved marking is outside the board outline")
    edge = min(min(point_to_segment(corner, *segment) for corner in corners for segment in outline),
               min(rect_distance(*start) for start, _ in outline))
    drill = min(rect_distance(*point) - diameter / 2 for point, diameter in holes.items())
    if edge < 0.35 or drill < 0.35:
        raise ValueError(f"Reserved marking is within 0.35 mm of a board edge or drill (edge {edge:.3f}, drill {drill:.3f})")
    return {"size_mm": size, "nearest_outline_mm": round(edge, 3), "nearest_drill_mm": round(drill, 3)}


def inspect_flying_probe(board, data, assembly_bom, plated, vias):
    def table(document, name, columns):
        section = document[name]
        fields = section["fields"]
        rows = section["rows"]
        if (len(fields) != len(set(fields)) or not set(columns) <= set(fields) or not rows or
                any(len(row) != len(fields) for row in rows)):
            raise ValueError(f"Unexpected flying-probe {name} table")
        indices = [fields.index(key) for key in columns]
        return [tuple(row[index] for index in indices) for row in rows]

    document = json.loads(data)
    if document["lengthUnit"] != "mil":
        raise ValueError("Flying-probe data must use mil coordinates")
    expected = {row["位号"]: {"顶面": "T", "背面": "B"}[row["板面"]]
                for row in assembly_bom.values() if row["板号"] == board}
    if not expected:
        raise ValueError("Assembly BOM has no positions for this board")
    assembly_positions = len(expected)
    if board == "PCB1":
        expected["TPJLC"] = "T"
    components = table(document, "components", ("COMPONENT_NAME", "LAYER"))
    if len(components) != len(expected) or dict(components) != expected:
        raise ValueError("Flying-probe component positions or sides differ from the assembly BOM")

    pins = table(document, "pins", ("PIN_NAME", "PIN_X", "PIN_Y", "LAYER", "PIN_TYPE", "NET_NAME", "HOLE_SIZE"))
    covered, hole_by_pad, pad_by_hole = set(), {}, {}
    through_components = plated.keys() - vias.keys()
    for name, x, y, layer, kind, net, hole_size in pins:
        ref, _, pad = name.rpartition("_")
        if not pad or ref not in expected or layer != expected[ref] or not isinstance(net, str) or not net.strip():
            raise ValueError(f"Flying-probe pad {name} needs a known component, correct side and net")
        if (not all(math.isfinite(value) for value in (x, y, hole_size)) or kind not in {"DIP", "SMD", "TP"} or
                (hole_size <= 0 if kind == "DIP" else hole_size != 0)):
            raise ValueError(f"Invalid flying-probe pad type or dimensions for {name}")
        covered.add(ref)
        if kind == "DIP":
            point = (x * 0.0254, y * 0.0254)
            matches = [hole for hole in through_components if math.dist(point, hole) <= 0.001 and
                       abs(hole_size * 0.0254 - plated[hole]) <= 0.001]
            if len(matches) != 1:
                raise ValueError(f"Flying-probe pad {name} has no unique matching plated component drill")
            hole = matches[0]
            if hole_by_pad.setdefault(name, hole) != hole or pad_by_hole.setdefault(hole, name) != name:
                raise ValueError(f"Conflicting flying-probe pad name or drill assignment for {name}")
    if covered != expected.keys() or pad_by_hole.keys() != through_components:
        raise ValueError("Flying-probe records do not cover every BOM position and plated component drill")
    return {"assembly_positions": assembly_positions, "pad_records": len(pins),
            "matched_plated_component_holes": len(pad_by_hole)}


def inspect_baseline_board(board, files, assembly_bom):
    copper = {COPPER, "Gerber_BottomLayer.GBL"}
    if board != "PCB4":
        copper.update(("Gerber_InnerLayer1.G1", "Gerber_InnerLayer2.G2"))
    required = copper | {MASK, SILK, OUTLINE, "Gerber_BottomSolderMaskLayer.GBS", "Gerber_TopPasteMaskLayer.GTP"}
    for name in sorted(required):
        layer = files.get(name, b"").splitlines()
        if not {b"%FSLAX45Y45*%", b"%MOMM*%", b"M02*"}.issubset(layer):
            raise ValueError(f"Missing or invalid metric layer: {name}")
    if {name for name in files if re.search(r"\.(?:GTL|GBL|G\d+)$", name)} != copper:
        raise ValueError("Unexpected copper layer list")
    dimensions, date_size, mount_diameter, mount_centers = BOARD_MECHANICS[board]
    drill_files = {THROUGH, VIAS} | ({MOUNTS} if mount_centers else set())
    if {name for name in files if name.startswith("Drill_")} != drill_files:
        raise ValueError("Unexpected drill file list")
    drills = {name: read_round_drills(files[name], name != MOUNTS) for name in sorted(drill_files)}
    plated, vias, mounts = drills[THROUGH], drills[VIAS], drills.get(MOUNTS, {})
    if not vias.items() <= plated.items() or mounts.keys() & plated.keys():
        raise ValueError("Via copy differs from the plated drill file or overlaps a non-plated hole")
    if (len(mounts) != len(mount_centers) or
            any(math.dist(actual, expected) > 0.001 or abs(mounts[actual] - mount_diameter) > 0.001
                for actual, expected in zip(sorted(mounts), mount_centers, strict=True))):
        raise ValueError("Mounting hole count, center or diameter differs from the approved design")
    outline = read_outline(files[OUTLINE])
    width, height = (max(axis) - min(axis) for axis in zip(*(start for start, _ in outline), strict=True))
    if max(abs(actual - expected) for actual, expected in zip((width, height), dimensions, strict=True)) > 0.001:
        raise ValueError("Outline dimensions differ from the approved design")
    holes = plated | mounts
    _, qr, date_center, _ = BOARDS[board]
    return {"envelope_mm": [round(width, 3), round(height, 3)], "copper_layers": len(copper),
            "plated_holes_including_vias": len(plated), "via_subset": len(vias),
            "flying_probe": inspect_flying_probe(board, files["FlyingProbeTesting.json"], assembly_bom, plated, vias),
            "non_plated_mount_holes": [{"center_mm": point, "diameter_mm": value} for point, value in mounts.items()],
            "drill_spacing": inspect_hole_spacing(holes, outline),
            "qr_reservation": mark_clearance(qr, (10, 10), outline, holes),
            "date_reservation": mark_clearance(date_center, date_size, outline, holes)}


def read_assembly_bom(baseline):
    with io.StringIO(baseline.decode("utf-8-sig"), newline="") as stream:
        rows = csv.reader(stream)
        if tuple(next(rows, [])) != DETAIL_COLUMNS:
            raise ValueError("Unexpected baseline assembly BOM columns")
        expected = {}
        for row in rows:
            if len(row) != len(DETAIL_COLUMNS) or row[0] not in BOARDS or tuple(row[:2]) in expected:
                raise ValueError("Invalid or repeated position in the baseline assembly BOM")
            expected[tuple(row[:2])] = dict(zip(DETAIL_COLUMNS, row, strict=True))
    return expected


def verify_assembly(assembly_bom, documents):
    expected = {key: tuple(row[column] for column in DETAIL_COLUMNS) for key, row in assembly_bom.items()}
    actual = {row[:2]: row for row in assembly_rows(documents)}
    if expected != actual:
        differences = [f"{board} {ref}" for board, ref in sorted(expected.keys() | actual.keys())
                       if expected.get((board, ref)) != actual.get((board, ref))]
        raise ValueError(f"Assembly part, side or footprint differs from baseline: {', '.join(differences)}")
    return dict(Counter(board for board, _ in actual))


def layout_digests(documents, uuid, marked_date=None):
    def digest(value):
        return sha256(json.dumps(value, sort_keys=True, ensure_ascii=False,
                                 separators=(",", ":"), allow_nan=False).encode()).hexdigest()

    board = documents["PCB", uuid]
    result = {}
    for kind in BOARD_LAYOUT:
        records = []
        for (record, identifier), body in board.items():
            if record != kind:
                continue
            if kind == "STRING" and body["layerId"] in (1, 5) and body["text"] == marked_date:
                continue
            # Visibility, selection and editing locks do not change the manufactured board.
            geometry = {name: value for name, value in body.items()
                        if name not in ("locked", "show", "activeColor", "inactiveColor",
                                        "activateTransparency", "inactiveTransparency")}
            records.append((identifier, geometry))
        result[kind] = digest(sorted(records))
    identities = {body["value"] for (record, _), body in board.items()
                  if record == "ATTR" and body["key"] == "Footprint"}
    footprints = {}
    for identity in identities:
        records = documents["FOOTPRINT", identity]
        footprints[identity] = sorted((record, identifier, body) for (record, identifier), body in records.items()
                                      if record in FOOTPRINT_LAYOUT)
    result["footprints"] = digest(footprints)
    return result


def pour_geometry_digest(records):
    """Ignore only the generated sub-fill IDs, retaining parents and exact geometry in order."""
    regions = []
    for (kind, parent), row in records.items():
        if kind != "POURED":
            continue
        keep = {**row, "pourFill": [{k: v for k, v in fill.items() if k != "id"}
                                    for fill in row["pourFill"]]}
        regions.append((parent, keep))
    return sha256(json.dumps(sorted(regions), sort_keys=True, ensure_ascii=False,
                             separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def verify_layout(baseline, documents, board, uuid, marked_date):
    expected = dict(baseline["unmarked"][board])
    if board == "PCB4" and marked_date is not None:
        # The approved date footprint cuts a small window in the top pour.
        date_cutout = baseline["pcb4_date_cutout"]
        expected.update(POURED=date_cutout["POURED"], REGION=date_cutout["REGION"])
    actual = layout_digests(documents, uuid, marked_date)
    if board == "PCB4" and marked_date is not None:
        # EasyEDA assigns a fresh ID each time the date exclusion is placed.
        # Validate its full geometry, layer and rule, then compare the poured result.
        regions = [body for (kind, _), body in documents["PCB", uuid].items() if kind == "REGION"]
        if len(regions) != 1 or regions[0] != {
            "partitionId": "", "groupId": 0, "layerId": 1, "width": 0.2,
            "prohibitType": ["COPPER"], "locked": True, "name": "PROHIBIT", "regionType": "PROHIBIT",
            "path": [[4433.07, 3513.94, "L", 4433.07, 3805.28, 4511.81, 3805.28,
                      4511.81, 3513.94, 4433.07, 3513.94]],
        }:
            raise ValueError("PCB4 date exclusion shape, layer or rule changed")
        actual["REGION"] = expected["REGION"]
        # Some editor builds regenerate all fill IDs on a fresh repour.
        # A trusted geometry digest must match before accepting fresh IDs.
        if "pour_geometry_sha256" in date_cutout:
            if pour_geometry_digest(documents["PCB", uuid]) != date_cutout["pour_geometry_sha256"]:
                raise ValueError("PCB4 date exclusion pour geometry changed")
            actual["POURED"] = expected["POURED"]
    differences = [kind for kind in actual if actual[kind] != expected.get(kind)]
    if differences:
        raise ValueError(f"Portable project layout differs from baseline: {', '.join(differences)}")


def canonical(data):
    apertures = {}
    lines = []
    for line in data.decode("ascii").splitlines():
        if not line or line.startswith(("G04 EasyEDA Pro", ";EasyEDA Pro Client")):
            continue
        if definition := re.fullmatch(r"%ADD(\d+)(.*)\*%", line):
            apertures[definition[1]] = definition[2]
            continue
        if selection := re.fullmatch(r"(?:G54)?D(\d+)\*", line):
            line = "AP " + apertures[selection[1]]
        lines.append(line)
    return lines


def section(lines, kind):
    start = lines.index(f"G04 {kind} Start*")
    end = lines.index(f"G04 {kind} End*", start)
    if lines.count(f"G04 {kind} Start*") != 1 or lines.count(f"G04 {kind} End*") != 1:
        raise ValueError(f"Expected one {kind} section")
    return start, end


def verify_source(records, expected_date, center, angle):
    strings = [body for (kind, _), body in records.items() if kind == "STRING"]
    for expected in ("温州大学", "硅基彼岸", expected_date):
        pair = []
        for layer in (1, 5):
            marks = [row for row in strings if row["layerId"] == layer and row["text"] == expected]
            if len(marks) != 1:
                raise ValueError(f"Expected one {expected} text on each of top copper and mask opening")
            pair.append({key: marks[0][key] for key in
                         ("x", "y", "angle", "fontFamily", "fontSize", "strokeWidth", "mirror", "reverse")})
        if pair[0] != pair[1] or pair[0]["mirror"] or pair[0]["reverse"]:
            raise ValueError(f"Copper and mask text do not agree for {expected}")
        if expected == expected_date:
            mark = pair[0]
            if (max(abs(mark[key] * 0.0254 - mm) for key, mm in zip(("x", "y"), center, strict=True)) > 0.003
                    or (mark["angle"], mark["fontSize"], mark["strokeWidth"]) != (angle, 49, 6)):
                raise ValueError("Source date placement or stroke differs from the approved layout")
    if any(row["layerId"] in (1, 5) and re.fullmatch(r"20\d{6}", row["text"])
           and row["text"] != expected_date for row in strings):
        raise ValueError("Source contains another date on top copper or mask")


def date_geometry(before, after, center, angle, allow_exclusion):
    base = canonical(before)
    final = canonical(after)
    start, end = section(base, "Text")
    new_start, new_end = section(final, "Text")
    if final[new_start + 1:new_start + end - start] != base[start + 1:end]:
        raise ValueError("Original text geometry changed")
    added = final[new_start + end - start:new_end]
    # An immediately preceding stroke using the same aperture (e.g. the year)
    # lets EasyEDA omit the redundant aperture selection before the date.
    if added and not added[0].startswith("AP ") and added[0].endswith("D02*"):
        prior = next((line for line in reversed(base[start + 1:end]) if line.startswith("AP ")), None)
        if prior == "AP C,0.1524" and base[end - 1].endswith("D01*"):
            added = [prior, *added]
    if added[:1] != ["AP C,0.1524"] or len(added) < 10:
        raise ValueError("Expected visible date strokes on the specified aperture")
    span_x, span_y = (1.0, 3.7) if angle else (3.7, 1.2)

    def inside(statement, bounds):
        xy = re.search(COORD, statement)
        return xy and all(abs(int(value) / 1e5 - mid) <= span
                          for value, mid, span in zip(xy.groups(), center, bounds, strict=True))

    if any(not re.fullmatch(r"G01" + COORD + r"D0[12]\*", line) or
           not inside(line, (span_x, span_y)) for line in added[1:]):
        raise ValueError("Date strokes extend beyond the allotted area")
    stripped = final[:new_start + end - start] + final[new_end:]
    if stripped != base:
        if not allow_exclusion:
            raise ValueError("Unexpected geometry outside the date text")
        # This board has a local top-copper pour cutout. Compare without
        # the date first and permit only insertions forming its two contours.
        region_start, region_end = section(base, "Copper")
        inserts = []
        for tag, a, b, c, d in difflib.SequenceMatcher(None, base, stripped, autojunk=False).get_opcodes():
            if tag == "equal":
                continue
            if tag != "insert" or not region_start < a <= region_end or b != a:
                raise ValueError("PCB4 top copper changed outside its date pour")
            inserts.append(stripped[c:d])
        contour_hash = sha256("\n".join(line for block in inserts for line in block).encode("ascii")).hexdigest()
        if contour_hash != PCB4_DATE_EXCLUSION_SHA256:
            raise ValueError("PCB4 top copper is missing the expected date exclusion")
    elif allow_exclusion:
        raise ValueError("PCB4 top copper is missing the date exclusion")
    return added


def verify_date_digits(commands, expected_date, angle):
    strokes = []
    for line in commands[1:]:
        x, y = map(int, re.search(COORD, line).groups())
        if line.endswith("D02*"):
            strokes.append([])
        if not strokes:
            raise ValueError("Date drawing must start with a pen move")
        strokes[-1].append((y, -x) if angle else (x, y))
    glyphs = []
    previous_right = None
    for stroke in strokes:
        left = min(x for x, _ in stroke)
        right = max(x for x, _ in stroke)
        if previous_right is None or left - previous_right > 28000:  # 0.28 mm inter-digit gap
            glyphs.append([])
            previous_right = right
        glyphs[-1].append(stroke)
        previous_right = max(previous_right, right)
    if len(glyphs) != len(expected_date):
        raise ValueError("Gerber date does not contain eight separate digits")
    for index, (glyph, digit) in enumerate(zip(glyphs, expected_date, strict=True), 1):
        stroke_lengths, first_x = DATE_DIGITS[digit]
        left = min(x for stroke in glyph for x, _ in stroke)
        height = max(y for stroke in glyph for _, y in stroke) - min(y for stroke in glyph for _, y in stroke)
        # The 0.01 mil rounding of relative offsets can differ by one grid unit.
        if (tuple(map(len, glyph)) != stroke_lengths or abs(height - 71628) > 254 or
                abs((glyph[0][0][0] - left) / 254 - first_x) > 1):
            raise ValueError(f"Gerber date digit {index} does not match the expected production date")


def verify_qr(before, after, center, expected_url):
    base, final = canonical(before), canonical(after)
    start, end = section(final, "Image")
    if final[:start] + final[end + 1:] != base:
        raise ValueError("Other top-silk geometry changed")
    source = after.decode("ascii")
    if "%FSLAX45Y45*%" not in source or "%MOMM*%" not in source:
        raise ValueError("Unexpected Gerber coordinate format")
    size = 25 + 4 * url_version(expected_url, "M")[0]
    grid = [[False] * size for _ in range(size)]
    cell = 10 / size
    x0, y0 = center[0] - 5, center[1] - 5
    blocks = re.findall(r"G36\*(.*?)G37\*", "".join(final[start + 1:end]))
    if not blocks or "".join(f"G36*{block}G37*" for block in blocks) != "".join(final[start + 1:end]):
        raise ValueError("Unexpected commands in the silk QR image")
    for block in blocks:
        if not re.fullmatch(r"G01" + COORD + r"D02\*(?:G01" + COORD + r"D01\*){4}", block):
            raise ValueError("QR polygons must contain one move and four straight sides")
        points = re.findall(COORD, block)
        coords = [(round((int(x) / 1e5 - x0) / cell), round((int(y) / 1e5 - y0) / cell)) for x, y in points]
        if (len(coords) != 5 or coords[0] != coords[4] or
                any(max(abs(int(x) / 1e5 - (x0 + c * cell)), abs(int(y) / 1e5 - (y0 + r * cell))) > 0.001
                    for (x, y), (c, r) in zip(points, coords, strict=True))):
            raise ValueError("QR polygon vertices must follow the expected module grid")
        left, right = min(c for c, _ in coords), max(c for c, _ in coords)
        bottom, top = min(r for _, r in coords), max(r for _, r in coords)
        if (not 0 <= left < right <= size or not 0 <= bottom < top <= size or top - bottom != 1 or
                set(coords[:4]) != {(left, bottom), (left, top), (right, bottom), (right, top)} or
                any(c1 != c2 and r1 != r2 for (c1, r1), (c2, r2) in zip(coords, coords[1:]))):
            raise ValueError("QR fill must be a horizontal run of module rectangles")
        row = grid[size - top]
        if any(row[left:right]):
            raise ValueError("QR polygons overlap")
        row[left:right] = [True] * (right - left)
    if any(not light for r, row in enumerate(grid) for c, light in enumerate(row)
           if min(r, c, size - 1 - r, size - 1 - c) < 4):
        raise ValueError("QR quiet zone has missing light modules")
    import zxingcpp

    scale = 8
    pixels = bytearray()
    for row in grid:
        scanline = bytes(255 if light else 0 for light in row for _ in range(scale))
        pixels.extend(scanline * scale)
    image = memoryview(pixels).cast("B", shape=[size * scale, size * scale])
    code = zxingcpp.read_barcode(image, formats=zxingcpp.BarcodeFormat.QRCode)
    if code is None or code.bytes != expected_url.encode("ascii"):
        raise ValueError("QR decoded from the Gerber does not match the expected URL")


def baseline_payloads(path, names):
    with ZipFile(path) as bundle:
        counts = Counter(bundle.namelist())
        checksums = load_manifest(bundle.read(MANIFEST))
        payloads = {}
        for name in (MANIFEST, *names):
            if counts[name] != 1:
                raise ValueError(f"Missing or repeated baseline payload: {name}")
            if name == MANIFEST:
                continue
            data = bundle.read(name)
            if checksums.get(name) != sha256(data).hexdigest():
                raise ValueError(f"Baseline payload does not match its checksum: {name}")
            payloads[name] = data
    return payloads


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline-bundle", type=Path, required=True, help="Unmarked first-bringup bundle")
    parser.add_argument("--baseline-only", action="store_true", help="Inspect baseline geometry, assembly positions and flying-probe data")
    parser.add_argument("--source", type=Path, help="Portable .epro2 from the marked project")
    parser.add_argument("--inputs", type=Path, help="JSON with date, url and gerber for each selected PCB")
    parser.add_argument("--board", action="append", choices=BOARDS,
                        help="Check the named production export. Repeat to select multiple boards. Defaults to all four.")
    parser.add_argument("--test-export", action="store_true", help="Allow the team's test date and example websites")
    args = parser.parse_args()
    boards = args.board or tuple(BOARDS)
    if len(set(boards)) != len(boards):
        parser.error("Each PCB may be selected only once")
    if args.baseline_only and (args.source or args.inputs or args.test_export):
        parser.error("--baseline-only cannot be combined with --source, --inputs or --test-export")
    if not args.baseline_only and (args.source is None or args.inputs is None):
        parser.error("Production export verification requires --source and --inputs")
    gerbers = {board: f"hardware/PCB/Gerber核对/{board}.zip" for board in boards}
    if args.baseline_only:
        try:
            baseline = baseline_payloads(args.baseline_bundle, (ASSEMBLY_BOM, *gerbers.values()))
            assembly_bom = read_assembly_bom(baseline[ASSEMBLY_BOM])
            report = {}
            for board, name in gerbers.items():
                try:
                    report[board] = inspect_baseline_board(board, read_gerbers(baseline[name]), assembly_bom)
                except (BadZipFile, KeyError, TypeError, ValueError) as error:
                    raise ValueError(f"{board}: {error}") from error
        except (BadZipFile, KeyError, OSError, TypeError, ValueError) as error:
            parser.error(str(error))
        print(json.dumps({"mode": "baseline_only", "boards": report}, indent=2))
        return
    try:
        plan = read_plan(args.inputs, args.test_export, boards)
        docs = load_documents(args.source, board_records=BOARD_LAYOUT, footprint_records=FOOTPRINT_LAYOUT)
        result = {}
        baseline = baseline_payloads(args.baseline_bundle, (ASSEMBLY_BOM, LAYOUT_BASELINE, *gerbers.values()))
        assembly_bom = read_assembly_bom(baseline[ASSEMBLY_BOM])
        position_counts = verify_assembly(assembly_bom, docs)
        layouts = json.loads(baseline[LAYOUT_BASELINE])
        for board in boards:
            uuid, qr, center, angle = BOARDS[board]
            try:
                day, url, actual_path, digest = plan[board]
                actual_bytes = actual_path.read_bytes()
                if sha256(actual_bytes).hexdigest() != digest:
                    raise ValueError("Gerber ZIP changed during verification")
                base = read_gerbers(baseline[gerbers[board]])
                baseline_checks = inspect_baseline_board(board, base, assembly_bom)
                final = read_gerbers(actual_bytes)
                verify_source(docs["PCB", uuid], day, center, angle)
                verify_layout(layouts, docs, board, uuid, day)
                if base.keys() != final.keys():
                    raise ValueError("Manufacturing layer or drill list differs from baseline")
                for name in base.keys() - {COPPER, MASK, SILK}:
                    if base[name] != final[name] and (name == "FlyingProbeTesting.json" or
                            canonical(base[name]) != canonical(final[name])):
                        raise ValueError(f"Unexpected change in {name}")
                copper_date = date_geometry(base[COPPER], final[COPPER], center, angle, board == "PCB4")
                if copper_date != date_geometry(base[MASK], final[MASK], center, angle, False):
                    raise ValueError("Date geometry differs between copper and mask")
                verify_date_digits(copper_date, day, angle)
                verify_qr(base[SILK], final[SILK], qr, url)
                result[board] = {"source_date": day, "qr_matches_input": True, "source_layout_matches_baseline": True,
                                 "assembly_positions_match_baseline": position_counts[board],
                                 "gerber_date_matches_source": True,
                                 "flying_probe": baseline_checks["flying_probe"],
                                 "gerber_sha256": digest}
            except (BadZipFile, KeyError, OSError, TypeError, ValueError) as error:
                raise ValueError(f"{board}: {error}") from error
    except ImportError as error:
        parser.error(f"Install zxing-cpp in the Python environment: {error}")
    except (BadZipFile, KeyError, OSError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps({"mode": "test_export" if args.test_export else "local_qr_only",
                      "competition_cleared": False, "boards": result}, indent=2))


if __name__ == "__main__":
    main()
