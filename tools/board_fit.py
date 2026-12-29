"""Check the assembly revision, including real plots. Run from a clean copy.

Usage: python tools/board_fit.py [--write] [--trial PATH_TO_DATED_EXPORTS]
The trial directory is disposable and must not be sent for production.
"""
import argparse
import itertools
import json
import math
from pathlib import Path
from zipfile import BadZipFile

import shapely as geo

from board_artwork import ORIGIN, merge, read_plots, require, split_plot
from board_connectivity import connectivity, polygons
from board_geometry import FOLDER, MIL, assembly_data, pcb, review, source_pair, xy


REPORT = FOLDER / "四板装配检查.json"
# Independent pin order from the wire plans. "NC" means an individual floating
# pin. Two inputs marked "G" can be separate signal-return terminals.
CONNECTORS = {
    "PCB1": {
        "J1": ("BAT+ G", "VBAT_IN GND"),
        "J101": ("G REQ HB ARM GO FLT OK G REF EN",
                 "GND RUN_REQ CTRL_HEARTBEAT ARMED_Q START_PERMIT FAULT_N SAFE_LOOP_OK GND P3V3_IMU DRIVE_EN"),
        "J102": ("SRC OK", "STOP_LOOP_SUPPLY SAFE_LOOP_OK"),
        "J103": ("SRC ARM", "ARM_SWITCH_SUPPLY ARM_RAW"),
        "J104": ("G EL ER FLT", "GND DRIVE_EN_L DRIVE_EN_R FAULT_N"),
        "J105": ("G GO", "GND START_PERMIT"),
    },
    "PCB2": {
        "J1": ("3V3 G A0 A1 A2 A3 A4 A5 A6 A7", "V3V3_A GND ADC0 ADC1 ADC2 ADC3 ADC4 ADC5 ADC6 ADC7"),
        "J201": ("3V3 G", "V3V3_D GND"),
        "J202": ("REF IO G CK RST G TX RX ISP G", "V3V3_D SWDIO GND SWCLK HEAD_RST_N GND UART_TX UART_RX HEAD_ISP_N GND"),
        "J203": ("3V3 G SCK MO MI CS IRQ IO G NC", "V3V3_RF GND RF_SCK RF_MOSI RF_MISO RF_CS_N RF_IRQ RF_GPIO GND NC"),
        "J301": ("1S+ G", "HEAD_BAT_RAW GND"),
    },
    "PCB3": {
        "J401": ("G BAT+", "PGND DRV_PACK"),
        "J402": ("G PL DL PR DR PG NC NC NC G", "PGND PWM_L DIR_L PWM_R DIR_R DRV_PWR_GOOD NC NC NC PGND"),
        "J403": ("G EL ER FLT", "PGND PERMIT_L PERMIT_R FAULT_N"),
        "J404": ("L1 L2", "MOTOR1_L MOTOR2_L"),
        "J405": ("R1 R2", "MOTOR1_R MOTOR2_R"),
        "J406": ("G IL IR G", "PGND ISENSE_L ISENSE_R PGND"),
    },
    "PCB4": {
        "J501": ("G 5V LA LB", "GND ENC_5V L_A_RAW L_B_RAW"),
        "J502": ("G 5V RA RB", "GND ENC_5V R_A_RAW R_B_RAW"),
        "J503": ("G 5V 3V3 LA G LB RA G RB NC", "GND ENC_5V ENC_3V3 L_A_3V3 GND L_B_3V3 R_A_3V3 GND R_B_3V3 NC"),
    },
}


def pin_labels(board, connectors=CONNECTORS):
    plans = connectors[board.name]
    result = {}
    for ref, (labels, nets) in plans.items():
        for i, (short, expected) in enumerate(zip(labels.split(), nets.split(), strict=True), start=1):
            key = f"{ref}_{i}"
            actual = board.pads[key].net
            require(actual == expected if expected != "NC" else actual.startswith("NET_"),
                    f"{key} expected {expected}, got {actual}")
            result[key] = short
    require(set(result) == {k for k, p in board.pads.items() if p.bore}, "Unexpected through pads")
    return result


def labels(board, side):
    for (kind, _), row in board.records.items():
        if row.get("layerId") != 2 + side:
            continue
        if kind == "STRING":
            yield row["text"], row
        if kind == "ATTR" and row["key"] == "Designator" and row["valueVisible"]:
            yield row["value"], row


def check_pin_placement(board, connectors=CONNECTORS, revision="B"):
    expected = pin_labels(board, connectors)
    remaining = dict(expected)
    names = set(connectors[board.name])
    names.add(f"{board.name} {revision}")
    for label, record in labels(board, 2):
        if label in names:
            names.remove(label)
            continue
        if record.get("key") == "Designator":
            require(board.side[label] == 2, f"{label} reverse position")
            continue
        point = xy(record["x"], record["y"])
        distance, key = min((math.dist(point, board.pads[k].pos), k) for k in expected)
        require(distance < 3.3 and remaining.pop(key, None) == label, f"{key} legend mismatch, found {label}")
    require(not remaining and not names, f"Missing bottom legends {list(remaining)} {names}")
    if board.name == "PCB2":
        cathodes = {f"D{i}_2" for i in range(1, 9)}
        for label, record in labels(board, 1):
            if label != "K":
                continue
            point = xy(record["x"], record["y"])
            distance, key = min((math.dist(point, p.pos), k)
                                for k, p in board.pads.items() if p.ref.startswith("D"))
            require(distance < 3 and key in cathodes and board.pads[key].net == "V3V3_A", f"Cathode mark {key}")
            cathodes.remove(key)
        require(not cathodes, f"Missing K marks {cathodes}")
    return len(expected)


def fold_gaps(pairs):
    items = sorted((round(gap, 5), left, right) for gap, left, right in pairs)
    return {"closest": items[0], "overlaps": [[a, b] for d, a, b in items if d <= 0]}


def clearances(board):
    bodies = board.bodies
    cases = fold_gaps((bodies[left].distance(bodies[right]), left, right)
                      for left, right in itertools.combinations(sorted(bodies), 2)
                      if board.side[left] == board.side[right])
    pads = fold_gaps((shape.distance(p.shape), ref, key) for ref, shape in bodies.items()
                     for key, p in board.pads.items() if p.ref != ref and p.layer in (0, board.side[ref]))
    proximity = []
    lands = list(board.pads.values())
    tree = geo.STRtree([p.shape for p in lands])
    for via in board.vias.values():
        pt = geo.Point(via.pos)
        nearest = lands[int(tree.nearest(pt))]
        proximity.append((round(pt.distance(nearest.shape)-via.bore/2, 5), nearest.key, via.key))
    screws = {}
    for ref, (pos, dia) in sorted(board.mounts.items()):
        point = geo.Point(pos)
        obstacle = min([(point.distance(g), name) for name, g in bodies.items()]
                       + [(point.distance(p.shape), k) for k, p in board.pads.items()])
        screws[ref] = {"hole": round(dia, 3), "obstacle": obstacle[1], "center_gap": round(obstacle[0], 4)}
    return {"case_to_case": cases, "case_to_other_pad": pads, "nearest_via_bore_to_land": min(proximity),
            "bores_within_0.13mm": sorted(v for v in proximity if v[0] < .13), "mounts": screws}

def area(center, size):
    x, y = (c - ORIGIN for c in center)
    dx, dy = (v/2 for v in size)
    return geo.box(x-dx, y-dy, x+dx, y+dy)


def minimum(*values):
    finite = [v for v in values if math.isfinite(v)]
    return round(min(finite), 5) if finite else None


def inspect_surface(board, side):
    files = board.files
    top = side == 1
    face, code = ("Top", "T") if top else ("Bottom", "B")
    silk = split_plot(files[f"Gerber_{face}SilkscreenLayer.G{code}O"])
    mask = split_plot(files[f"Gerber_{face}SolderMaskLayer.G{code}S"])
    raw = geo.union_all(list(mask.values()))
    legends = silk.pop("Text")
    lines = geo.union_all(list(silk.values()))
    text = list(labels(board, side))
    for name, row in text:
        require(row["strokeWidth"]*MIL >= .15 and row["fontSize"] == 60 and not row["mirror"]
                and not row["reverse"] and row["origin"] == "CENTER_MIDDLE", f"Legend style {name}")
        pos = geo.Point(*xy(row["x"], row["y"]))
        require(legends.distance(pos) <= .6, f"Missing plot near {name}")
    require(board.outline.covers(legends) and (lines.is_empty or board.outline.covers(lines)), f"Off-board {face} print")
    require(legends.distance(raw) >= .15, f"Text too close to openings on {face}")
    require(lines.is_empty or lines.distance(raw) > .04, f"Outline on {face} mask")
    require(lines.is_empty or legends.distance(lines) >= .15, "Text touching a component outline")
    lands = [p for p in board.pads.values() if p.layer in (side, 0)]
    copper = split_plot(files[pcb.COPPER if top else "Gerber_BottomLayer.GBL"])
    footprint = geo.union_all([p.shape for p in lands])
    require(footprint.difference(copper["Pad"].buffer(.001)).area < .0001,
            "Exported land copper is incomplete")
    require(footprint.difference(mask["Pad"].buffer(.001)).area < .0001,
            "Covered solder pad")
    gap = min(geo.Point(v.pos).distance(raw) - v.bore/2 for v in board.vias.values())
    require(gap > 0, "Drilled via in a mask opening")
    report = {"labels": len(text), "text_to_mask": minimum(legends.distance(raw)),
              "outline_to_mask": minimum(lines.distance(raw)), "via_bore_to_mask": round(gap, 4)}
    if top:
        _, qr, date, _ = pcb.BOARDS[board.name]
        regions = {"qr": area(qr, (10, 10)), "date": area(date, pcb.BOARD_MECHANICS[board.name][1])}
        printed = geo.union_all([raw, lines, legends])
        for name, zone in regions.items():
            require(zone.distance(printed) >= .25, f"{name} marking area occupied")
            report[name + "_surface_gap"] = minimum(zone.distance(printed))
        require(copper["Text"].symmetric_difference(mask["Text"]).area < .0001, "Mismatched copper marks")
    paste = files.get(f"Gerber_{face}PasteMaskLayer.G{code}P")
    smd = [p for p in lands if p.ref != "TPJLC" and not p.bore]
    if not paste:
        require(not smd, f"Missing paste layer {face}")
    else:
        image = merge(read_plots(paste))
        windows = list(polygons(image))
        index = geo.STRtree(windows)
        matched, fill = set(), []
        for p in smd:
            here = set(map(int, index.query(p.shape, predicate="intersects")))
            require(here and not matched.intersection(here), f"Missing/shared paste at {p.key}")
            matched.update(here)
            fill.append((round(p.shape.intersection(image).area/p.shape.area, 4), p.key))
        require(len(matched) == len(windows), "Unexpected paste print")
        require(min(fill)[0] > .7, "Check stencil aperture")
        report["paste"] = {"lands": len(smd), "minimum_coverage": min(fill),
                           "windows_beyond_mask": sum(w.difference(raw).area > .001 for w in windows),
                           "outside_mask_area_mm2": round(image.difference(raw).area, 4)}
    return report


def compare(original, revision):
    name = revision.name
    require(original.name == name and original.pads.keys() == revision.pads.keys(), "Board or pad list changed")
    require(original.outline.equals(revision.outline) and original.mounts == revision.mounts,
            "Changed board edge or mounting holes")
    for k, prev in original.pads.items():
        pad = revision.pads[k]
        require((prev.net, prev.layer) == (pad.net, pad.layer), f"{k} net or side changed")
        if name == "PCB3" and pad.ref == "J401":
            require(abs(pad.bore-1.9) < .001, "Check XT30 hole")
        else:
            require(prev.bore == pad.bore, f"{k} drill changed")
        if name == "PCB2" and pad.ref.startswith("D"):
            require(prev.pos == pad.pos and prev.shape.equals(pad.shape), f"Moved optical sensor {k}")
    moved = [k for k in sorted(revision.positions) if original.positions[k] != revision.positions[k]]
    old, new = clearances(original), clearances(revision)
    require(new["case_to_case"]["closest"][0] >= .20, "Body clearance below 0.2 mm")
    require(new["case_to_other_pad"]["closest"][0] >= .18, "Body to pad clearance below 0.18 mm")
    require(not new["bores_within_0.13mm"], "Via bore too close to a solder pad")
    require(all(revision.outline.covers(g) for ref, g in revision.bodies.items()
                if not (name == "PCB2" and ref.startswith("D"))), "Unexpected overhang")
    if name == "PCB1":
        keepout = geo.box(-19, -9.4, 19, 10.6)
        require(not any(keepout.intersects(g) for g in revision.bodies.values()), "Core envelope blocked")
    return {"moved": moved, "archived": old, "revision": new, "placed": len(revision.positions),
            "visible_refs": len(revision.visible), "silk_pins": check_pin_placement(revision),
            "probe_records": revision.stats["flying_probe"]["pad_records"],
            "top": inspect_surface(revision, 1), "bottom": inspect_surface(revision, 2),
            "electrical": connectivity(revision)}


def audit(trial=None):
    results = {}
    meta = json.loads((FOLDER / "装配基线.json").read_text("utf8"))
    for original, revised in source_pair():
        try:
            results[revised.name] = compare(original, revised)
            if trial:
                review.check_dated(revised.name, trial / "dated.epro2", trial / (revised.name + ".zip"),
                                   pcb.TRIAL_DATE, True, revised.files, meta["layouts"], assembly_data())
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"{revised.name} {exc}") from exc
    return {"revision": "B", "units": "mm", "sample_unchanged": True, "physical_test": "pending",
            "stencil_release": False, "order_release": False, "boards": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true")
    parser.add_argument("--trial", type=Path)
    opts = parser.parse_args()
    try:
        result = audit(opts.trial)
        text = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        if opts.write:
            REPORT.write_text(text, encoding="utf8", newline="\n")
        else:
            require(REPORT.read_text(encoding="utf8") == text, "Report mismatch")
        for name, entry in result["boards"].items():
            totals = entry["electrical"]
            print(name, "moved", len(entry["moved"]), "pads", totals["distinct_lands"], "vias", totals["vias"],
                  "pin labels", entry["silk_pins"], "feasible in nominal geometry")
        if opts.trial:
            print("Four disposable date placements verified")
        print("Review only. No stencil, electrical performance, regulatory or fabrication release.")
    except (ValueError, KeyError, TypeError, OSError, BadZipFile) as exc:
        parser.exit(1, f"Board verification failed: {exc}\n")


if __name__ == "__main__":
    main()
