"""Read back revision C and compare it against independent requirements and the B boards.

This is a geometry and net audit. It does not release boards for purchase.
"""
import argparse
import csv
from collections import Counter
from copy import deepcopy
from io import StringIO
import json
from pathlib import Path
import re
from zipfile import BadZipFile

from board_artwork import require
from board_connectivity import connectivity
from board_fit import CONNECTORS, check_pin_placement, clearances, inspect_surface
from board_geometry import Board, ROOT, assembly_data, pcb, read_source, review, source_pair
from export_first_article_bom import DETAIL_COLUMNS, assembly_rows

C_FOLDER = ROOT / "hardware/PCB/断线联锁修订"
REPORT = C_FOLDER / "联锁检查.json"
C_CONNECTORS = deepcopy(CONNECTORS)
C_CONNECTORS["PCB1"]["J101"] = (
    "G REQ HB ARM GO FLT OK G REF EC",
    "GND RUN_REQ CTRL_HEARTBEAT ARMED_Q START_PERMIT FAULT_N SAFE_LOOP_OK GND P3V3_IMU EN_ECHO",
)
C_CONNECTORS["PCB3"]["J402"] = (
    "G PL LB PR RB PG EC LA RA G",
    "PGND PWM_L DIR_L PWM_R DIR_R DRV_PWR_GOOD EN_ECHO LEFT_A RIGHT_A PGND",
)
REV = {"PCB1": "C", "PCB2": "B", "PCB3": "C", "PCB4": "B"}
PIN_COUNT = {"PCB1": 194, "PCB2": 347, "PCB3": 187, "PCB4": 69}
NEW = {
    "PCB1": {
        "U106": ("C37361", "EN_ECHO GND ECHO_RC TRIP_N P3V3_IMU ECHO_N"),
        "U107": ("C7849", "ECHO_N GND TRIP_N FAULT_N P3V3_IMU BLEED_N"),
        "C108": ("C16036", "ECHO_RC GND"),
        "C109": ("C14663", "P3V3_IMU GND"),
        "C110": ("C14663", "P3V3_IMU GND"),
        "R113": ("C98220", "EN_ECHO GND"),
        "R114": ("C98220", "DRIVE_EN ECHO_RC"),
        "R115": ("C22962", "BLEED_N ECHO_RC"),
    },
    "PCB3": {
        "U407": ("C68245", "PERMIT_L PG_FAST PERMIT_R PGND R_OK PG_RAW L_OK DRV_3V3"),
        "U408": ("C68245", "PWM_L L_B LEFT_A PGND L_A DIR_L L_PWM DRV_3V3"),
        "U409": ("C68245", "PWM_R R_B RIGHT_A PGND R_A DIR_R R_PWM DRV_3V3"),
        **{f"C{i}": ("C14663", "DRV_3V3 PGND") for i in (418, 419, 420)},
        "R412": ("C98220", "PERMIT_L PGND"),
        "R413": ("C98220", "PERMIT_R PGND"),
        "R414": ("C22962", "BOTH_ON EN_ECHO"),
        "R415": ("C22962", "PG_FAST DRV_PWR_GOOD"),
        "R416": ("C98220", "LEFT_A PGND"),
        "R417": ("C98220", "RIGHT_A PGND"),
    },
}
REMOVED = {"PCB3": {"U402", "C405"}}
REWIRED = {
    "PCB1": {"J101_10": "EN_ECHO"},
    "PCB3": {
        "J402_7": "EN_ECHO", "J402_8": "LEFT_A", "J402_9": "RIGHT_A",
        "R402_2": "PG_RAW", "R403_1": "PG_RAW", "U401_3": "PG_RAW",
        "U404_1": "L_OK", "U404_2": "R_OK", "U404_3": "BOTH_ON",
        "U404_5": "PAIR_OK", "U404_6": "PG_FAST", "U404_7": "PAIR_OK",
        "U405_3": "BOTH_ON", "U406_3": "BOTH_ON", "R409_1": "BOTH_ON", "R411_1": "BOTH_ON",
        "U403_1": "L_PWM", "U403_2": "L_A", "U403_4": "L_PWM", "U403_5": "L_B",
        "U403_9": "R_PWM", "U403_10": "R_A", "U403_12": "R_PWM", "U403_13": "R_B",
    },
}
MOVED = {"PCB3": {"R404", "R405", "R406", "R407"}}


def validate_components(b, c):
    name = c.name
    new = NEW.get(name, {})
    removed = REMOVED.get(name, set())
    require(set(c.description) - b.description.keys() == set(new), f"{name} new component list")
    require(set(b.description) - c.description.keys() == removed, f"{name} removed component list")
    common = b.description.keys() & c.description.keys()
    for ref in sorted(common):
        require(b.description[ref] == c.description[ref], f"Changed part {name}/{ref}")
    moved = {ref for ref in common if c.positions[ref] != b.positions[ref]}
    require(moved == MOVED.get(name, set()), f"{name} moved {sorted(moved)}")
    for ref, (code, _) in new.items():
        require(c.description[ref]["立创料号"] == code and c.side[ref] == 1, f"Wrong {name}/{ref}")
    require(c.outline.equals(b.outline) and c.mounts == b.mounts, f"{name} changed outline or holes")
    # A core may overhang low parts only when mounted on standoffs. Clearances
    # with the offset 38x20x10 coupon are measured separately by the 3D check.
    return {"added": sorted(new), "removed": sorted(removed), "moved": sorted(moved)}


def anonymous(net):
    return re.fullmatch(r"NET_\d+", net) is not None


def validate_pins(b, c, schematic):
    name = c.name
    expected = {k: p.net for k, p in b.pads.items() if p.ref not in REMOVED.get(name, set())}
    expected.update(REWIRED.get(name, {}))
    for ref, (_, nets) in NEW.get(name, {}).items():
        expected.update({f"{ref}_{i}": net for i, net in enumerate(nets.split(), 1)})
    require(expected.keys() == c.pads.keys(), f"{name} changed contact list")
    assigned = {}
    for key, net in expected.items():
        contact = c.pads[key]
        if key in b.pads:
            old = b.pads[key]
            require(contact.bore == old.bore and contact.layer == old.layer, f"Changed layer or drill on {key}")
            if contact.ref not in MOVED.get(name, ()):
                require(contact.pos == old.pos and contact.shape.equals_exact(old.shape, .00002),
                        f"Changed land on {name}/{key}")
        if anonymous(net):
            require(anonymous(contact.net), f"Expected isolated pin {name}/{key}")
            continue
        require(contact.net == net, f"{name}/{key} requires {net}, found {contact.net}")
        if contact.ref != "TPJLC":
            assigned[key.replace("_", "-")] = net
    require(len(assigned) == PIN_COUNT[name] and assigned == schematic, f"Schematic mismatch on {name}")
    return len(assigned)


def protected(board):
    # Keep bus and motor routing and existing thermal stitching unchanged.
    power = {"DRV_VM", "DRV_PACK", "MOTOR1_L", "MOTOR1_R", "MOTOR2_L", "MOTOR2_R",
             "CPL_L", "CPH_L", "CPL_R", "CPH_R", "VCP_L", "VCP_R", "ISENSE_L", "ISENSE_R",
             "VBAT_IN", "VBAT_FUSED", "VBAT_PROT", "BUCK_SW", "BUCK_FB", "P5V", "FAULT_N"}
    return {key: rec for key, rec in board.records.items()
            if (key[0] in ("POLY", "LINE", "VIA") and rec.get("netName") in power)
            or key[0] == "POUR"
            or (key[0] == "VIA" and rec["netName"] == "PGND" and rec["centerY"] > 4145)}


def inputs():
    meta = json.loads((C_FOLDER / "联锁基线.json").read_text("utf8"))
    names = {meta["project"], meta["portable"], "原理图网络.json", *(b + ".zip" for b in pcb.BOARDS),
             *(f"{b}-原理图{i}.png" for b in NEW for i in (1, 2, 3))}
    require(meta["revision"] == "C" and meta["review_only"] is True and meta["files"].keys() == names,
            "Revision C manifest mismatch")
    require(all(Path(k).name == k for k in names), "Unexpected location in manifest")
    files = {k: review.read_checked(C_FOLDER/k, meta["files"][k]) for k in names}
    docs = read_source(C_FOLDER/meta["portable"])
    rows = assembly_rows(docs)
    bom = {r[:2]: dict(zip(DETAIL_COLUMNS, r, strict=True)) for r in rows}
    pcb.verify_assembly(bom, docs)
    sch = json.loads(files["原理图网络.json"])
    require(sch.keys() == pcb.BOARDS.keys(), "Schematic list mismatch")
    return meta, files, docs, bom, sch


def variants(source=None):
    meta, files, docs, bom, sch = source or inputs()
    for a, b in source_pair():
        name = b.name
        uid = pcb.BOARDS[name][0]
        review.check_marks(docs["PCB", uid])
        pcb.verify_layout(meta["layouts"], docs, name, uid, None)
        c = Board(name, docs, pcb.read_gerbers(files[name + ".zip"]), bom)
        if REV[name] == "B":
            review.same_layers(b.files, c.files, ())
            require(b.records == c.records, f"{name} must match B")
        validate_components(b, c)
        validate_pins(b, c, sch[name])
        if name == "PCB3":
            require(protected(b) == protected(c), "Changed PCB3 current paths or ground stitching")
        elif name == "PCB1":
            for key, rec in protected(b).items():
                require(c.records.get(key) == rec, f"Removed protected conductor {key}")
        yield a, b, c


def inspect(b, c, sch):
    metrics = clearances(c)
    require(metrics["case_to_case"]["closest"][0] >= .2, "Housings too close")
    require(metrics["case_to_other_pad"]["closest"][0] >= .18, "Pad clearance")
    require(not metrics["bores_within_0.13mm"], "Bore under solder land")
    require(all(c.outline.covers(s) for k, s in c.bodies.items()
                if c.name != "PCB2" or not k.startswith("D")), "Overhang")
    return {"silk_revision": REV[c.name], "parts": len(c.positions), "visible": len(c.visible),
            "schematic_pins": len(sch), "pin_labels": check_pin_placement(c, C_CONNECTORS, REV[c.name]),
            "contacts_changed_on_existing_parts": REWIRED.get(c.name, {}),
            **validate_components(b, c), "spacing": metrics,
            "top": inspect_surface(c, 1), "bottom": inspect_surface(c, 2), "electrical": connectivity(c)}


def outputs(trial=None):
    source = inputs()
    meta, _, _, bom, sheets = source
    result = {"revision": "C", "review_only": True, "bench_test": "pending", "motors": "disconnected",
              "date": None, "qr": None, "release_for_assembly": False, "units": "mm", "boards": {}}
    for _, b, c in variants(source):
        name = c.name
        entry = result["boards"][name] = inspect(b, c, sheets[name])
        if trial:
            review.check_dated(name, trial/"dated.epro2", trial/(name + ".zip"), pcb.TRIAL_DATE,
                               True, c.files, meta["layouts"], bom)
        print(name, entry["parts"], "parts", entry["schematic_pins"], "schematic pins",
              len(c.pads), "pads", len(c.vias), "vias")
    yield REPORT, json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"

    def table(cols, rows):
        out = StringIO(newline="")
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(cols)
        writer.writerows(rows)
        return "\ufeff" + out.getvalue()

    rows = [list(row.values()) for row in bom.values()]
    yield C_FOLDER/"联锁版四板按位号.csv", table(DETAIL_COLUMNS, rows)
    old = assembly_data()
    prior = Counter(row["立创料号"] for row in old.values())
    post = Counter(row["立创料号"] for row in bom.values())
    changes = []
    for code in sorted(prior.keys() | post.keys()):
        if prior[code] == post[code]:
            continue
        ids = lambda source: {f"{name} {ref}" for (name, ref), row in source.items() if row["立创料号"] == code}
        desc = next(row for row in bom.values() if row["立创料号"] == code)
        changes.append((code, desc["厂商型号"], desc["值"], prior[code], post[code], post[code]-prior[code],
                        "、".join(sorted(ids(bom)-ids(old))), "、".join(sorted(ids(old)-ids(bom)))))
    yield C_FOLDER/"联锁版用料变更.csv", table(
        ("料号", "型号", "值", "B版全装", "C版全装", "数量变化", "新装位置", "取消位置"), changes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trial", type=Path, help="Disposable dated exports for all four boards")
    parser.add_argument("--write", action="store_true")
    args = parser.parse_args()
    try:
        for path, text in list(outputs(args.trial)):
            if args.write:
                path.write_text(text, "utf8", newline="\n")
            require(path.read_text("utf8") == text, f"Stale report {path.name}")
        print("Only geometry and pin assignment. Bench checks pending.")
    except (ValueError, OSError, KeyError, TypeError, BadZipFile) as exc:
        parser.exit(1, f"Interlock review failed: {exc}\n")


if __name__ == "__main__":
    main()
