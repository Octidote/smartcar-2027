"""Use the B or C revision on the 14-degree chassis. Do not change the sample or the original scene."""
import argparse
import csv
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from board_geometry import FOLDER, ROOT, require, source_pair
from shapely.geometry.polygon import orient
from body_battery_harness import battery_harness_geometry
from body_harness_data import (controller_harness_geometry, encoder_adapter_geometry,
                               harness_geometry, rounded_path, tube)
from build_drive_mount import LIBRARY, pack_mesh
from build_mechanical_model import PCB_TOP, Vec, box
from build_rearward_drive import SPEC, DRIVE_ANGLE
from power_board_mount_data import PCB_CENTER_MM, PCB_THICKNESS_MM


TARGET = ROOT / "hardware/结构/四板装配复核"
# Conservative trial Z bounds for low components, measured housing geometry
# in XY. These are not guaranteed component tolerances or solder thicknesses.
HEIGHT = {
    "C158012": 7, "C144395": 7, "C144400": 7, "C160390": 3.6, "C428721": 10.7,
    "C160315": 9, "C20504437": 6, "C158038": 6, "C53237859": 7.7, "C2045384": 5.5,
    "C185113": 3.1, "C408334": 3, "C3211032": 1,
}
FRONT = PCB_CENTER_MM.x + PCB_THICKNESS_MM/2
SURFACES = {"PCB1": (PCB_TOP, 1.6062), "PCB2": (146.4062, 1.6062),
            "PCB3": (FRONT, PCB_THICKNESS_MM), "PCB4": (.3, 1.6)}


def component(board, key, housing):
    x1, y1, x2, y2 = housing.bounds
    row = board.description[key]
    z = HEIGHT.get(row["立创料号"], 1 if row["封装"] in ("C0603", "R0603") else
                   3.2 if row["封装"] == "C1210" else 2.8 if key.startswith(("D", "Q")) else 1.9)
    if key.startswith("J"):
        require(row["立创料号"] in HEIGHT, f"Unknown header {key}")
    return {"id": key, "at": list(board.positions[key]), "bounds": [round(f, 5) for f in (x1, y1, x2, y2)],
            "polygon": [[round(x, 6), round(y, 6)] for x, y in orient(housing).exterior.coords[:-1]],
            "height": z, "side": board.side[key], "code": row["立创料号"]}


def envelope(board, folder=FOLDER, sh=False):
    contacts = {}
    for key, pad in board.pads.items():
        if pad.bore or pad.layer == 2 or pad.ref == "TPJLC" or sh and pad.ref == "J106" and not key.startswith("J106_0"):
            contacts[key] = {"pos": list(pad.pos), "bore": round(pad.bore, 4),
                             "bounds": [round(v, 5) for v in pad.shape.bounds],
                             "round": len(pad.shape.exterior.coords) > 10, "net": pad.net}
    return {"parts": {key: component(board, key, part) for key, part in board.bodies.items()},
            "pads": contacts, "mounts": board.mounts, "board": SURFACES[board.name],
            "sha256": sha256((folder / (board.name+".zip")).read_bytes()).hexdigest()}


def leads(boards):
    """Follow the mating contact rows. Housing extents are checked independently."""
    def port(board, ref):
        x, y, _ = boards[board]["parts"][ref]["at"]
        if board == "PCB3":
            center = Vec(FRONT, round(x, 3), round(y, 3)+PCB_CENTER_MM.z)
            label = f"PCB3 {ref} body"
        else:
            center = Vec(round(x, 3)-15, round(y, 3), PCB_TOP)
            label = f"PCB1 {ref} connector body"
        return label, box(label, "ports", "chip", center, (1, 1, 1))

    pcb1 = dict(port("PCB1", ref) for ref in ("J1", "J104"))
    pcb3 = dict(port("PCB3", f"J{i}") for i in range(401, 407))
    _, _, ports, _ = encoder_adapter_geometry(host_ph=True, marking_tabs=True)
    for name, p in ports.items():
        require(abs(p.x-boards["PCB4"]["parts"][name]["at"][0]) < .001 and
                abs(p.y-boards["PCB4"]["parts"][name]["at"][1]) < .001, "Encoder origin changed")
    j1 = {num: boards["PCB1"]["pads"]["J1_" + num]["pos"] for num in ("1", "2")}
    power, _, _ = battery_harness_geometry(pcb3, FRONT, j1_pads=j1)
    routes, _ = harness_geometry(SPEC, pcb1, pcb3, FRONT, ports, True, motor_angle_deg=DRIVE_ANGLE)
    # With J403 now at Y=-22.16 the previous bend at -30 clips R6.
    link = routes[2]
    require(link.name == "PCB1 J104 to PCB3 J403" and tuple(link.points[-3]) == (52, -30, -17),
            "Link path changed")
    routes[2] = replace(link, points=(*link.points[:-3], (52, -32, -17), *link.points[-2:]))
    paths = power + routes[2:] + controller_harness_geometry(pcb3, FRONT, ports)
    require(len(paths) == 16, "Changed wiring topology")
    data = []
    for lead in paths:
        points, length = rounded_path(lead.points, lead.bend)
        data.append({"name": lead.name, "length": round(length, 2), "diameter": round(lead.radius*2, 3),
                     "bend": lead.bend, "path": [[round(x, 5) for x in p] for p in lead.points],
                     "nominal": pack_mesh(tube(lead, points, lead.radius)),
                     "margin": pack_mesh(tube(lead, points, lead.radius + 1))})
    return data


def overview(interlock=False):
    if interlock:
        from interlock_boards import C_FOLDER, variants
        from interlock_leads import branch_data
        boards = {b.name: envelope(b, C_FOLDER, True) for _, _, b in variants()}
        paths = leads(boards)
        return {"boards": boards, "leads": paths, "control": branch_data(boards, paths[14])}
    boards = {b.name: envelope(b) for _, b in source_pair()}
    return {"boards": boards, "leads": leads(boards)}


def check_endpoints(request):
    for i, j, key, net in ((141, 3, "J401_2", "DRV_PACK"), (142, 3, "J401_1", "PGND"),
                           (143, 1, "J1_1", "VBAT_IN"), (144, 1, "J1_2", "GND")):
        port = request["boards"]["PCB" + str(j)]["pads"][key]
        require(port["net"] == net, "Polarity changed " + key)
        x, y = port["pos"]
        end = (FRONT + 21, x, y - 8) if j == 3 else (x - 15, y, PCB_TOP + 9.8)
        tip = request["leads"][i-136]["path"][-1]
        require(max(abs(a-b) for a, b in zip(end, tip)) < .001, "Wrong pin " + key)


def wire_card(target, rows):
    names = ["电池自带线→XT30", "自带平衡线→停放位", "XT30→分线点", "分线点→动力保险",
             "分线点→逻辑保险", "动力保险→PCB3 J401-2", "分线点→PCB3 J401-1",
             "逻辑保险→PCB1 J1-1", "分线点→PCB1 J1-2", "PCB1 J104→PCB3 J403",
             "PCB3 J404→左电机", "PCB3 J405→右电机", "左编码器→J501", "右编码器→J502",
             "PCB3 J402→核心板占位", "PCB4 J503→核心板占位"]
    with target.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["透视图编号", "路径", "中心线长mm", "暂估外径mm", "建模弯曲半径mm",
                         "折点mm(X前 Y左 Z上，圆角前)", "限制"])
        for i, (name, item) in enumerate(zip(names, rows, strict=True), 137):
            path = " → ".join("("+", ".join(map(str, xyz))+")" for xyz in item["path"])
            writer.writerow([i, name, item["length"], item["diameter"], item["bend"], path,
                             "原线不剪" if i <= 138 else "只比走向，待量压接、固定、余线与最小弯曲半径"])


def run(library, write, interlock=False):
    (ROOT/"tmp").mkdir(exist_ok=True)
    with TemporaryDirectory(dir=ROOT/"tmp") as folder:
        place = Path(folder)
        source = place/"input.json"
        request = overview(interlock)
        check_endpoints(request)
        source.write_text(json.dumps(request), encoding="utf8")
        subprocess.run(["node", str(Path(__file__).with_suffix(".mjs")), str(source),
                        str(library.resolve())], check=True)
        if interlock:
            from interlock_leads import wire_card as control_card
            control_card(place/"联锁分线-C.csv", request["control"])
        else:
            wire_card(place/"联接线走向-B.csv", request["leads"])
        if write:
            TARGET.mkdir(exist_ok=True)
        for f in place.iterdir():
            if f == source:
                continue
            output = TARGET/f.name
            if write:
                output.write_bytes(f.read_bytes())
            require(output.read_bytes() == f.read_bytes(), "Scene changed " + f.name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true")
    parser.add_argument("--library", type=Path, default=LIBRARY)
    parser.add_argument("--interlock-c", action="store_true")
    options = parser.parse_args()
    run(options.library, options.write, options.interlock_c)
