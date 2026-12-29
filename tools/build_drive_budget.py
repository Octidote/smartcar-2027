"""Generate the team's offline motor, ballast, cost and roll-evidence worksheet."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import subprocess

from check_body_power import driver_trip_estimate

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
MECH = ROOT / "hardware/结构"
GEOM = MECH / "传动后移试样/C版轴端与线束.json"
PAGE = MECH / "电机配重与滚动核对.html"
REPORT = GEOM.parent / "电机与配重对照.json"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def rows(name):
    with (MECH / "四板装配复核" / name).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.reader(stream))[1:]


def current_screen():
    """Use the same static error budget as check_body_power.py driver-trip."""
    pcb = ROOT / "hardware/PCB"
    with (pcb / "断线联锁修订/联锁版四板按位号.csv").open(encoding="utf-8-sig", newline="") as stream:
        board = {row["位号"]: row for row in csv.DictReader(stream) if row["板号"] == "PCB3"}
    with (pcb / "PCB2-单路透光打样/PCB2分步备料.csv").open(encoding="utf-8-sig", newline="") as stream:
        diode_load = next(row for row in csv.DictReader(stream) if row["位号"] == "R1")
    require(all((board[ref]["值"], board[ref]["立创料号"], board[ref]["封装"]) ==
                ("3.3kΩ", "C22978", "R0603") for ref in ("R408", "R410")), "Recheck PCB3 setpoint")
    require((diode_load["立创料号"], diode_load["值或型号"], diode_load["封装"]) ==
            ("C98220", "10kΩ", "0603") and
            all((board[ref]["立创料号"], board[ref]["厂商型号"], board[ref]["封装"]) ==
                ("C98220", diode_load["厂商型号"], "R0603") for ref in ("R412", "R413", "R416", "R417")),
            "Check the common 10 kOhm spare")
    return driver_trip_estimate(argparse.Namespace(
        vref_range_v=(3.234, 3.366), resistor_tolerance_pct=1.0, resistor_ohm=[3300, 6800, 8200, 10000],
        required_peak_a=None, max_static_trip_a=None))


def get_inputs():
    scene = json.loads(GEOM.read_bytes())
    for name, digest in scene["inputs"].items():
        require(sha256((MECH / name).read_bytes()).hexdigest() == digest, "Stale C fixture " + name)
    for trial in scene["fits"]:
        data = (GEOM.parent / trial["name"]).read_bytes()
        require(sha256(data).hexdigest() == trial["sha256"] and len(data) == 84 + trial["faces"]*50,
                trial["name"])
    legacy = {int(x[0])-1: float(x[2]) for x in rows("联接线走向-B.csv")}
    branches = {x[0]: float(x[4]) for x in rows("联锁分线-C.csv")}
    require(len(legacy) == 16 and len(branches) == 19, "Check the wire model")
    seen = set()
    for wire in scene["wires"]:
        if wire["group"] == "control":
            key = wire["part"].split(" · ")[0]
            require(key in branches and key not in seen, "Repeated C lead")
            wire["length"] = branches[key]
        else:
            key = wire["id"]
            require(key not in (136, 137, 150) and key not in seen, "Repeated old bundle")
            wire["length"] = legacy[key]
        seen.add(key)
        require(0 < wire["length"] < 400, "Bad cable length")
    require(seen == set(branches) | (set(legacy)-{136, 137, 150}), "Missing C cable")
    model = json.loads((MECH / "小磁座试样/磁力与轮压估算.json").read_bytes())
    require(len(scene["sides"]) == 2 and [v["h"] for v in scene["fits"]] == [16, 18, 20], "Check trials")
    require(all(v["rows"][-1]["near"][0]["gap_mm"] > 1.8 and
                v["pilots"][-1]["axialWithPulleyTolerance"] >= .16 for v in scene["sides"]),
            "Review motor face, tension adjustment and pulley")
    require(model["drive"]["inner"] == 118 and model["drive"]["outer"] == 120 and
            len(model["pitch"]) == 3, "Check drive geometry")
    return {"scene": scene, "current": current_screen(), "m": {k: model[k] for k in ("drive", "pitch", "max_steel_g", "reference_z_mm")}}


def generate():
    raw = json.dumps(get_inputs(), ensure_ascii=False, separators=(",", ":"))
    template = (HERE / "drive_budget.html.in").read_text("utf8")
    from build_lamp_path import extract
    view = extract(MECH / "PCB2倾角试样/侧拍取点.html", '<script id="geometry">', '</script>')
    code = {"INPUTS": raw, "GEOM": view, "LAMP": (HERE / "lamp_path.js").read_text("utf8")}
    for key, source in (("BALANCE", "head_balance"), ("DRIVE", "drive14"),
                        ("LIB", "drive_budget"), ("UI", "drive_budget_ui")):
        code[key] = (HERE / (source + ".js")).read_text("utf8")
    for key, data in code.items():
        token = "@@" + key + "@@"
        require(template.count(token) == 1 and "</script" not in data.lower(), key)
        template = template.replace(token, data)
    summary = subprocess.run(["node", str(HERE / "drive_budget_summary.js")], input=raw.encode(),
                             stdout=subprocess.PIPE, cwd=ROOT, check=True).stdout
    require(json.loads(summary)["physical_validation"] is False, "Unexpected release status")
    return {PAGE: template.encode("utf8"), REPORT: summary}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    for path, content in generate().items():
        if args.check:
            require(content == path.read_bytes(), "Regenerate " + path.name)
        else:
            path.write_bytes(content)
        print(path.name, len(content), sha256(content).hexdigest()[:12])


if __name__ == "__main__":
    main()
