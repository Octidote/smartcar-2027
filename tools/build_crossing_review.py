"""Build standalone, read-only PCB3 and beacon trial aids. No EDA writes."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess

from build_drive_budget import get_inputs, require, MECH, GEOM
from build_lamp_path import extract
import pcb3_review as pcb
from build_pcb2_sight import make_model

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PAGE = MECH / "限流与过灯验证.html"
REPORT = GEOM.parent / "过灯对照.json"
CUT = GEOM.parent / "过灯与反光片纸样.svg"
TRIAL = GEOM.parent / "反光片试放.json"
DUAL = GEOM.parent / "两档共用垫检查.json"


def get_data():
    inputs = get_inputs()
    inputs["current"] = pcb.review(*pcb.sources())
    trial = json.loads(TRIAL.read_bytes())
    require(trial["physical_validation"] is False and trial["inputs"] == inputs["scene"]["inputs"]
            and trial["version"] == inputs["scene"]["version"] and trial["object_count"] == 584
            and trial["strip"] == dict(x=-25, y=0, top=-99.5, dx=14, dy=84, thickness=.5)
            and trial["bond"] == dict(dx=14, dy=24), "Recheck the C coupon")
    require([r["xy_mm"] for r in trial["envelope_checks"]] == [0, 1]
            and all(r["inner_shell_mm"] > 4 and r["straps_mm"] > 1.5 and r["tire_mm"] > 11
                    and r["underneath_clear"] is True for r in trial["envelope_checks"]),
            "Check hand trial clearance")
    require(trial["front"] == dict(x=52, y=0, top=-81.5, dx=14, dy=96, thickness=.5)
            and trial["tongue"] == dict(fold_x=14, reach=31, width=16, tab=14)
            and [r["xy_mm"] for r in trial["front_checks"]] == [0, 1]
            and all(r["inner_shell_mm"] > 4.4 and r["tire_mm"] > 6 and r["nut_mm"] > 3.8
                    and r["underneath_clear"] is True for r in trial["front_checks"]),
            "Check front T-paper against the C layout")
    inputs["optics"] = make_model()
    inputs["trial"] = trial
    spacer = json.loads(DUAL.read_bytes())
    require(spacer["inputs"] == trial["inputs"] and spacer["version"] == trial["version"]
            and not spacer["power_approved"] and not spacer["physical_validation"]
            and spacer["name"] == "后中两档20mm共用试配垫.stl"
            and sha256((DUAL.parent / spacer["name"]).read_bytes()).hexdigest() == spacer["sha256"]
            and spacer["dimensions_mm"] == [23.6, 21.6, 3]
            and 0 < spacer["solid_grams"] <= spacer["rear_original_grams"]
            and list(spacer["stations"]) == ["rear", "center"], "Recheck two-position spacer")
    for station, x in (("rear", -18.75), ("center", -11.75)):
        placed = spacer["stations"][station]
        require(placed["block_center_mm"] == [x, 0, -86.3] and placed["at"][:2] == [x, 0]
                and placed["spacer_gap_mm"] >= .099 and placed["touches_both_straps"]
                and all(p["overlap_mm3"] == 0 for p in placed["scratch"])
                and [round(u-x, 2) for u in spacer["strap_x_mm"]] == placed["columns"]
                and set(placed["columns"]) <= set(spacer["rib_centers_mm"]), "Check strap alignment")
    inputs["spacer"] = spacer
    return inputs


def generate():
    inputs = get_data()
    raw = json.dumps(inputs, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    result = json.loads(subprocess.run(["node", str(HERE / "crossing_summary.js")], cwd=ROOT,
                        input=raw.encode(), stdout=subprocess.PIPE, check=True).stdout)
    summary = result["summary"]
    require(summary["physical_validation"] is False and summary["power_approved"] is False and
            summary["current"] == inputs["current"], "Unexpected setup or release flag")
    geometry = extract(MECH / "PCB2倾角试样/侧拍取点.html", '<script id="geometry">', '</script>')
    embeds = {"INPUTS": raw, "GEOM": geometry, "CUT": result["sheet"], "PLATE": result["diagram"]}
    for name in ("head_balance", "drive14", "drive_budget", "lamp_path", "pcb2_gap",
                 "pcb2_sight", "pcb2_face", "crossing_review", "crossing_record", "roll_pair", "crossing_ui"):
        embeds[name.upper()] = (HERE / f"{name}.js").read_text("utf8")
    page = (HERE / "crossing_review.html.in").read_text("utf8")
    for key, data in embeds.items():
        token = "@@" + key + "@@"
        require(page.count(token) == 1 and "</script" not in data.lower(), key)
        page = page.replace(token, data)
    require("@@" not in page, "Unresolved template marker")
    return {PAGE: page.encode(), REPORT: (json.dumps(summary, ensure_ascii=False, indent=2,
            allow_nan=False)+"\n").encode(), CUT: (result["sheet"]+"\n").encode(),
            pcb.OVERLAY: pcb.comparison(inputs["current"])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    for path, content in generate().items():
        if args.check:
            require(content == path.read_bytes(), f"Regenerate {path.name}")
        else:
            path.write_bytes(content)
        print(path.name, len(content), sha256(content).hexdigest()[:12])


if __name__ == "__main__":
    main()
