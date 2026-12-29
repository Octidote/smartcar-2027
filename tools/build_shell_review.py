"""Generate a small offline shell and free-motion worksheet from the checked trial geometry."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

from check_shell_seam import check
from build_mechanical_model import Spec, NOMINAL_SHELL_DIAMETERS_MM, SHELL_DIAMETER_LIMIT_MM, ASSEMBLED_HEIGHT_LIMIT_MM
from head_mount_geometry import MAGNET_SHIM_MM

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
DIR = ROOT / "hardware/结构"
MODEL = DIR/"球壳间隙基线.json"
TARGET = DIR/"球壳与自由运动.html"
INPUTS = ("tools/build_mechanical_model.py", "tools/build_bar_magnet_mount.py", "tools/head_mount_geometry.py",
          "tools/rear_caster_geometry.py", "tools/check_shell_seam.py", "tools/build_shell_review.py",
          "hardware/PCB/壳内主板-机械接口.json", "hardware/PCB/头部采样板-机械接口.json",
          "hardware/结构/小磁座试样/小磁座复核.json", "hardware/结构/传动后移试样/后移复核.json")


def sources():
    return {key:sha256((ROOT/key).read_bytes().replace(b"\r\n",b"\n")).hexdigest() for key in INPUTS}


def collect():
    model = {"sha256_lf":sources(), "wheel_mm":2*Spec.wheel_radius, "nominal_preload_mm":Spec.tire_preload,
             "shim_mm":MAGNET_SHIM_MM, "shell_limit_mm":SHELL_DIAMETER_LIMIT_MM,
             "height_limit_mm":ASSEMBLED_HEIGHT_LIMIT_MM, "options":{}}
    for diameter in NOMINAL_SHELL_DIAMETERS_MM:
        for wall in (2,3):
            spec = Spec(diameter=diameter, wall=wall)
            for shims in ((0,1,"small") if (diameter,wall)==(240,2) else (0,1)):
                key=f"{int(diameter)}-{wall}-{shims}"
                result=check({0:(0,0,0)},spec,0 if shims=="small" else shims,0,
                             compare_rear_shims=True,small_seat=shims=="small")
                model["options"][key]={
                    "inner":result["remaining_inner_magnet_gap_mm"],
                    "outer":result["remaining_outer_hard_part_gap_mm"],
                    "rear":[{"shim":s["shim_stack_mm"],"gap":s["remaining_hard_part_gap_mm"],
                             "reach":s["ball_geometric_overlap_mm"][0], "part":s["closest_hard_part"]}
                            for s in result["rear_caster_shim_comparison"]["stacks"]]}
                print(key,"checked",flush=True)
    if model["sha256_lf"]!=sources():
        raise ValueError("Source changed during geometry build")
    return model


def render(model):
    if sources()!=model["sha256_lf"]:
        raise ValueError("Review geometry changes before using the cached dimensions")
    text=(TOOLS/"shell_review.html.in").read_text("utf8")
    for token,value in [("@@MODEL@@",json.dumps(model,ensure_ascii=False,separators=(",",":"))),
                        ("@@LOGIC@@",(TOOLS/"shell_review.js").read_text("utf8")),
                        ("@@UI@@",(TOOLS/"shell_review_ui.js").read_text("utf8"))]:
        if token not in text or "</script" in value.lower():
            raise ValueError("Template mismatch")
        text=text.replace(token,value)
    return text.encode("utf8")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--geometry",action="store_true",help="Rebuild all nine rigid geometry baselines")
    parser.add_argument("--check",action="store_true")
    parser.add_argument("--only-geometry",action="store_true")
    args=parser.parse_args()
    model=collect() if args.geometry or args.only_geometry else json.loads(MODEL.read_bytes())
    blob=(json.dumps(model,indent=2,ensure_ascii=False)+"\n").encode("utf8")
    if args.check:
        if MODEL.read_bytes()!=blob or (not args.only_geometry and render(model)!=TARGET.read_bytes()):
            parser.error("Rebuild the shell worksheet")
    else:
        if args.geometry or args.only_geometry:
            MODEL.write_bytes(blob)
        if not args.only_geometry:
            TARGET.write_bytes(render(model))
