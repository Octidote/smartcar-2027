"""Generate an offline diagnostic using the as-ordered outline, not a wide-slot trial."""
import argparse
import json
from pathlib import Path
from build_pcb2_bench import board_data, OUT, ORIGINAL
from build_mechanical_model import CasterJoint, HEAD_STANDOFF_HEIGHT, PCB_THICKNESS, Spec, head_interface

BASE = Path(__file__).parent
TARGET = OUT / "球外视野检查.html"


def make_model():
    original = board_data()
    interface = head_interface()
    if original["outline"] != interface["outline"] or original["revision"] != ORIGINAL:
        raise ValueError("Wrong PCB2 geometry")
    windows = interface["windows"]
    if len(windows) != 8 or any(w[0] != f"D{i+1}" or w[3] != 45*i or w[4] != 0.5
                                for i, w in enumerate(windows)):
        raise ValueError("Recheck channel order and optical heights")
    presets = {}
    for size in [240, 250]:
        spec = Spec(diameter=size)
        deck = CasterJoint(spec.outside, spec.head_roller_pitch, 0).top
        presets[str(size)] = round(spec.outside + deck + HEAD_STANDOFF_HEIGHT + PCB_THICKNESS + windows[0][4], 5)
    return {"windows": windows, "outline": original["outline"], "thickness": PCB_THICKNESS,
            "ordered": ORIGINAL, "presets": presets}


FACE = OUT / "灯面遮挡检查.html"


def render(*, face=False):
    model = make_model()
    template = "pcb2_face.html.in" if face else "pcb2_sight.html.in"
    text = (BASE / template).read_text(encoding="utf-8")
    parts = {"@@MODEL@@": json.dumps(model, ensure_ascii=False, separators=(",", ":")),
             "@@RAYS@@": (BASE / "pcb2_sight.js").read_text(encoding="utf-8")}
    if face:
        parts["@@FACE@@"] = (BASE / "pcb2_face.js").read_text(encoding="utf-8")
        parts["@@UI@@"] = (BASE / "pcb2_face_ui.js").read_text(encoding="utf-8")
    for key, content in parts.items():
        if text.count(key) != 1 or "</script" in content.lower():
            raise ValueError(f"Bad template slot {key}")
        text = text.replace(key, content)
    return text.encode("utf-8")


GAP = OUT / "压灯距离记录.html"


def render_gap():
    text = (BASE / "pcb2_gap.html.in").read_text(encoding="utf-8")
    for key, name in [("@@GAP@@", "pcb2_gap.js"), ("@@UI@@", "pcb2_gap_ui.js")]:
        content = (BASE / name).read_text(encoding="utf-8")
        if text.count(key) != 1 or "</script" in content.lower():
            raise ValueError(f"Bad template slot {key}")
        text = text.replace(key, content)
    return text.encode("utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    for path, content in [(GAP, render_gap()), (TARGET, render()), (FACE, render(face=True))]:
        if args.check:
            if path.read_bytes() != content:
                parser.error("Rebuild " + path.name)
        else:
            path.write_bytes(content)
        print(f"PCB2 original | {len(content)} bytes | {path.name}")
