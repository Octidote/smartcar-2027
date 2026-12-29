"""Build the standalone drag, tire grip and ideal dome comparison page."""
import argparse
import json
from pathlib import Path

from build_balance_page import build as balance_page
from check_head_balance import OUTPUT

HERE = Path(__file__).resolve().parent
TARGET = HERE.parent / "hardware/结构/手推与抓地.html"


def render():
    balance_page()
    template = (HERE / "head_balance.html.in").read_text("utf8")
    style = template.split("<style>", 1)[1].split("</style>", 1)[0]
    model = json.loads(OUTPUT.read_bytes())
    parts = {"STYLE": style, "MODEL": json.dumps(model, ensure_ascii=False, separators=(",", ":"))}
    for name, file in [("BALANCE", "head_balance"), ("LOGIC", "drive14"), ("UI", "drive14_ui")]:
        parts[name] = (HERE / (file + ".js")).read_text("utf8")
    s = (HERE / "drive14.html.in").read_text("utf8")
    for key, code in parts.items():
        name = "@@" + key + "@@"
        if s.count(name) != 1 or "</script" in code.lower() or "</style" in code.lower():
            raise ValueError(name)
        s = s.replace(name, code)
    return s.encode("utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    blob = render()
    if args.check:
        if TARGET.read_bytes() != blob:
            parser.error("Regenerate the drag and tire grip worksheet")
    else:
        TARGET.write_bytes(blob)
    print(TARGET.name, len(blob))
