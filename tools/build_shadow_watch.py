"""Build an offline full-burst viewer with a separately marked synthetic SRF1 ARM recording."""
from argparse import ArgumentParser
from base64 import b64decode, b64encode
import json
from pathlib import Path
import zlib

import check_shadow_watch as view
from check_sweep_capture import coefficients

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT/"tools"
EXAMPLE = ROOT/"test/pcb2-srf-watch-synthetic.json"
OUTPUT = ROOT/"firmware/无线追灯时间图.html"
KEYS = ("shadow_watch", *view.sweep_pair.FILES)
TAG = "ARM_SYNTHETIC_FIXED_SRF1_CHANGE"


def freeze_example(directory):
    if directory.name != "fixed-change-synthetic":
        raise ValueError("Use the fixed-change-synthetic fixture from check_srf_arm.py --fixtures")
    data = {k:b64encode((directory/(k+".bin")).read_bytes()).decode("ascii") for k in KEYS}
    sample = dict(kind=TAG, files=data)
    audit_sample(sample)
    EXAMPLE.write_text(json.dumps(sample, indent=2)+"\n", encoding="utf8", newline="\n")


def audit_sample(example):
    if example.get("kind") != TAG or sorted(example.get("files", {})) != sorted(KEYS):
        raise ValueError("Synthetic example type")
    buf, *pair = (b64decode(example["files"][k], validate=True) for k in KEYS)
    result, rows = view.inspect(buf, pair, sweep=True, physical=False, diagnostic=True)
    events = [(s["at_ms"], s["resume_ms"]) for s in result["interruptions"]]
    if (len(rows) != 223 or result["issues"] or events != [(100,130), (260,270), (520,530),
            (670,760), (780,790), (1080,None)] or result["request_ticks"] != 174):
        raise ValueError("Reference run changed")


def render():
    sample = json.loads(EXAMPLE.read_bytes())
    audit_sample(sample)
    template = (TOOLS/"shadow_watch.html.in").read_text("utf8")
    for marker, value in {
            "@@DEMO@@": json.dumps(sample, separators=(",",":")),
            "@@WEIGHTS@@": str(zlib.crc32(coefficients())),
            "@@READER@@": (TOOLS/"shadow_watch.js").read_text("utf8"),
            "@@UI@@": (TOOLS/"shadow_watch_ui.js").read_text("utf8")}.items():
        if template.count(marker) != 1 or "</script" in value.lower():
            raise ValueError(marker)
        template = template.replace(marker, value)
    return template.encode("utf8")


def main():
    parser = ArgumentParser(description=__doc__)
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument("--check", action="store_true")
    flags.add_argument("--fixture", type=Path)
    args = parser.parse_args()
    if args.fixture:
        freeze_example(args.fixture)
    content = render()
    if args.check:
        if OUTPUT.read_bytes() != content:
            raise ValueError("Rebuild the BFO1 page")
    else:
        OUTPUT.write_bytes(content)
    print(f"{OUTPUT.name} | {len(content)} bytes | 250 paired windows · 223 task records")


if __name__ == "__main__":
    main()
