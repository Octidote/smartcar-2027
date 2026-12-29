"""Build a reversible, net-checked pad map for the ordered, unmodified PCB2."""
from __future__ import annotations

import argparse
import csv
import io
import json
import math
from pathlib import Path
import zipfile

from build_pcb2_bench import board_data, gerber_flashes, ORIGINAL, OUT, read_round_drills, require
from export_first_article_bom import D1_ANALOG, D1_FIRST

TEMPLATE = Path(__file__).with_name("pcb2_wiring.html.in")
OUTPUT = OUT / "原版接线.html"
HEADERS = {
    "J201": "V3V3_D GND",
    "J1": "V3V3_A GND ADC0 ADC1 ADC2 ADC3 ADC4 ADC5 ADC6 ADC7",
    "J202": "V3V3_D SWDIO GND SWCLK HEAD_RST_N GND UART_TX UART_RX HEAD_ISP_N GND",
    "J203": "V3V3_RF GND RF_SCK RF_MOSI RF_MISO RF_CS_N RF_IRQ RF_GPIO GND NET_10",
    "J301": "NET_11 GND",  # HEAD_BAT_RAW in the schematic.,
}
# Names are PCB net names. ADC indices on the board are not all hardware channel numbers.
MCU = {
    "BAT_SENSE": (4, "P1_10 · ADC0_A8"), "HEAD_RST_N": (8, "P1_29"),
    "HEAD_ISP_N": (32, "P3_29"), "RF_CS_N": (39, "P3_11"),
    "RF_SCK": (40, "P3_10"), "RF_MISO": (41, "P3_9"), "RF_MOSI": (42, "P3_8"),
    "RF_IRQ": (45, "P3_1"), "RF_GPIO": (46, "P3_0"),
    "SWDIO": (49, "P0_0"), "SWCLK": (50, "P0_1"),
    "UART_RX": (51, "P0_2"), "UART_TX": (52, "P0_3"),
    **{f"ADC{i}": (pin, f"P{port} · ADC0_A{channel}")
       for i, (pin, port, channel) in enumerate(zip(
           (14, 15, 17, 20, 16, 22, 24, 5),
           ("2_0", "2_1", "2_3", "2_6", "2_2", "2_12", "2_16", "1_11"),
           (0, 1, 2, 3, 4, 5, 6, 9), strict=True))},
}
POWER = {"GND": (11, 28, 47, 61), "V3V3_D": (13, 29, 48, 60), "V3V3_A": (12,)}
SAME = {
    "PD0": "R1_1 D1_1",
    "V3V3_A": "D1_2 R201_2 J1_1 C5_1 U1_5 U9_5",
    "V3V3_D": "R201_1 J201_1 J202_1 C201_1 R205_1 R206_1 R202_1 R203_1",
    "GND": "J201_2 J1_2 J202_3 J202_6 J202_10 J203_2 J203_9 R1_2 C5_2 C42_2 C201_2 R204_2",
    "REF165": "C42_1 R35_2 U1_3",
    "ADC0": "C4_1 R4_2 J1_3 U200_14",
    "V3V3_RF": "J203_1 R206_2",
    "RF_CS_N": "R205_2 U200_39 J203_6",
    "HEAD_RST_N": "R202_2 C208_1 J202_5 U200_8",
    "HEAD_ISP_N": "R203_2 J202_9 U200_32",
    "NET_12": "R204_1 U200_25",
}
ORIGINS = {"J201": (5.25, 10.6), "J1": (16, -9.75), "J202": (-14.45, -21.1),
           "J203": (-11.75, 16.5), "J301": (16.9, -25.1)}
STEPS = {"J201": (-2.5, 0), "J1": (0, 2.5), "J202": (2.5, 0), "J203": (2.5, 0),
         "J301": (-2, 0)}


def validate_pins(pads):
    def net_at(keys, net):
        for k in keys:
            require(k in pads and pads[k]["net"] == net, f"{k} should be {net}")

    for ref, nets in HEADERS.items():
        count = len(nets.split())
        require(sum(p['ref'] == ref for p in pads.values()) == count, f"{ref} count")
        for i, n in enumerate(nets.split()):
            key = f"{ref}_{i + 1}"
            net_at([key], n)
            p = pads[key]
            xy = tuple(a + b * i for a, b in zip(ORIGINS[ref], STEPS[ref]))
            require(math.dist((p["x"], p["y"]), xy) < .004, f"{key} orientation")
            require(p["shape"] == ("R" if i == 0 and count == 10 else "C"), f"{key} marker")
            require(abs(p["drill"] - {"J301": .9, "J201": 1.0}.get(ref, 1.1)) < .002,
                    f"{key} hole size")
    for n, (pin, _) in MCU.items():
        net_at([f"U200_{pin}"], n)
    for n, pins in POWER.items():
        net_at([f"U200_{pin}" for pin in pins], n)
    for n, keys in SAME.items():
        net_at(keys.split(), n)
    for k in ("J203_10", "D1_3"):
        require(sum(p["net"] == pads[k]["net"] for p in pads.values()) == 1, f"{k} NC")
    require(len(pads) == 389 and sum(p["drill"] > 0 for p in pads.values()) == 34, "pad count")
    require(sum(p["ref"] == "U200" for p in pads.values()) == 64, "MCXA153VLH package")
    require(math.dist([pads["U200_1"][a] for a in ("x", "y")], [-16.25, -5.7]) < .002,
            "U200-1 origin")
    require({k for k, v in pads.items() if v['back']} == {"R206_1", "R206_2"}, "bottom layout")


def check_copper(pads, z):
    drills = read_round_drills(z.read("Drill_PTH_Through.DRL"), True)
    via = read_round_drills(z.read("Drill_PTH_Through_Via.DRL"), True)
    require(len(drills) == 249 and len(via) == 215 and via.items() <= drills.items(), "drill counts")
    drills = {k: v for k, v in drills.items() if k not in via}
    flash = [gerber_flashes(z.read(member))
             for member in ("Gerber_TopLayer.GTL", "Gerber_BottomLayer.GBL")]
    min_via = (math.inf, "")
    for k, p in pads.items():
        xy = p["x"] + 101.6, p["y"] + 101.6
        if p["drill"]:
            require(any(math.dist(point, xy) < .002 and abs(size-p["drill"]) < .002
                        for point, size in drills.items()), f"{k} lacks PTH")
            if p['ref'] != "J301":
                min_via = min(min_via, (min(math.dist(xy, pt) - size/2
                                            for pt, size in via.items()), k))
        if p["ref"] != "U200" and not p["drill"] and not p["back"] and (
                p["ref"] not in D1_FIRST | {"R205"}):
            continue
        require(p["a"] % 90 == 0, f"{k} unexpected rotation")
        dx, dy = (p["h"], p["w"]) if p["a"] % 180 else (p["w"], p["h"])
        for j in ((0, 1) if p["drill"] else (int(p["back"]),)):
            require(any(math.dist(xy, pos) < .002 and p["shape"] == shape and
                        abs(dx-w) < .002 and abs(dy-h) < .002 for pos, shape, w, h in flash[j]),
                    f"missing copper on {'TB'[j]} of {k}")
    require(min_via[1] == "J203_1" and min_via[0] > 1.36, "PTH vs via geometry")
    return [[round(x - 101.6, 4), round(y - 101.6, 4), round(d, 4)]
            for (x, y), d in sorted(via.items())]


def wiring_data():
    d = board_data()
    pads = {f"{p['ref']}_{p['pin']}": dict(p, back=False) for p in d["pads"]}
    raw = (OUT / "PCB2.zip").read_bytes()
    with zipfile.ZipFile(io.BytesIO(raw)) as z:
        for row in json.loads(z.read("FlyingProbeTesting.json"))["pins"]["rows"]:
            _, k, x, y, layer, kind, net, _, shape, w, h, drill, _, a = row
            if layer != "B":
                continue
            require(kind == "SMD" and drill == 0 and k not in pads, f"bottom record {k}")
            ref, pin = k.split("_")
            pads[k] = dict(ref=ref, pin=int(pin), x=round(x*.0254-101.6, 4),
                           y=round(y*.0254-101.6, 4), net=net, shape=shape,
                           w=round(w*.0254, 5), h=round(h*.0254, 5), drill=0, a=a, back=True)
        validate_pins(pads)
        via = check_copper(pads, z)
    groups = [[p["ref"] for p in d["parts"] if p["group"] == g] for g in range(3)]
    digital = sorted(D1_FIRST - D1_ANALOG - {"J202"})
    require([len(group) for group in groups] == [4, 9, 8] and
            set().union(*groups) == D1_ANALOG - {"J201"} and len(digital) == 13, "stages")
    want = set().union(*groups, digital, {"R205"})
    with (OUT.parents[1] / "BOM" / "四板按位号装配.csv").open(encoding="utf-8-sig", newline="") as f:
        parts = {r["位号"]: [r["值"] or r["厂商型号"], r["立创料号"]] for r in csv.DictReader(f)
                 if r["板号"] == "PCB2" and r["位号"] in want and r["板面"] == "顶面"}
    require(parts.keys() == want and parts["U200"][0] == "MCXA153VLH" and
            all(parts[x][0] == "10kΩ" for x in ("R202", "R203", "R204", "R205")), "part values")
    return dict(digest=ORIGINAL, pads=pads, holes=via, outline=d["outline"], parts=parts,
                mounts=d["mounts"], mcu=MCU, power=POWER, groups=groups+[digital, ["R205"]])


def render():
    data = json.dumps(wiring_data(), ensure_ascii=False, separators=(",", ":")).replace("<", "\\u003c")
    template = TEMPLATE.read_text("utf8")
    require(template.count("@@BOARD@@") == 1, "data placeholder")
    return template.replace("@@BOARD@@", data).encode("utf8")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()
    page = render()
    if args.check:
        require(OUTPUT.read_bytes() == page, "rerun tools/build_pcb2_wiring.py")
    else:
        OUTPUT.write_bytes(page)
    print(f"{OUTPUT.name} {len(page)} bytes | original {ORIGINAL[:12]} | "
          "389 pads · 34 PTH on both sides · 215 vias · 64 MCU pins")


if __name__ == "__main__":
    main()
