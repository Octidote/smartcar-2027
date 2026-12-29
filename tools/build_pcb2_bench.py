"""Build the network-free PCB2 bring-up guide from the actual local fabrication copy.

Plain Python builds the interactive page and staged pick list. Use --pdf with
reportlab and Microsoft YaHei installed to regenerate the printable guide.
"""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import re
import zipfile

from verify_pcb_manufacturing import read_outline, read_round_drills

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
PCB = ROOT / "hardware" / "PCB"
OUT = PCB / "PCB2-单路透光打样"
BOM = ROOT / "hardware" / "BOM" / "PCB2单路模拟首焊.csv"
ORIGINAL = "3546ba2c65a70acb576afc82f7749635e22f9adc5d179a9337652e6c2909b84e"
FILES = ("PCB2首件助手.html", "PCB2分步备料.csv", "PCB2首件卡.pdf")
STAGES = (
    ("A · 先测 PD0", "R201 C5 R1 D1"),
    ("B · 补参考源", "R33 R34 R35 C41 C42 C43 C44 C45 U9"),
    ("C · 补放大器", "R2 R3 R4 C1 C2 C3 C4 U1"),
    ("留空 · 只接线", "J201"),
)
NETS = {
    "R201": "V3V3_D V3V3_A", "C5": "V3V3_A GND", "R1": "PD0 GND",
    "D1": "PD0 V3V3_A NET_2", "J201": "V3V3_D GND",
    "J1": "V3V3_A GND ADC0 ADC1 ADC2 ADC3 ADC4 ADC5 ADC6 ADC7",
    "R33": "V3V3_A REFDIV", "R34": "REFDIV GND", "R35": "REFBUF REF165",
    "C41": "REFDIV GND", "C42": "REF165 GND", "C43": "V3V3_A GND",
    "C44": "V3V3_A GND", "C45": "REF165 GND", "U9": "REFBUF GND REFDIV REFBUF V3V3_A",
    "R2": "BP0 REF165", "R3": "SUM0 OUT0", "R4": "OUT0 ADC0", "C1": "BP0 SUM0",
    "C2": "PD0 BP0", "C3": "BP0 OUT0", "C4": "ADC0 GND",
    "U1": "OUT0 GND REF165 SUM0 V3V3_A",
}
SPECS = {
    "C14663": ("100nF", "0603"), "C15850": ("10uF", "0805"),
    "C16036": ("4.7nF", "0805"), "C21122": ("22nF", "0603"),
    "C21189": ("0Ω", "0603"), "C85979": ("470pF", "0603 C0G"),
    "C95684": ("44.2kΩ", "0603"), "C98220": ("10kΩ", "0603"),
    "C105576": ("2kΩ", "0603"), "C107701": ("22Ω", "0603"),
    "C112310": ("680Ω", "0603"), "C158012": ("B2B-XH-A(LF)(SN)", "XH 2.50 mm"),
    "C3211032": ("VEMD10940F", "侧视"), "C5268455": ("TSV771ILT", "SOT-23-5"),
}
REFERENCE = dict(zip("R201 C5 R1 D1 R33 R34 R35 C41 C42 C43 C44 C45 U9 R2 R3 R4 C1 C2 C3 C4 U1 J201".split(),
                     "C21189 C14663 C98220 C3211032 C98220 C98220 C107701 C14663 C15850 C15850 C14663 C14663 C5268455 C105576 C95684 C112310 C85979 C21122 C85979 C16036 C5268455 C158012".split()))
NOTES = {
    "R201": "跨接数字与模拟 3.3 V。不要焊旁边的 R301。",
    "C5": "100 nF 去耦，靠近 D1 上方。陶瓷电容无极性。",
    "R1": "上端接 PD0，下端接 GND。断电焊细引线，避免探头滑动。",
    "D1": "透镜朝右侧板外。2 脚阴极在上，1 脚阳极在下，3 脚仅固定。核实料袋和实物标记。",
    "J201": "此批不装座。左孔 2 接地，右孔 1 接限流稳压 3.3 V。断电接固定绝缘线或可靠夹具。",
    "J1": "从底部方孔算起，第 2 孔是地，第 3 孔是 ADC0。A 阶段不测 ADC0。无需装排针。",
    "U9": "三脚一排在下，1 脚左下。按标记核实。",
    "C42": "左端 1 测 REF165，右端 2 接地。",
    "C4": "在板心左下方，远离 D1。不要漏焊。",
    "U1": "三脚一排在左，1 脚左上。方向与 U9 不同。",
    "C2": "A 阶段保持空位。C 阶段才接通交流耦合。",
    "R301": "保持空位。这里不是 R201。",
}
def require(ok, message):
    if not ok:
        raise ValueError(message)


def staged_parts():
    parts = {}
    with BOM.open(encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            refs = row["位号"].split("、")
            sku = row["立创料号"]
            value, package = SPECS[sku]
            require(int(row["数量"]) == len(refs) and (row["值"] or row["厂商型号"]) == value,
                    f"Recheck value or quantity for {sku}")
            for ref in refs:
                require(ref not in parts and REFERENCE.get(ref) == sku, f"Recheck {ref} part number")
                parts[ref] = dict(ref=ref, value=value, package=package, sku=sku, model=row["厂商型号"],
                                  note=NOTES.get(ref, ""))
    ordered = [dict(parts[ref], group=i) for i, (_, names) in enumerate(STAGES) for ref in names.split()]
    require(len(ordered) == len(parts) == len(REFERENCE) == 22, "BOM scope changed")
    return ordered


def gerber_flashes(raw):
    """Read axis-aligned rectangular, oblong and circular D03 pad flashes."""
    apertures = {}
    flashes = []
    code = None
    for line in raw.decode("ascii").splitlines():
        ap = re.fullmatch(r"%ADD(\d+)(C|R|O),([0-9.]+)(?:X([0-9.]+))?\*%", line)
        tool = re.fullmatch(r"G54D(\d+)\*", line)
        flash = re.fullmatch(r"G01X(-?\d+)Y(-?\d+)D03\*", line)
        if ap:
            apertures[ap[1]] = (ap[2], float(ap[3]), float(ap[4] or ap[3]))
        if tool:
            code = tool[1]
        if flash and code in apertures:
            flashes.append(((int(flash[1])/1e5, int(flash[2])/1e5), *apertures[code]))
    return flashes


def board_data():
    raw = (OUT / "PCB2.zip").read_bytes()
    require(hashlib.sha256(raw).hexdigest() == ORIGINAL, "Local fabrication copy changed. Recheck board revision.")
    mech = json.loads((PCB / "头部采样板-机械接口.json").read_text(encoding="utf-8-sig"))
    parts = staged_parts()
    with zipfile.ZipFile(io.BytesIO(raw)) as z:
        fp = json.loads(z.read("FlyingProbeTesting.json"))
        require(fp["lengthUnit"] == "mil", "unexpected units")
        edges = read_outline(z.read("Gerber_BoardOutlineLayer.GKO"))
        drills = read_round_drills(z.read("Drill_PTH_Through.DRL"), True)
        mounts = read_round_drills(z.read("Drill_NPTH_Through.DRL"), False)
        flashes = gerber_flashes(z.read("Gerber_TopLayer.GTL"))
    outline = mech["outline"]
    require(len(edges) == len(outline) and all(math.dist((x-101.6, y-101.6), a) <= .0001
            for ((x, y), _), a in zip(edges, outline)), "Outline mismatch")
    require(len(mech["mounts"]) == 4 and all(any(math.dist((x+101.6, y+101.6), xy)<.002 and
            abs(d-mm)<.002 for xy, mm in mounts.items()) for _, x, y, d, _ in mech["mounts"]), "Mounts mismatch")
    window = mech["windows"][0]
    require(window[0]=="D1" and math.dist(window[1:], [36.8267, 0, 0, .5]) < .0001, "Check lens offset")
    pads = {}
    to_mm = lambda v: round(v * .0254, 5)
    for _, name, x, y, layer, kind, net, _, shape, w, h, drill, _, angle in fp["pins"]["rows"]:
        if layer != "T":
            continue
        ref, pin = name.rsplit("_", 1)
        xy = (to_mm(x), to_mm(y))
        pad = dict(ref=ref, pin=int(pin), x=round(xy[0]-101.6, 4), y=round(xy[1]-101.6, 4),
                   net=net, shape=shape, w=to_mm(w), h=to_mm(h), drill=to_mm(drill), a=angle)
        if name in pads:
            require(pads[name] == pad and kind == "DIP", f"Conflicting duplicate {name}")
            continue
        pads[name] = pad
        if ref in NETS:
            require(angle % 90 == 0, f"Check rotation of {name}")
            width, height = (pad["h"], pad["w"]) if angle % 180 else (pad["w"], pad["h"])
            require(any(math.dist(p, xy)<.002 and s==shape and abs(dx-width)<.002 and
                        abs(dy-height)<.002 for p, s, dx, dy in flashes), f"Missing copper flash {name}")
            if drill:
                require(any(math.dist(p, xy)<.002 and abs(d-pad["drill"])<.002
                            for p,d in drills.items()), f"Missing drill {name}")
    for ref, net in NETS.items():
        pins = [p for p in pads.values() if p["ref"] == ref]
        require(len(pins)==len(net.split()) and all(pads[f"{ref}_{i}"]["net"]==v
                for i,v in enumerate(net.split(),1)), f"Unexpected {ref} wiring")
    def at(name, x, y):
        p = pads[name]
        require(math.dist((p["x"], p["y"]), (x, y)) < .012, f"{name} map changed")
    for row in (("J201_1", 5.25,10.6), ("J201_2",2.75,10.6), ("D1_1",35.826,-1.75),
                ("D1_2",35.826,1.75), ("R1_1",32.995,-2.879), ("J1_1",16,-9.75),
                ("J1_2",16,-7.25), ("J1_3",16,-4.75), ("U1_1",26.55,.85),
                ("U9_1",1.05,-.25), ("C42_1",6.96,.6), ("C4_1",-11.23,-10.68)):
        at(*row)
    return dict(revision=ORIGINAL, outline=outline, mounts=mech["mounts"], window=window,
                parts=parts, notes=NOTES, stages=[x for x,_ in STAGES], pads=list(pads.values()),
                checked=sum(p["ref"] in NETS for p in pads.values()))


def render(data):
    html = (TOOLS / "pcb2_bench.html.in").read_text(encoding="utf-8")
    for key, val in (("@@DATA@@", json.dumps(data, ensure_ascii=False, separators=(",",":")).replace("<","\\u003c")),
                     ("@@LOGIC@@", (TOOLS / "pcb2_bench.js").read_text(encoding="utf-8")),
                     ("@@SCOPE@@", (TOOLS / "pcb2_scope.js").read_text(encoding="utf-8")),
                     ("@@RECORDS@@", (TOOLS / "pcb2_records.js").read_text(encoding="utf-8")),
                     ("@@SCOPE_UI@@", (TOOLS / "pcb2_scope_ui.js").read_text(encoding="utf-8")),
                     ("@@UI@@", (TOOLS / "pcb2_bench_ui.js").read_text(encoding="utf-8"))):
        require(html.count(key)==1, f"Template missing {key}")
        html = html.replace(key,val)
    out = io.StringIO(newline="")
    csvout = csv.writer(out, lineterminator="\n")
    csvout.writerow(["阶段（每阶段新增）","位号","值或型号","封装","每板新增数量","立创料号","厂商型号","备注"])
    for p in data["parts"]:
        qty = 0 if p["ref"] == "J201" else 1
        csvout.writerow([data["stages"][p["group"]],p["ref"],p["value"],p["package"],qty,p["sku"],p["model"],p["note"]])
    return {FILES[0]:html.encode("utf-8"), FILES[1]:out.getvalue().encode("utf-8-sig")}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pdf", action="store_true", help="also render the printable A4 guide")
    ap.add_argument("--check", action="store_true", help="check generated content without writing")
    args = ap.parse_args()
    data = board_data()
    artifacts = render(data)
    if args.pdf:
        from pcb2_bench_card import make_card
        artifacts[FILES[2]] = make_card(data)
    for name, blob in artifacts.items():
        path = OUT / name
        if args.check:
            require(path.read_bytes()==blob, f"Rebuild {name}")
        else:
            path.write_bytes(blob)
    print(f"PCB2: {data['checked']} copper pads verified, {len(data['outline'])} outline vertices, "
          f"{len(data['parts'])} placements, {len(artifacts)} artifacts {'checked' if args.check else 'built'}.")


if __name__ == "__main__":
    main()
