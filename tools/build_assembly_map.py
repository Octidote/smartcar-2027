"""Render an offline double-sided locator from the verified manufacturing pair."""
import argparse
import csv
from io import StringIO
import json
from pathlib import Path
import re

from board_artwork import require
from board_fit import CONNECTORS, REPORT, pin_labels
from board_geometry import FOLDER
from interlock_boards import C_CONNECTORS, NEW, REWIRED, REV, variants
from build_pcb2_bench import STAGES, NOTES


TOOLS = Path(__file__).resolve().parent
PAGE = FOLDER / "四板焊点查找.html"
CHANGES = FOLDER / "位号调整与接口.csv"
COLUMNS = ("板号", "位号", "板面", "型号", "立创料号", "旧X_mm", "旧Y_mm", "旧角度", "新X_mm", "新Y_mm",
           "新角度", "位移_mm", "变更", "背面脚序", "网络序列")
PHASES = {ref: title[0] for title, refs in STAGES[:3] for ref in refs.split()}
EXTRA = {
    ("PCB1", "J1"): "主板供电。1 接 VBAT_IN，2 接地。不要按 PCB3 的 XT30 脚序接。",
    ("PCB1", "J101"): "主控联锁接口。与 PCB3 J402 外形相同，线序不同。",
    ("PCB1", "J104"): "对应 PCB3 J403。先核对两端编号，再逐芯测通断。",
    ("PCB1", "D201"): "单向肖特基。1 为阴极，接 VBAT_PROT。",
    ("PCB1", "D203"): "单向肖特基。1 为阴极，接 VBAT_PROT。",
    ("PCB1", "D202"): "双向 TVS，与相邻单向肖特基分开核对料袋。",
    ("PCB1", "U102"): "9 脚为裸露接地焊盘。需可靠焊接，无法靠侧面目检确认。",
    ("PCB2", "R301"): "台架外供期间留空。切勿误当成 R201。",
    ("PCB2", "J301"): "电池支路。首测留空，不接电池。",
    ("PCB2", "J203"): "无线接口。首测全部留空，勿把线接到 J202。",
    ("PCB2", "J202"): "调试接口。首测留空。1 为电平参考，7 为 TX，8 为 RX。",
    ("PCB3", "C401"): "有极性。1 是 DRV_VM，2 是 PGND。按实物负极带和数据手册复核。",
    ("PCB3", "D401"): "稳压二极管。1 为阴极，接 DRV_VM。",
    ("PCB3", "D402"): "双向 TVS。请核对完整型号后缀。",
    ("PCB3", "J401"): "XT30UPB-M。1 是 PGND，2 是 DRV_PACK。用未接电池的线束测通断，确认正负。",
    ("PCB3", "J402"): "功率控制。7 至 9 悬空。勿插 PCB1 J101 或 PCB4 J503 的线。",
    ("PCB3", "J403"): "对应 PCB1 J104，1 地，2 左许可，3 右许可，4 故障。",
    ("PCB4", "J503"): "PH-10 编码器回传。2 和 3 是两路不同电压，不可互接。",
}


C_HINT = {
    "J101": "第 10 脚 EC 是输入。只接 PCB3 C 的 J402-7。第 8、9 脚留空，切勿接到主控电源。",
    "J402": "第 7 脚 EC 只回 PCB1 C 的 J101-10。3、5 是左右 B，8、9 是左右 A，10 留空。",
    "U106": "双路施密特反相器。1 脚看 EC，3 脚看延时电容 C108。留意 1 脚方向。",
    "U107": "双路开漏缓冲。4 脚接 FAULT_N，6 脚经 R115 放电。与 U106 不能互换。",
    "U404": "先合并左右许可，再看电源良好。3 脚是两路 nSLEEP 的共同命令。",
    "U407": "左右许可和 PG 的施密特缓冲。R412、R413 必须各自接到 PGND。",
    "U408": "左侧 PWM 和 A、B 两根方向线。换向前关 PWM。",
    "U409": "右侧 PWM 和 A、B 两根方向线。换向前关 PWM。",
    "R414": "BOTH_ON 经 220 Ω 送至 EC。EC 只反馈共同命令。",
    "R415": "PG_FAST 经 220 Ω 送至 J402-6。台架接收端另加下拉。",
}


def ref_order(name):
    return re.sub(r"\d+", lambda m: m[0].zfill(5), name)


def points(poly):
    return " ".join(f"{x:.4f},{-y:.4f}" for x, y in list(poly.exterior.coords)[:-1])


def position(coords):
    x, y, angle = coords
    return [round(x, 4), round(y, 4), angle]


def pin_info(pad, mark):
    return {"id": pad.key, "ref": pad.ref, "pin": pad.key.split("_", 1)[1], "net": pad.net,
            "mark": mark, "x": round(pad.pos[0], 4), "y": round(pad.pos[1], 4),
            "hole": round(pad.bore, 4), "shape": points(pad.shape)}


def pair_data(original, revised, interlock, report, writer):
    import math
    name = revised.name
    result = {}
    linked = set(NEW.get(name, {})) | {k.split('_')[0] for k in REWIRED.get(name, {})}
    old = report["archived"]
    clashes = old["case_to_case"]["overlaps"] + old["case_to_other_pad"]["overlaps"]
    hazards = [k for d, k, _ in old["bores_within_0.13mm"] if d < 0]
    for code, board in (("A", original), ("B", revised), ("C", interlock)):
        pins = pin_labels(board, C_CONNECTORS if code == "C" else CONNECTORS) if code != "A" else {}
        items = {}
        for ref in sorted(board.positions, key=ref_order):
            desc = board.description[ref]
            hint = EXTRA.get((name, ref), "")
            stage = ""
            if name == "PCB2":
                if not hint:
                    hint = NOTES.get(ref, "")
                if ref.startswith("D"):
                    hint = "侧视管。透镜朝外。2 脚是 K，接 V3V3_A。3 脚仅固定，按实物和资料复核。"
                if code != "A" and ref == "J201":
                    hint = "仅作 3.3 V 数字外供。1 为 V3V3_D，2 接地。外供时 R301 必须断开。"
                stage = PHASES.get(ref, "")
            changed = ref in report["moved"]
            if code == "C":
                changed = ref in revised.positions and revised.positions[ref] != board.positions[ref]
                hint = C_HINT.get(ref, hint) if name in ("PCB1", "PCB3") else hint
            if code != "A" and ref in ("R201", "C4", "C42", "C5", "R1", "U1", "U9"):
                hint = ""  # bench descriptions are specific to the ordered board
            hazards_here = []
            if code == "A":
                for left, right in clashes:
                    if ref in (left, right.partition("_")[0]):
                        hazards_here.append(f"{left} 与 {right.replace('_', '·')}")
                hazards_here += [f"{k.replace('_', '·')} 邻过孔" for k in hazards if k.startswith(ref+"_")]
            items[ref] = {"id": ref, "side": board.side[ref], "code": desc["立创料号"], "model": desc["厂商型号"],
                          "value": desc["值"], "stock": desc["封装"], "phase": stage, "memo": hint,
                          "moved": changed, "visible": ref in board.visible, "risk": hazards_here,
                          "pos": position(board.positions[ref]), "shape": points(board.bodies[ref])}
            if code == "C":
                items[ref]["linked"] = ref in linked
            if code == "B" and (changed or ref.startswith("J")):
                prev = position(original.positions[ref])
                current = position(revised.positions[ref])
                writer.writerow([name, ref, desc["板面"], desc["厂商型号"], desc["立创料号"], *prev, *current,
                                 round(math.dist(prev[:2], current[:2]), 4), "调整" if changed else "位置不变",
                                 *CONNECTORS[name].get(ref, ("", ""))])
        if name == "PCB1":
            for p in board.pads.values():
                if p.ref == "TPJLC":
                    ref = p.key.split("_")[1]
                    changed = board.pads[p.key].pos != revised.pads[p.key].pos if code == "C" else revised.pads[p.key].pos != original.pads[p.key].pos
                    items[ref] = {"id": ref, "side": 1, "code": "", "model": "测试点", "value": p.net,
                                  "stock": "", "phase": "", "memo": "裸铜测点，定位后核对网络。",
                                  "moved": changed, "visible": False, "risk": [], "pos": position((*p.pos, 0)),
                                  "shape": points(p.shape)}
                    if code == "B" and changed:
                        prev = position((*original.pads[p.key].pos, 0))
                        writer.writerow([name, ref, "顶面", "测试点", "", *prev, *items[ref]["pos"],
                                         round(math.dist(prev[:2], items[ref]["pos"][:2]), 4), "调整", "", p.net])
        pads = []
        for key, pad in board.pads.items():
            data = pin_info(pad, pins.get(key, ""))
            if pad.ref == "TPJLC":
                data.update(ref=data["pin"], pin="测")
            if name == "PCB2" and pad.ref.startswith("D"):
                data["mark"] = {"1": "A", "2": "K", "3": "固定"}[data["pin"]]
            if name == "PCB3" and pad.ref == "C401":
                data["mark"] = "＋" if data["pin"] == "1" else "−"
            pads.append(data)
        result[code] = {
            "revision": REV[name] if code == "C" else code,
            "items": items, "pads": pads, "edge": points(board.outline),
            "bounds": [round(x, 4) for x in board.outline.bounds],
            "vias": [[round(x, 4), round(y, 4), round(v.bore, 4)] for v in board.vias.values() for x,y in (v.pos,)],
            "mounts": [[k, *[round(v, 4) for v in pos], round(d, 3)] for k,(pos,d) in board.mounts.items()],
        }
    return result


def render():
    report = json.loads(REPORT.read_text("utf8"))["boards"]
    output = StringIO(newline="")
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow(COLUMNS)
    payload = {b.name: pair_data(a, b, c, report[b.name], writer) for a, b, c in variants()}
    template = (TOOLS / "assembly_map.html.in").read_text("utf8")
    code = (TOOLS / "assembly_map.js").read_text("utf8")
    src = json.dumps(payload, ensure_ascii=False, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    require(template.count("/*DATA*/") == template.count("/*CODE*/") == 1, "Invalid template")
    return {PAGE: template.replace("/*CODE*/", code).replace("/*DATA*/", src), CHANGES: "\ufeff" + output.getvalue()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    for path, content in render().items():
        if args.check:
            require(path.read_text("utf8") == content, f"Stale output {path}")
        else:
            path.write_text(content, "utf8", newline="\n")
        print(path.name, len(content))


if __name__ == "__main__":
    main()
