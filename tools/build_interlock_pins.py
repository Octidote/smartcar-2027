"""Revision C connectors, FRDM mapping and detached cable checks. No power or board order."""
import argparse
import csv
from hashlib import sha256
from io import StringIO
import json
import re

import build_rt1186_pins as pins
from build_rt1186_pins import require
from check_harness_continuity import C_HARNESS, C_ECHO, FIELDS, checks

FOLDER = pins.PCB/"断线联锁修订"
TITLE = "C版RT1186接点核对"
EXTRA = [
    ["LEFT_A", "PCB3", "J402-8", "LEFT_A", "输出", "GPIO_EMC_B1_09", "GPIO2_IO09", "J3-1"],
    ["RIGHT_A", "PCB3", "J402-9", "RIGHT_A", "输出", "GPIO_EMC_B1_10", "GPIO2_IO10", "J3-2"],
]
LABELS = {"DIR_L": "LEFT_B", "DIR_R": "RIGHT_B"}


def c_model(nets, body, sdk=None):
    with pins.OLD.open(encoding="utf-8-sig", newline="") as src:
        serial = list(csv.reader(src))[1:]
    model = pins.collect(nets, serial, body, pins.RADIO.read_text("utf8"), sdk)
    for name, board, pin, net, _, pad, mux, contact in EXTRA:
        require(nets[board][pin] == net, f"C direction net {pin}")
        digit = int(contact[-1])
        require(contact in ("J3-1", "J3-2") and pad == f"GPIO_EMC_B1_{8+digit:02d}" and
                mux == f"GPIO2_IO{8+digit:02d}", "QSG J3 pin assignment")
        macro = f"IOMUXC_{pad}_{mux}"
        require(f"IOMUXC_SetPinMux({macro}, 0u);" in body and
                f"{name}_PIN = {8+digit}," in body and f"RGPIO_PinInit(RGPIO2, {name}_PIN, &low);" in body,
                f"Missing low initialization {name}")
        if sdk is not None:
            require(re.search(r"^#define\s+" + macro + r"\s", sdk, re.M), f"Unknown SDK function {macro}")
    legs = {s:t for s, t, expected in checks(C_HARNESS) if expected == "closed"}
    require(legs[C_ECHO[0]] == C_ECHO[1] and len(legs) == len(set(legs.values())) == 16,
            "C harness count or echo")
    for c in C_ECHO:
        board, pin = c.split()
        require(nets[board][pin] == "EN_ECHO", "Wrong revision on echo")
    require(nets["PCB3"]["R415-2"] == nets["PCB3"]["J402-6"] == "NET_1", "Power good series path")
    for mode in ("wireless", "uart"):
        rows = model[mode]
        rows[17:17] = [r.copy() for r in EXTRA]
        for r in rows:
            r[0] = LABELS.get(r[0], r[0])
            if r[2].startswith(("J101-", "J402-")):
                require(legs[f"{r[1]} {r[2]}"] == "FRDM "+r[7], f"Harness disagrees on {r[2]}")
        for column in (0, 5, 7):
            require(len({r[column] for r in rows}) == len(rows), "Duplicate signal, pad or pin")
    require(len(model["wireless"]) == 24 and len(model["uart"]) == 20, "Incorrect fixture count")
    require(len({r[7] for mode in ("wireless", "uart") for r in model[mode]}) == 25, "Unexpected GPIO union")
    model.update(headers=pins.COLUMNS, revision="C")
    model["id"] = sha256(json.dumps(model, sort_keys=True).encode()).hexdigest()
    return model


def model(sdk=False):
    return c_model({f"PCB{i}": pins.probe(FOLDER/f"PCB{i}.zip") for i in range(1, 5)},
                   pins.sources(), pins.SDK.read_text("utf8") if sdk else None)


def sheet(header, rows):
    out = StringIO(newline="")
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(header)
    writer.writerows(rows)
    return "\ufeff"+out.getvalue()


def outputs(sdk=False):
    m = model(sdk)
    yield FOLDER/"C版RT1186无线接口清单.csv", sheet(pins.COLUMNS, ([*r, *[""]*6] for r in m["wireless"]))
    yield FOLDER/"C版J101与J402空线束.csv", sheet(FIELDS, ((*r, "") for r in checks(C_HARNESS)))
    page = (pins.TOOLS/"rt1186_pins.html.in").read_text("utf8")
    for old, new in [
        ("RT1186 接点核对", "C 版 RT1186 接点核对"),
        ("17 路共用", "19 路共用"), ("22 路", "24 路"), ("18 路", "20 路"),
        ("'RT1186-'", "'C-RT1186-'"),
        ('href="../结构/装配透视.html"', 'href="../../结构/装配透视.html#fitC-echo"'),
        ('href="发车与硬件关断.md"', 'href="README.md"'),
        ('href="头部光电前端.md"', 'href="../头部光电前端.md"'),
        ('<p id="status"', '<section style="background:#fff1da;color:#713212"><strong>只对应 PCB1 C 和 PCB3 C。'
         '禁止套用 A/B 版线束。</strong><br>J402-7 只到 J101-10，两个 EC 都不接主控。'
         'J402 的 8、9 是左右 A，3、5 是左右 B。换向先撤 PWM。'
         '板子尚未通过实物联锁试验，电机、电池和功率线保持断开。'
         ' <a href="README.md">看针序和检查步骤</a></section>\n<p id="status"'),
        ("@@DATA@@", json.dumps(m, ensure_ascii=False).replace("<", "\\u003c")),
        ("@@SCRIPT@@", (pins.TOOLS/"rt1186_pins.js").read_text("utf8")), ("@@QSG@@", pins.QSG)
    ]:
        require(old in page, f"Missing template token {old}")
        page = page.replace(old, new)
    yield FOLDER/(TITLE+".html"), page


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", action="store_true")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    for path, content in outputs(args.sdk):
        if not args.check:
            path.write_text(content, "utf8", newline="\n")
        require(path.read_text("utf8") == content, "Stale "+path.name)
    print("C | 19 common plus 5 body radio, 20 UART bench, 1 independent echo, 205 harness pairs")
