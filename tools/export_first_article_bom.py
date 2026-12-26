"""Build staged assembly and consolidated part lists from a local EasyEDA Pro .epro2 export."""

import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
import re
from zipfile import BadZipFile, ZipFile


D1_FIRST = frozenset("""
C1 C2 C3 C4 C5 C41 C42 C43 C44 C45 C201 C202 C203 C204 C205 C206 C207 C208 C209
D1 J201 J202 R1 R2 R3 R4 R33 R34 R35 R201 R202 R203 R204 U1 U9 U200
""".split())
D1_ANALOG = frozenset("""
C1 C2 C3 C4 C5 C41 C42 C43 C44 C45 D1 J201 R1 R2 R3 R4 R33 R34 R35 R201 U1 U9
""".split())
OTHER_CHANNELS = frozenset(
    [f"{prefix}{index}" for prefix in ("D", "U") for index in range(2, 9)]
    + [f"R{index}" for index in range(5, 33)]
    + [f"C{index}" for index in range(6, 41)]
)
HEAD_POWER = frozenset("C301 C302 C303 C304 C305 J301 L301 Q301 R301 R302 R303 U301".split())
HEAD_RADIO = frozenset(("J203", "R205", "R206"))
BASE_BOARDS = {"PCB1", "PCB2", "PCB3"}
ENCODER_BOARD = "PCB4"
ENCODER_PHASE = "PCB4编码器转接"
BODY_BENCH_PHASES = ("PCB1台架", "PCB3台架")
# Dedicated IMU pins, pull-ups and decoupling, verified on PCB1's flying-probe
# nets. Keep U3 and all parts used by the shared 3.3 V rail in the interlock build.
PCB1_IMU_ONLY = frozenset(("U2", "C9", "C10", "R6", "R7", "J106"))
PCB1_SHOPPING_COLUMNS = ("立创料号", "厂商型号", "值", "单板最低数量", "位号", "料号查询")
PHASE_COLUMNS = (
    "PCB2单路", "PCB1台架", "PCB3台架", "PCB2其余七路", "PCB2电池供电", "PCB2无线预留", "按需空焊",
)
DETAIL_COLUMNS = ("板号", "位号", "板面", "阶段", "立创料号", "厂商型号", "值", "封装", "说明")
REF = re.compile(r"([A-Z]+)(\d+)")


def staged_assembly(board, ref):
    if board == "PCB1":
        return "PCB1台架", ""
    if board == "PCB3":
        if ref in {"C412", "C417"}:
            return "按需空焊", "IPROPI可选滤波，先测波形"
        return "PCB3台架", ""
    if board == ENCODER_BOARD:
        return ENCODER_PHASE, "确认电机编码器电平后装配，J503与PCB3 J402不可互换" if ref == "J503" else ""
    if ref in D1_FIRST:
        return "PCB2单路", ""
    if ref in OTHER_CHANNELS:
        return "PCB2其余七路", ""
    if ref in HEAD_POWER:
        return "PCB2电池供电", "R301安装前停用J201外供" if ref == "R301" else ""
    if ref in HEAD_RADIO:
        return "PCB2无线预留", "准用模块确认后再接入"
    if ref == "J1":
        return "按需空焊", "只作测量口，可直接用探头"
    raise ValueError(f"PCB2 {ref} needs an assembly stage")


def load_documents(path, board_records=(), footprint_records=()):
    documents = {}
    current = None
    with ZipFile(path) as archive:
        entries = [name for name in archive.namelist() if name.endswith(".epru")]
        if len(entries) != 1:
            raise ValueError("Expected one EPRU design in the EasyEDA Pro export")
        with archive.open(entries[0]) as design:
            for raw in design:
                header, sep, payload = raw.decode("utf-8-sig").partition("||")
                if not sep:
                    continue
                event = json.loads(header)
                payload = payload.strip().removesuffix("|")
                kind = event["type"]
                if kind == "DOCHEAD":
                    info = json.loads(payload)
                    key = (info["docType"], info["uuid"])
                    current = documents.setdefault(key, {}) if key[0] in ("PCB", "DEVICE", "FOOTPRINT") else None
                elif current is not None and (kind in ("META", "ATTR", "COMPONENT") or
                                              kind in board_records and info["docType"] == "PCB" or
                                              kind in footprint_records and info["docType"] == "FOOTPRINT"):
                    key = (kind, event["id"])
                    ticket = event.get("ticket", 0)
                    if key not in current or ticket >= current[key][0]:
                        current[key] = (ticket, json.loads(payload) if payload else None)
    return {key: {event: body for event, (_, body) in records.items() if body is not None}
            for key, records in documents.items()}


def assembly_rows(documents):
    board_names = set()
    rows = []
    for (kind, _), records in documents.items():
        if kind != "PCB":
            continue
        board = records[("META", "META")]["title"]
        if board not in BASE_BOARDS | {ENCODER_BOARD} or board in board_names:
            raise ValueError(f"Unexpected or repeated PCB title {board}")
        board_names.add(board)
        components = defaultdict(dict)
        for (record, _), body in records.items():
            if record == "ATTR" and body["key"] in {"Device", "Footprint", "Designator"}:
                components[body["parentId"]][body["key"]] = body["value"]
        refs = set()
        for (record, identifier), body in records.items():
            if record != "COMPONENT":
                continue
            part = components[identifier]
            ref = part["Designator"]
            key = REF.fullmatch(ref)
            if not key or ref in refs:
                raise ValueError(f"Invalid or repeated designator {board} {ref}")
            refs.add(ref)
            device = documents[("DEVICE", part["Device"])][("META", "META")]["attributes"]
            footprint = documents[("FOOTPRINT", part["Footprint"])][("META", "META")]["title"]
            supplier = device.get("Supplier Part", "")
            if not re.fullmatch(r"C\d+", supplier) or not device.get("Manufacturer Part"):
                raise ValueError(f"Missing orderable part data for {board} {ref}")
            side = {1: "顶面", 2: "背面"}[body["layerId"]]
            phase, note = staged_assembly(board, ref)
            rows.append((board, ref, side, phase, supplier, device["Manufacturer Part"],
                         device.get("Value") or "", footprint, note))
        if not refs:
            raise ValueError(f"{board} has no assembled parts")
    if not BASE_BOARDS <= board_names:
        raise ValueError("Expected PCB1, PCB2 and PCB3 in the same export; PCB4 is optional")
    return sorted(rows, key=lambda row: (row[0], REF.fullmatch(row[1])[1], int(REF.fullmatch(row[1])[2])))


def purchase_rows(rows, phase_columns=PHASE_COLUMNS):
    parts = defaultdict(list)
    for row in rows:
        parts[row[4]].append(row)
    for supplier, references in sorted(parts.items(), key=lambda pair: int(pair[0][1:])):
        phases = Counter(row[3] for row in references)
        models = {row[5] for row in references}
        if len(models) != 1:
            raise ValueError(f"{supplier} has inconsistent manufacturer parts {sorted(models)}")
        values = sorted({row[6] for row in references if row[6]})
        yield (supplier, references[0][5], "/".join(values), *(phases[phase] for phase in phase_columns),
               len(references) - phases["按需空焊"], f"https://www.lcsc.com/product-detail/{supplier}.html")


def save_csv(path, columns, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(columns)
        writer.writerows(rows)


def d1_analog_rows(detail):
    selected = [row for row in detail if row[0] == "PCB2" and row[1] in D1_ANALOG]
    if {row[1] for row in selected} != D1_ANALOG or any(row[3] != "PCB2单路" for row in selected):
        raise ValueError("Review the PCB2 D1 analog-only assembly against the changed design")
    refs_by_supplier = defaultdict(list)
    for row in selected:
        refs_by_supplier[row[4]].append(row[1])
    for supplier, model, value, _, quantity, url in purchase_rows(selected, ("PCB2单路",)):
        yield (supplier, model, value, quantity, "、".join(refs_by_supplier[supplier]), url)


def pcb1_shopping_rows(detail, *, interlock_only=False):
    selected = [row for row in detail if row[0] == "PCB1" and row[3] == "PCB1台架"]
    if interlock_only:
        if not PCB1_IMU_ONLY <= {row[1] for row in selected}:
            raise ValueError("Review the PCB1 interlock-only assembly against the changed design")
        selected = [row for row in selected if row[1] not in PCB1_IMU_ONLY]
    references = defaultdict(list)
    for row in selected:
        references[row[4]].append(row[1])
    for supplier, model, value, _, quantity, url in purchase_rows(selected, ("PCB1台架",)):
        yield (supplier, model, value, quantity, "、".join(references[supplier]), url)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", type=Path, help="Native EasyEDA Pro portable .epro2 file")
    parser.add_argument("--out", type=Path, required=True)
    scope = parser.add_mutually_exclusive_group()
    scope.add_argument("--head-d1-analog", action="store_true",
                       help="Export only the PCB2 analog bring-up BOM, without MCU or debug connector")
    scope.add_argument("--body-bench", action="store_true",
                       help="Export the PCB1 interlock and PCB3 motor bench BOM, with per-board quantities")
    scope.add_argument("--pcb1-shopping", action="store_true",
                       help="Export only PCB1 quantities and designators for first-round shopping")
    scope.add_argument("--pcb1-interlock-only", action="store_true",
                       help="Export PCB1 power and hardware interlock without the six IMU-only positions")
    args = parser.parse_args()
    try:
        detail = assembly_rows(load_documents(args.export))
        if args.head_d1_analog:
            rows = list(d1_analog_rows(detail))
            args.out.mkdir(parents=True, exist_ok=True)
            save_csv(args.out / "PCB2单路模拟首焊.csv", ("立创料号", "厂商型号", "值", "数量", "位号", "料号查询"), rows)
            print(f"{sum(row[3] for row in rows)} positions, {len(rows)} supplier IDs")
            return
        if args.body_bench:
            selected = [row for row in detail if row[3] in BODY_BENCH_PHASES]
            rows = list(purchase_rows(selected, BODY_BENCH_PHASES))
            args.out.mkdir(parents=True, exist_ok=True)
            save_csv(args.out / "壳内台架备料.csv", ("立创料号", "厂商型号", "值", *BODY_BENCH_PHASES,
                                                 "合计", "料号查询"), rows)
            print(f"{len(selected)} positions, {len(rows)} supplier IDs")
            return
        if args.pcb1_shopping or args.pcb1_interlock_only:
            rows = list(pcb1_shopping_rows(detail, interlock_only=args.pcb1_interlock_only))
            args.out.mkdir(parents=True, exist_ok=True)
            filename = "PCB1无IMU联锁采购.csv" if args.pcb1_interlock_only else "PCB1首批采购.csv"
            save_csv(args.out / filename, PCB1_SHOPPING_COLUMNS, rows)
            print(f"{sum(row[3] for row in rows)} positions, {len(rows)} supplier IDs")
            return
        four_boards = any(row[0] == ENCODER_BOARD for row in detail)
        prefix = "四板" if four_boards else "三板"
        phase_columns = (*PHASE_COLUMNS[:-1], ENCODER_PHASE, PHASE_COLUMNS[-1]) if four_boards else PHASE_COLUMNS
        consolidated = list(purchase_rows(detail, phase_columns))
        args.out.mkdir(parents=True, exist_ok=True)
        save_csv(args.out / f"{prefix}按位号装配.csv", DETAIL_COLUMNS, detail)
        save_csv(args.out / f"{prefix}按料号备料.csv", ("立创料号", "厂商型号", "值", *phase_columns,
                                                "合计含后续且不含空焊", "料号查询"), consolidated)
    except (BadZipFile, OSError, ValueError, KeyError) as error:
        parser.exit(1, f"BOM export failed: {error}\n")
    counts = Counter(row[3] for row in detail)
    for phase in phase_columns:
        print(f"{phase} {counts[phase]}")
    print(f"{len(detail)} positions, {len(consolidated)} supplier IDs")


if __name__ == "__main__":
    main()
