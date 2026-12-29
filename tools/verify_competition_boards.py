"""Check the four reserve PCBs, or one dated export BEFORE JLC's manual QR overlay.

No graphical overlay, board delivery, functional test or race approval is inferred.
"""
import argparse
from datetime import date, datetime, timedelta, timezone
from hashlib import sha256
import json
from pathlib import Path
import re
from zipfile import BadZipFile

import verify_pcb_manufacturing as pcb

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT / "hardware/PCB/赛用标识审查"
YEAR_GERBER = {
    pcb.COPPER: "2b9d190878c2ad5c0debb3dc37e5d0cb0bb0f8ac8984c90fcda9e3833d266033",
    pcb.MASK: "80a7c76942d939a68e443e460976d62c7092a976f7a8cf6521638ba51f163171",
}
MARKS = ("温州大学", "硅基彼岸", "2027")


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read_checked(path, expected):
    data = path.read_bytes()
    require(sha256(data).hexdigest() == expected, f"Changed review file: {path.name}")
    return data


def check_marks(records, day=None):
    text = [r for (kind, _), r in records.items() if kind == "STRING" and r["layerId"] in (1, 5)]
    for tag in (*MARKS, *((day,) if day else ())):
        pairs = []
        for layer in (1, 5):
            matches = [m for m in text if m["text"] == tag and m["layerId"] == layer]
            require(len(matches) == 1, f"Missing or duplicate {tag} on layer {layer}")
            mark = matches[0]
            require(not mark["mirror"] and not mark["reverse"], f"Reversed mark {tag}")
            pairs.append(tuple(mark[k] for k in ("x", "y", "fontFamily", "fontSize", "angle",
                                                 "strokeWidth", "origin", "bold", "italic")))
        require(pairs[0] == pairs[1], f"Copper/mask mismatch: {tag}")
    require(len(text) == (8 if day else 6), "Unexpected text on copper or mask")


def check_date(day, trial=False):
    require(isinstance(day, str) and re.fullmatch(r"20[0-9]{6}", day), "Use YYYYMMDD")
    actual = date.fromisoformat(day[:4] + "-" + day[4:6] + "-" + day[6:])
    if trial:
        require(day == pcb.TRIAL_DATE, "Use the designated test date only for this dry run")
    else:
        today = datetime.now(timezone(timedelta(hours=8))).date()
        require(date(2026, 12, 1) < actual <= today, "Check season, production date or test placeholder")


def documents(path):
    return pcb.load_documents(path, board_records=pcb.BOARD_LAYOUT, footprint_records=pcb.FOOTPRINT_LAYOUT)


def same_layers(reference, candidate, allowed):
    require(reference.keys() == candidate.keys(), "File or layer list differs")
    for key in sorted(reference.keys() - set(allowed)):
        if reference[key] == candidate[key]:
            continue
        require(key != "FlyingProbeTesting.json" and pcb.canonical(reference[key]) == pcb.canonical(candidate[key]),
                f"Unexpected change: {key}")


def check_year_gerber(layers):
    for layer, digest in YEAR_GERBER.items():
        normalized = "\n".join(pcb.canonical(layers[layer])).encode("ascii")
        require(sha256(normalized).hexdigest() == digest, f"PCB4 year or pour differs on {layer}")


def check_dated(board, source, gerber, day, trial, reference, layouts, assembly):
    check_date(day, trial)
    uuid, _, center, angle = pcb.BOARDS[board]
    raw = gerber.read_bytes()
    current = pcb.read_gerbers(raw)
    same_layers(reference, current, {pcb.COPPER, pcb.MASK})
    data = documents(source)
    pcb.verify_assembly(assembly, data)
    check_marks(data["PCB", uuid], day)
    pcb.verify_source(data["PCB", uuid], day, center, angle)
    pcb.verify_layout(layouts, data, board, uuid, day)
    copper = pcb.date_geometry(reference[pcb.COPPER], current[pcb.COPPER], center, angle, board == "PCB4")
    opening = pcb.date_geometry(reference[pcb.MASK], current[pcb.MASK], center, angle, False)
    require(copper == opening, "Date copper and opening differ")
    pcb.verify_date_digits(copper, day, angle)
    return {"board": board, "date": day, "gerber_sha256": sha256(raw).hexdigest(),
            "mode": "test_only" if trial else "before_service_qr", "date_verified": True}


def audit(folder=FOLDER, previous=None, dated=None):
    meta = json.loads((folder / "审查基线.json").read_text(encoding="utf-8"))
    expected = {meta["project"], meta["portable"], *(b + ".zip" for b in pcb.BOARDS)}
    require(meta["review_only"] is True and expected == meta["files"].keys(), "Review list is incomplete")
    require(all(Path(name).name == name for name in expected), "Unexpected filename")
    files = {name: read_checked(folder / name, digest) for name, digest in meta["files"].items()}
    assembly = pcb.read_assembly_bom((ROOT / pcb.ASSEMBLY_BOM).read_bytes())
    layouts = json.loads((ROOT / pcb.LAYOUT_BASELINE).read_text(encoding="utf-8"))
    require(set(meta["pcb4_unmarked"]) == {"STRING", "POURED"}, "Unexpected PCB4 baseline override")
    layouts["unmarked"]["PCB4"].update(meta["pcb4_unmarked"])
    layouts["pcb4_date_cutout"]["POURED"] = meta["pcb4_date_poured"]
    docs = documents(folder / meta["portable"])
    positions = pcb.verify_assembly(assembly, docs)
    archived = {b: f"hardware/PCB/Gerber核对/{b}.zip" for b in pcb.BOARDS}
    old = pcb.baseline_payloads(previous, archived.values()) if previous else None
    results = {}
    report = {"stage": "reserve", "competition_cleared": False, "service_qr": "unchecked",
              "physical_test": "pending", "boards": results}
    for board, (uuid, qr, _, _) in pcb.BOARDS.items():
        try:
            check_marks(docs["PCB", uuid])
            pcb.verify_layout(layouts, docs, board, uuid, None)
            native = pcb.read_gerbers(files[board + ".zip"])
            stats = pcb.inspect_baseline_board(board, native, assembly)
            if board == "PCB4":
                check_year_gerber(native)
            if old is not None:
                same_layers(pcb.read_gerbers(old[archived[board]]), native, YEAR_GERBER if board == "PCB4" else ())
            edges = pcb.read_outline(native[pcb.OUTLINE])
            x, y = zip(*(a for a, _ in edges), strict=True)
            results[board] = {"positions": positions[board], "copper_and_mask": list(MARKS),
                              "copper_layers": stats["copper_layers"], "pads": stats["flying_probe"]["pad_records"],
                              "qr_center_from_left_top_mm": [round(qr[0] - min(x), 3), round(max(y) - qr[1], 3)],
                              "reserve": stats["qr_reservation"], "date_reserve": stats["date_reservation"]}
            if dated and dated[0] == board:
                report["dated_export"] = check_dated(*dated, native, layouts, assembly)
                report["stage"] = report["dated_export"]["mode"]
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"{board}: {exc}") from exc
    report["compared_with_first_bundle"] = bool(previous)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--previous-bundle", type=Path)
    parser.add_argument("--board", choices=pcb.BOARDS)
    parser.add_argument("--dated-source", type=Path)
    parser.add_argument("--gerber", type=Path)
    parser.add_argument("--date")
    parser.add_argument("--test-export", action="store_true")
    args = parser.parse_args()
    values = args.board, args.dated_source, args.gerber, args.date
    if (any(v is not None for v in values) or args.test_export) and not all(values):
        parser.error("Dated checks require --board, --date, --dated-source and --gerber together")
    try:
        report = audit(previous=args.previous_bundle, dated=(*values, args.test_export) if args.board else None)
    except (BadZipFile, KeyError, OSError, TypeError, ValueError) as exc:
        parser.error(str(exc))
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
