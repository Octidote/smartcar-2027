"""Generate and verify an unpowered continuity sheet for each first-bench harness."""

import argparse
import csv
from itertools import combinations
import json
from math import isfinite
from pathlib import Path


# Loose assemblies only: known returns must not be joined via either PCB or FRDM.
WIRING = {
    "J101-FRDM": ("PCB1 J101", 10, ("FRDM J1-7", "FRDM J2-1", "FRDM J51-4", "FRDM J51-6",
                                    "FRDM J51-2", "FRDM J51-9", "FRDM J51-11")),
    "J106-FRDM": ("PCB1 J106", 4, ("FRDM J51-1", "FRDM J51-12", "FRDM J51-10")),
    "J202-FRDM": ("PCB2 J202", 10, (None, None, None, None, None, "FRDM J1-15", "FRDM J1-2")),
    "J104-J403": ("PCB1 J104", 4, ("PCB3 J403-1", "PCB3 J403-2", "PCB3 J403-3", "PCB3 J403-4")),
    "J402-FRDM": ("PCB3 J402", 10, ("FRDM J52-14", "FRDM J1-10", "FRDM J3-6", "FRDM J1-12", "FRDM J3-3", "FRDM J3-4")),
    "J503-FRDM": ("PCB4 J503", 10, ("FRDM J52-12", "Bench 5V +", "FRDM J52-8", "FRDM J1-3", None,
                                    "FRDM J1-1", "FRDM J3-8", None, "FRDM J3-5")),
    "PCB1-J1-bench": ("PCB1 J1", 2, ("Bench 3S +", "Bench 3S -")),
    "PCB2-J201-bench": ("PCB2 J201", 2, ("Bench 3.3V +", "Bench 3.3V -")),
    "PCB2-J301-bench": ("PCB2 J301", 2, ("Bench 1S +", "Bench 1S -")),
}
FIELDS = ("from_pin", "to_pin", "expected", "ohms")
BATTERY_PINS = ("Inlet XT30 +", "Inlet XT30 -", "PCB1 J1-1", "PCB1 J1-2", "PCB3 J401-2", "PCB3 J401-1")
FUSE_STATES = {
    "battery-unfused": (),
    "battery-logic-fuse": ("PCB1 J1-1",),
    "battery-drive-fuse": ("PCB3 J401-2",),
}
SWITCH_STATES = {
    "J102-released": ("PCB1 J102", "closed"),
    "J102-pressed": ("PCB1 J102", "open"),
    "J103-released": ("PCB1 J103", "open"),
    "J103-pressed": ("PCB1 J103", "closed"),
}


C_HARNESS = "C-J101-J402"
C_ECHO = ("PCB1 J101-10", "PCB3 J402-7")


def c_checks():
    # Loose harness. First prove all 16 leads, including the independent echo
    # between the two XH housings. Now each far end has a known path to one of
    # the 20 housing terminals. Probe all unique housing pairs for shorts.
    contacts = []
    for cable, extra in (("J101-FRDM", ()), ("J402-FRDM", (None, "FRDM J3-1", "FRDM J3-2"))):
        connector, count, early = WIRING[cable]
        contacts.extend(f"{connector}-{p}" for p in range(1, count+1))
        for pin, far in enumerate(early + extra, 1):
            if far is not None:
                yield f"{connector}-{pin}", far, "closed"
    yield *C_ECHO, "closed"
    for pair in combinations(contacts, 2):
        if pair != C_ECHO:
            yield *pair, "open"


def checks(harness):
    if harness == C_HARNESS:
        yield from c_checks()
        return
    if harness in SWITCH_STATES:
        connector, state = SWITCH_STATES[harness]
        yield f"{connector}-1", f"{connector}-2", state
        return
    if harness in FUSE_STATES:
        positive = {BATTERY_PINS[0], *FUSE_STATES[harness]}
        negative = {BATTERY_PINS[i] for i in (1, 3, 5)}
        for source, destination in combinations(BATTERY_PINS, 2):
            pair = {source, destination}
            yield source, destination, "closed" if pair <= positive or pair <= negative else "open"
        return
    connector, count, mapping = WIRING[harness]
    ends = [destination for destination in mapping if destination is not None]
    for pin in range(1, count + 1):
        expected = mapping[pin - 1] if pin <= len(mapping) else None
        for destination in ends:
            yield (f"{connector}-{pin}", destination, "closed" if destination == expected else "open")
    # A short between two unpopulated pins has no path to a far-side endpoint.
    unused = [pin for pin in range(1, count + 1) if pin > len(mapping) or mapping[pin - 1] is None]
    for first, second in combinations(unused, 2):
        yield f"{connector}-{first}", f"{connector}-{second}", "open"


def assess(path, harness, closed_max, open_min):
    if not 0 < closed_max < open_min < float("inf"):
        raise ValueError("Use finite ordered positive resistance limits")
    needed = {(source, destination): state for source, destination, state in checks(harness)}
    issues = []
    seen = set()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != FIELDS:
            raise ValueError(f"Expected columns {', '.join(FIELDS)}")
        for row in reader:
            key = (row["from_pin"], row["to_pin"])
            if None in row or key not in needed or key in seen or row["expected"] != needed[key]:
                raise ValueError(f"Row {reader.line_num}: unexpected or repeated pin pair or changed expectation")
            seen.add(key)
            measured = (row["ohms"] or "").strip()
            try:
                ohms = None if measured.upper() == "OL" else float(measured)
                if ohms is not None and (not isfinite(ohms) or ohms < 0):
                    raise ValueError("Resistance must be finite and nonnegative")
            except ValueError as error:
                raise ValueError(f"Row {reader.line_num}: enter ohms or OL") from error
            if needed[key] == "closed" and (ohms is None or ohms > closed_max):
                issues.append({"from_pin": key[0], "to_pin": key[1], "issue": "Missing or resistive connection"})
            if needed[key] == "open" and ohms is not None and ohms < open_min:
                issues.append({"from_pin": key[0], "to_pin": key[1], "issue": "Unexpected connection"})
    missing = [{"from_pin": source, "to_pin": destination} for source, destination in needed.keys() - seen]
    return {"harness": harness, "checked": len(seen), "required": len(needed), "issues": issues,
            "missing": sorted(missing, key=lambda row: (row["from_pin"], row["to_pin"]))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("harness", choices=(*WIRING, *FUSE_STATES, *SWITCH_STATES, C_HARNESS))
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--template", type=Path, help="Write a fresh blank sheet")
    action.add_argument("--check", type=Path, help="Verify a filled sheet")
    parser.add_argument("--closed-max-ohm", type=float, default=2.0)
    parser.add_argument("--open-min-ohm", type=float, default=100_000.0)
    args = parser.parse_args()
    if not 0 < args.closed_max_ohm < args.open_min_ohm < float("inf"):
        parser.error("Use finite ordered positive resistance limits")
    try:
        if args.template:
            with args.template.open("x", encoding="utf-8-sig", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(FIELDS)
                writer.writerows((*row, "") for row in checks(args.harness))
            return 0
        report = assess(args.check, args.harness, args.closed_max_ohm, args.open_min_ohm)
    except (OSError, ValueError, csv.Error) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))
    return int(bool(report["issues"] or report["missing"]))


if __name__ == "__main__":
    raise SystemExit(main())
