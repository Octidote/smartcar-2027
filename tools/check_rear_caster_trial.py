"""Prepare and evaluate the loaded, unpowered rear caster shim trial."""

import argparse
import csv
import json
from pathlib import Path

from rear_caster_geometry import NOMINAL_SHIM_MM, SHIM_STACKS_MM


TRIALS = (
    ("smooth_1", "stationary"), ("smooth_2", "stationary"), ("smooth_3", "stationary"),
    *((f"seam_{point}", direction) for point in ("left", "right", "rear")
      for direction in ("forward", "reverse")),
)
ASSEMBLIES = ("initial", "refit")
COLUMNS = ("shim_mm", "assembly", "position", "direction", "left_wheel", "right_wheel", "rear_ball",
           "hard_contact", "binding", "loose_fastener")
CONTACT = ("contact", "free", "unclear")
OBSERVATION = ("yes", "no", "unclear")
PASS_VALUES = ("contact", "contact", "contact", "no", "no", "no")


def required_trials():
    return [(assembly, *trial) for assembly in ASSEMBLIES for trial in TRIALS]


def prepare(path, shims):
    with path.open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(COLUMNS)
        for shim in shims:
            writer.writerows((shim, *trial, *("",) * 6) for trial in required_trials())


def screen(path):
    trials = required_trials()
    readings = {}
    with path.open(newline="", encoding="utf-8-sig") as stream:
        rows = csv.DictReader(stream)
        if tuple(rows.fieldnames or ()) != COLUMNS:
            raise ValueError("Unexpected CSV header. Use the file created by prepare.")
        for row in rows:
            try:
                shim = float(row["shim_mm"])
            except (ValueError, TypeError) as error:
                raise ValueError(f"Invalid shim thickness in row {rows.line_num}") from error
            trial = (row["assembly"], row["position"], row["direction"])
            if shim not in SHIM_STACKS_MM or trial not in trials or None in row:
                raise ValueError(f"Invalid shim, assembly, position or direction in row {rows.line_num}")
            shim_trials = readings.setdefault(shim, {})
            if trial in shim_trials:
                raise ValueError(f"Duplicate shim trial in row {rows.line_num}")
            observations = [row[name] for name in COLUMNS[4:]]
            allowed = [CONTACT] * 3 + [OBSERVATION] * 3
            if any(value is None or (value and value not in choices)
                   for value, choices in zip(observations, allowed, strict=True)):
                raise ValueError(f"Invalid observation in row {rows.line_num}")
            shim_trials[trial] = observations
    if not readings:
        raise ValueError("No shim trials were supplied")

    results = []
    for shim, shim_trials in sorted(readings.items()):
        incomplete = []
        failures = []
        for trial in trials:
            observations = shim_trials.get(trial, [])
            label = "/".join(trial)
            if not observations or "" in observations or "unclear" in observations:
                incomplete.append(label)
            failed = {name: value for name, value, expected in zip(COLUMNS[4:], observations, PASS_VALUES)
                      if value and value not in (expected, "unclear")}
            if failed:
                failures.append({"trial": label, "observations": failed})
        results.append({"shim_mm": shim, "passed": not (incomplete or failures),
                        "incomplete": incomplete, "failures": failures})
    passing = [result["shim_mm"] for result in results if result["passed"]]
    return {"passing_shims_mm": passing, "thinnest_passing_shim_mm": min(passing, default=None), "shims": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    template = commands.add_parser("prepare", help="Create a blank trial CSV without overwriting measurements")
    template.add_argument("file", type=Path)
    template.add_argument("--shims-mm", nargs="+", type=float, choices=SHIM_STACKS_MM, default=[NOMINAL_SHIM_MM])
    validate = commands.add_parser("check", help="Report the complete passing shim settings")
    validate.add_argument("file", type=Path)
    args = parser.parse_args()
    try:
        if args.command == "prepare":
            prepare(args.file, sorted(set(args.shims_mm)))
            return 0
        result = screen(args.file)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2))
    return int(not result["passing_shims_mm"])


if __name__ == "__main__":
    raise SystemExit(main())
