"""Compare three head mounts paired by route, shell, timing and optical conditions."""
import argparse
import csv
from itertools import permutations
from pathlib import Path
from statistics import median

from compare_head_coherent import ROUTES

MODES = ("stream", "stream_rise4", "stream_rise4_level60")
FIELDS = ("diameter_mm", "retention", "scan_step_ns", "layout", "order", "capture_phase_ms",
          "frame_ms", "jitter_ms", "coherent", "stagger")


def paired(rows):
    groups = {}
    for row in rows:
        key = tuple(row.get(k, "0") if k == "stagger" else row[k] for k in FIELDS)
        modes = groups.setdefault(key, {})
        if row["receiver"] in modes:
            raise ValueError(f"Duplicate mount in {key}")
        modes[row["receiver"]] = row
    if not groups or any(set(modes) != set(MODES) for modes in groups.values()):
        raise ValueError("Expected all three mounts for each condition")
    return groups


def summary(groups):
    report = {}
    for name in MODES:
        rows = [m[name] for m in groups.values()]
        windows = sum(int(r["shell_windows"]) for r in rows)
        wrong = sum(int(r["shell_bad_bearing"]) for r in rows)
        report[name] = dict(trials=len(rows), completed=sum(r["outcome"] == "complete" for r in rows),
                            shell_windows=windows, wrong=wrong, wrong_per_100k=round(100000*wrong/windows, 2)
                            if windows else None)
        if name == MODES[-1]:
            continue
        differences = [(int(m[MODES[-1]]["max_missed_frames"]) - int(m[name]["max_missed_frames"]))
                       * int(m[name]["frame_ms"]) for m in groups.values()
                       if m[MODES[-1]]["outcome"] == m[name]["outcome"] == "complete"]
        report[name].update(shorter=sum(x < 0 for x in differences), equal=differences.count(0),
                            longer=sum(x > 0 for x in differences),
                            median_delta_ms=median(differences) if differences else None)
    return report


def read(directory, stagger):
    names = ("stagger-routes",) if stagger else ("coherent-routes", "coherent-level")
    rows = []
    for name in names:
        with (directory / f"head-{name}.csv").open(encoding="ascii", newline="") as f:
            rows.extend(csv.DictReader(f))
    groups = paired(rows)
    expected = {("240", str(retention), str(step), layout, "".join(order), "0", "4", "1", "1", str(int(stagger)))
                for layouts, step, rise, retention in ROUTES if rise == 4
                for layout in layouts for order in permutations("12345")}
    if groups.keys() != expected:
        raise ValueError("Route or timing coverage differs from the planned comparison")
    return groups


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", nargs="?", type=Path, default=Path(__file__).resolve().parents[1] / "test")
    args = parser.parse_args()
    for stagger in (False, True):
        conditions = read(args.directory, stagger)
        for mode, result in summary(conditions).items():
            print("stagger" if stagger else "uniform", mode, result)
