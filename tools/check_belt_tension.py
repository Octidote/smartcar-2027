"""Compare unpowered belt span frequencies, with optional force calibration."""

import argparse
import csv
import json
from math import isfinite
from pathlib import Path


FREQUENCY_COLUMNS = ("phase", "span_a_hz", "span_b_hz")
CALIBRATION_COLUMNS = ("tension_n", "frequency_hz")


def read_rows(path, columns):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if tuple(rows.fieldnames or ()) != columns:
            raise ValueError(f"{path.name}: expected {','.join(columns)}")
        values = []
        for row in rows:
            try:
                if None in row:
                    raise ValueError("extra column")
                values.append(tuple(float(row[name]) for name in columns))
            except (TypeError, ValueError) as error:
                raise ValueError(f"{path.name}: invalid reading on line {rows.line_num}") from error
    return values


def calibrated_bounds(calibration, frequency, frequency_error, calibration_error, tension_error):
    # Monotonicity gives a bracket without assuming linearity between points.
    lower = [force - tension_error for force, reading in calibration
             if reading + calibration_error <= frequency - frequency_error]
    upper = [force + tension_error for force, reading in calibration
             if reading - calibration_error >= frequency + frequency_error]
    return [max(0.0, max(lower)), min(upper)] if lower and upper else None


def assess(readings, frequency_error, calibration=(), calibration_error=0., tension_error=0., maximum=None):
    phases = {}
    for phase, first, second in readings:
        if (not isfinite(phase) or not phase.is_integer() or phase < 0 or phase in phases or
                not all(isfinite(value + frequency_error) and value > frequency_error for value in (first, second))):
            raise ValueError("Use unique nonnegative integer phases and finite frequencies above the reading error")
        phases[int(phase)] = {"span_a_hz": first, "span_b_hz": second}
    if len(phases) < 12 or set(phases) != set(range(len(phases))):
        raise ValueError("Record at least 12 consecutive quarter turns, starting at phase 0")
    ordered = sorted(phases.items())
    report = {"phases": phases, "frequency_error_hz": frequency_error}
    for span in ("span_a_hz", "span_b_hz"):
        low = min(ordered, key=lambda item: item[1][span])[0]
        high = max(ordered, key=lambda item: item[1][span])[0]
        report[span] = {"min_phase": low, "max_phase": high,
                        "range_with_reading_error": [phases[low][span] - frequency_error,
                                                     phases[high][span] + frequency_error]}
    if not calibration:
        report["calibration_applied"] = False
        return report

    calibration = sorted(calibration)
    if (len(calibration) < 3 or
            any(not (0 < force <= 1e6 and calibration_error < frequency <= 1e6) for force, frequency in calibration) or
            any(f2 - f1 <= 2 * tension_error or hz2 - hz1 <= 2 * calibration_error
                for (f1, hz1), (f2, hz2) in zip(calibration, calibration[1:]))):
        raise ValueError("Use at least three strictly increasing calibration forces and frequencies separated by their errors")

    unbracketed = []
    for phase, trial in ordered:
        bounds = [calibrated_bounds(calibration, trial[span], frequency_error, calibration_error, tension_error)
                  for span in ("span_a_hz", "span_b_hz")]
        trial["span_tension_bounds_n"] = bounds
        if None in bounds:
            unbracketed.append(phase)
        else:
            # The vector sum is no larger than the sum of both span tensions.
            trial["static_radial_load_upper_n"] = sum(span[1] for span in bounds)
    report["unbracketed_phases"] = unbracketed
    report["calibration_applied"] = True
    if maximum is not None:
        report["supplier_static_radial_limit_n"] = maximum
    if not unbracketed:
        peak_phase, peak = max(ordered, key=lambda item: item[1]["static_radial_load_upper_n"])
        report.update(worst_sampled_phase=peak_phase, static_radial_load_upper_n=peak["static_radial_load_upper_n"])
        if maximum is not None:
            report["sampled_static_limit_pass"] = peak["static_radial_load_upper_n"] <= maximum
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("readings", type=Path)
    parser.add_argument("--frequency-error-hz", type=float, required=True)
    parser.add_argument("--calibration", type=Path, help="Same belt construction and span, with known tension")
    parser.add_argument("--calibration-errors", type=float, nargs=2, metavar=("HZ", "NEWTONS"))
    parser.add_argument("--max-static-radial-n", type=float, help="Supplier limit at the actual pulley overhang")
    args = parser.parse_args()
    if not (isfinite(args.frequency_error_hz) and args.frequency_error_hz > 0):
        parser.error("Provide a positive frequency error")
    if ((args.calibration is None) != (args.calibration_errors is None) or
            (args.max_static_radial_n is not None and args.calibration is None)):
        parser.error("Provide both the calibration capture and its errors before checking force or a supplier limit")
    if args.calibration_errors is not None and not all(isfinite(error) and 0 < error < 1e6 for error in args.calibration_errors):
        parser.error("Provide positive calibration errors")
    if args.max_static_radial_n is not None and not (isfinite(args.max_static_radial_n) and args.max_static_radial_n > 0):
        parser.error("Provide a positive static radial limit")
    try:
        readings = read_rows(args.readings, FREQUENCY_COLUMNS)
        calibration = read_rows(args.calibration, CALIBRATION_COLUMNS) if args.calibration is not None else []
        if args.calibration is not None and not calibration:
            raise ValueError("The calibration file is empty")
        result = assess(readings, args.frequency_error_hz, calibration, *(args.calibration_errors or (0., 0.)),
                        maximum=args.max_static_radial_n)
    except (OSError, ValueError, csv.Error) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2))
    return int(bool(result.get("unbracketed_phases")) or result.get("sampled_static_limit_pass") is False)


if __name__ == "__main__":
    raise SystemExit(main())
