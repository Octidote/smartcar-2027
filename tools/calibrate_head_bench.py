"""Measure PCB2 optical channels and fit gains after all eight pass."""

import argparse
import csv
from hashlib import sha256
from itertools import groupby
import json
from math import isfinite, log10
from pathlib import Path
from statistics import median
import sys

from read_head_bench import CHANNEL_COLUMNS, frames, serial_chunks


CHANNELS = tuple(f"D{i}" for i in range(1, 9))
POSITIONS = ("dark", *CHANNELS)
MIN_WINDOWS = 48
DIAGNOSTIC_WINDOW_STEP = 8
MIN_USABLE_FRACTION = 0.90
MAX_CLIPPED_FRACTION = 0.05
MAX_MISSING_FRACTION = 0.05
MIN_SIGNAL_OVER_DARK = 5.0
MIN_PEAK_COUNTS = 24
MIN_TONE_PERMILLE = 540
DARK_BIAS_RANGE = (1850, 2250)
GAIN_RANGE = (0.5, 2.0)
PROFILE_SCHEMA = 1
ALIAS_CONDITIONS = ("dark", "beacon", "interference_120khz", "interference_200khz")
ALIAS_COLUMNS = ("condition", "reference_160ksps", "diagnostic_100ksps")


def capture_positions(folder, port, seconds, positions):
    try:
        import serial
    except ImportError as error:
        raise ValueError("Live capture requires pyserial. Existing CSV captures can be analyzed offline.") from error
    folder.mkdir(parents=True, exist_ok=True)
    for position in positions:
        if (folder / f"{position}.csv").exists():
            raise ValueError(f"已有 {position}.csv，请用新的目录录制")
    with serial.Serial(port, 115200, timeout=0.05) as stream:
        for position in positions:
            prompt = "关闭信标，保持环境光不变" if position == "dark" else f"保持灯距和俯角，令信标正对 {position}"
            print(f"{prompt}，放稳后按回车。", file=sys.stderr)
            input()
            stream.reset_input_buffer()
            path = folder / f"{position}.csv"
            with path.open("x", encoding="utf-8", newline="") as capture:
                writer = csv.writer(capture)
                writer.writerow(CHANNEL_COLUMNS)
                count = 0
                for row in frames(serial_chunks(stream, seconds), channels=True):
                    writer.writerow(row)
                    count += 1
            windows = count // len(CHANNELS)
            print(f"已保存 {windows} 窗到 {path.name}", file=sys.stderr)
            if windows < MIN_WINDOWS:
                raise ValueError(f"{path.name} 少于 {MIN_WINDOWS} 窗，请检查标定版固件和串口连接后重录")


def read_position(path):
    with path.open("rb") as raw:
        bom = raw.read(2)
    encoding = "utf-16" if bom in (b"\xff\xfe", b"\xfe\xff") else "utf-8-sig"
    samples = {channel: [] for channel in CHANNELS}
    previous = None
    missed = 0
    with path.open(encoding=encoding, newline="") as capture:
        rows = csv.DictReader(capture)
        if not rows.fieldnames or not set(CHANNEL_COLUMNS[:-1]).issubset(rows.fieldnames):
            raise ValueError(f"{path.name} is missing eight-channel diagnostic columns")
        for key, group in groupby(rows, key=lambda row: row["window"]):
            window = int(key)
            if not 0 <= window < 1 << 32:
                raise ValueError(f"{path.name} contains an invalid window number")
            if previous is not None:
                distance = (window - previous) & 0xFFFFFFFF
                if not 0 < distance < 1 << 31 or distance % DIAGNOSTIC_WINDOW_STEP:
                    raise ValueError(f"{path.name} has a restarted or out-of-order capture at window {window}")
                missed += distance // DIAGNOSTIC_WINDOW_STEP - 1
            previous = window
            channels = {}
            for row in group:
                channel = row["channel"]
                if channel not in samples or channel in channels:
                    raise ValueError(f"{path.name} has a duplicated or invalid channel at window {window}")
                readings = tuple(int(row[column]) for column in CHANNEL_COLUMNS[2:6])
                if any(not 0 <= value <= limit for value, limit in zip(readings, (4095, 4095, 1000, 640))):
                    raise ValueError(f"{path.name} has an invalid reading at window {window}")
                channels[channel] = readings
            if len(channels) != len(CHANNELS):
                raise ValueError(f"{path.name} has an incomplete window {window}")
            for channel, reading in channels.items():
                samples[channel].append(reading)
    windows = len(samples[CHANNELS[0]])
    if windows < MIN_WINDOWS:
        raise ValueError(f"{path.name} has {windows} complete windows; collect at least {MIN_WINDOWS}")
    return samples, {"windows": windows, "missing_windows": missed}


def percentile(values, fraction):
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    low = int(index)
    return ordered[low] + (index - low) * (ordered[min(low + 1, len(ordered) - 1)] - ordered[low])


def analyze(folder, single_channel=None):
    positions = ("dark", single_channel) if single_channel else POSITIONS
    channels = (single_channel,) if single_channel else CHANNELS
    captures = {position: read_position(folder / f"{position}.csv") for position in positions}
    dark = captures["dark"][0]
    metrics = {}
    issues = []
    for position, (_, coverage) in captures.items():
        count, missed = coverage["windows"], coverage["missing_windows"]
        if missed > MAX_MISSING_FRACTION * (count + missed):
            issues.append(f"{position} lost more than {MAX_MISSING_FRACTION:.0%} of its diagnostic windows")
    for channel in channels:
        lit = captures[channel][0]
        direct = lit[channel]
        usable = [peak for _, peak, tone, rails in direct if tone >= MIN_TONE_PERMILLE and rails == 0]
        clipped = sum(rails > 0 for _, _, _, rails in direct) / len(direct)
        dark_clipped = sum(rails > 0 for _, _, _, rails in dark[channel]) / len(dark[channel])
        noise = percentile([peak for _, peak, _, _ in dark[channel]], 0.95)
        low_peak = percentile(usable, 0.10) if usable else 0.0
        ratio = low_peak / max(1.0, noise)
        direct_median = median(usable) if usable else 0.0
        dark_bias = median([mean for mean, _, _, _ in dark[channel]])
        metrics[channel] = {
            "dark_bias_median": dark_bias,
            "dark_carrier_p95": round(noise, 2),
            "dark_clipped_fraction": round(dark_clipped, 4),
            "direct_peak_median": direct_median,
            "direct_peak_p10": round(low_peak, 2),
            "direct_tone_median_permille": median([tone for _, _, tone, _ in direct]),
            "direct_usable_fraction": round(len(usable) / len(direct), 4),
            "direct_clipped_fraction": round(clipped, 4),
            "direct_over_dark": round(ratio, 2),
        }
        if not single_channel:
            opposite = CHANNELS[(CHANNELS.index(channel) + 4) % len(CHANNELS)]
            opposite_peak = median([peak for _, peak, _, _ in lit[opposite]])
            metrics[channel]["opposite_to_direct"] = round(opposite_peak / direct_median, 3) if direct_median else None
        if max(clipped, dark_clipped) > MAX_CLIPPED_FRACTION:
            issues.append(f"{channel} ADC rails in more than {MAX_CLIPPED_FRACTION:.0%} of dark or direct windows")
        if not DARK_BIAS_RANGE[0] <= dark_bias <= DARK_BIAS_RANGE[1]:
            issues.append(f"{channel} dark ADC bias {dark_bias:.0f} is outside {DARK_BIAS_RANGE}")
        if len(usable) < MIN_USABLE_FRACTION * len(direct):
            issues.append(f"{channel} lacks enough unsaturated 40 kHz windows")
        if low_peak < MIN_PEAK_COUNTS or ratio < MIN_SIGNAL_OVER_DARK:
            issues.append(f"{channel} direct carrier is too weak relative to the dark capture")

    if not single_channel and not issues:
        target = median([entry["direct_peak_median"] for entry in metrics.values()])
        for channel, entry in metrics.items():
            gain = target / entry["direct_peak_median"]
            entry["gain_correction"] = round(gain, 5)
            if not GAIN_RANGE[0] <= gain <= GAIN_RANGE[1]:
                issues.append(f"{channel} correction {gain:.2f} exceeds the bench gain range {GAIN_RANGE}")
    report = {"positions": {position: capture[1] for position, capture in captures.items()},
              "channels": metrics, "issues": issues}
    return report


def compare_alias_captures(manifest, channel, min_retention, min_reduction_db):
    captures = {}
    seen = set()
    with manifest.open(encoding="utf-8-sig", newline="") as source:
        reader = csv.DictReader(source)
        if tuple(reader.fieldnames or ()) != ALIAS_COLUMNS:
            raise ValueError(f"Expected columns {', '.join(ALIAS_COLUMNS)}")
        for row in reader:
            condition = row["condition"]
            if condition not in ALIAS_CONDITIONS or condition in captures or None in row:
                raise ValueError(f"Unknown or repeated comparison condition at row {reader.line_num}")
            captures[condition] = {}
            for rate, field in zip((160000, 100000), ALIAS_COLUMNS[1:], strict=True):
                if not row[field] or not row[field].strip():
                    raise ValueError(f"Missing capture path at row {reader.line_num}")
                path = manifest.parent / row[field]
                digest = sha256(path.read_bytes()).digest()
                if digest in seen:
                    raise ValueError(f"Capture data reused at row {reader.line_num}: {path}")
                seen.add(digest)
                samples, coverage = read_position(path)
                readings = samples[channel]
                peaks = [peak for _, peak, _, rail in readings if rail == 0]
                captures[condition][rate] = {"path": str(path), **coverage, "usable_windows": len(peaks),
                    "clipped_fraction": 1 - len(peaks) / len(readings),
                    "carrier_p10_counts": percentile(peaks, 0.10) if peaks else None,
                    "carrier_p90_counts": percentile(peaks, 0.90) if peaks else None,
                    "tone_median_permille": median(tone for _, _, tone, rail in readings if rail == 0) if peaks else None}
    if captures.keys() != set(ALIAS_CONDITIONS):
        raise ValueError(f"Expected each condition once: {', '.join(ALIAS_CONDITIONS)}")

    for condition, comparison in captures.items():
        for rate, capture in comparison.items():
            count, missed = capture["windows"], capture["missing_windows"]
            if (missed > MAX_MISSING_FRACTION * (count + missed) or
                    capture["clipped_fraction"] > MAX_CLIPPED_FRACTION):
                raise ValueError(f"{condition} at {rate} samples/s has excessive missing or clipped windows")
    dark = captures["dark"]
    beacon = captures["beacon"]
    lit_usable = all(beacon[rate]["carrier_p10_counts"] >= MIN_PEAK_COUNTS and
                     beacon[rate]["carrier_p10_counts"] >= MIN_SIGNAL_OVER_DARK * max(1.0, dark[rate]["carrier_p90_counts"])
                     for rate in (160000, 100000))
    retained = (beacon[100000]["carrier_p10_counts"] / beacon[160000]["carrier_p90_counts"]
                if beacon[160000]["carrier_p90_counts"] > 0 else None)
    cases = {}
    for condition in ALIAS_CONDITIONS[2:]:
        reference, diagnostic = (captures[condition][rate] for rate in (160000, 100000))
        reference_signal = reference["carrier_p10_counts"]
        diagnostic_ceiling = max(1.0, dark[100000]["carrier_p90_counts"], diagnostic["carrier_p90_counts"])
        present = reference_signal >= MIN_PEAK_COUNTS and reference_signal >= MIN_SIGNAL_OVER_DARK * max(
            1.0, dark[160000]["carrier_p90_counts"])
        reduction = 20 * log10(reference_signal / diagnostic_ceiling) if present else None
        result = "unconfirmed" if reduction is None else ("reduced" if reduction >= min_reduction_db else "below_target")
        cases[condition] = {"result": result, "reduction_db_from_percentiles": reduction}
    return {"channel": channel, "beacon_retention_from_percentiles": retained,
            "beacon_pass": lit_usable and retained is not None and retained >= min_retention,
            "interference": cases, "captures": captures}


def load_gains(path):
    with path.open(encoding="utf-8-sig") as profile:
        data = json.load(profile)
    gains = data.get("gain_corrections") if isinstance(data, dict) and data.get("schema") == PROFILE_SCHEMA else None
    if not isinstance(gains, dict) or set(gains) != set(CHANNELS):
        raise ValueError("Expected a gain profile with all eight channels")
    values = [gains[channel] for channel in CHANNELS]
    if any(type(value) not in (int, float) or not GAIN_RANGE[0] <= value <= GAIN_RANGE[1] for value in values):
        raise ValueError(f"Each profile gain must lie in {GAIN_RANGE}")
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Capture directory containing dark.csv and the selected beacon positions")
    parser.add_argument("--port", help="Collect the selected positions from 3.3 V UART, such as COM7")
    parser.add_argument("--single-channel", choices=CHANNELS, help="Check just one populated channel without fitting gains")
    parser.add_argument("--seconds", type=float, default=4.0, help="Capture time per position with --port")
    parser.add_argument("--profile", type=Path, help="Write a new firmware gain profile if all checks pass")
    parser.add_argument("--alias-comparison", action="store_true", help="Read the four-condition two-rate comparison CSV instead of a gain capture directory")
    parser.add_argument("--min-carrier-retention", type=float, help="Minimum 100 kS/s to 160 kS/s beacon amplitude ratio")
    parser.add_argument("--min-alias-reduction-db", type=float, help="Minimum measured interference reduction for each injected condition")
    args = parser.parse_args()
    alias_limits = (args.min_carrier_retention, args.min_alias_reduction_db)
    if args.alias_comparison:
        if (not args.single_channel or args.profile or args.port or
                any(value is None or not isfinite(value) or value <= 0 for value in alias_limits) or alias_limits[0] > 1):
            parser.error("Alias comparison needs --single-channel, a retention fraction up to 1 and a positive reduction in dB")
        try:
            report = compare_alias_captures(args.folder, args.single_channel, *alias_limits)
        except (OSError, ValueError, TypeError) as error:
            parser.error(str(error))
        print(json.dumps(report, indent=2, allow_nan=False))
        return int(not report["beacon_pass"] or any(case["result"] != "reduced" for case in report["interference"].values()))
    if any(value is not None for value in alias_limits):
        parser.error("Comparison thresholds require --alias-comparison")
    if args.port and (not isfinite(args.seconds) or args.seconds <= 0):
        parser.error("Capture time must be positive and finite")
    if args.profile and args.single_channel:
        parser.error("A gain profile requires measurements from all eight channels")
    if args.profile and args.profile.exists():
        parser.error("The gain profile already exists. Choose a new output file.")
    try:
        if args.port:
            positions = ("dark", args.single_channel) if args.single_channel else POSITIONS
            capture_positions(args.folder, args.port, args.seconds, positions)
        report = analyze(args.folder, args.single_channel)
        print(json.dumps(report, indent=2))
        if report["issues"]:
            sys.exit(1)
        if args.profile:
            gains = {channel: entry["gain_correction"] for channel, entry in report["channels"].items()}
            with args.profile.open("x", encoding="utf-8") as profile:
                json.dump({"schema": PROFILE_SCHEMA, "gain_corrections": gains}, profile, indent=2)
                profile.write("\n")
    except (OSError, ValueError, TypeError, EOFError) as error:
        sys.exit(str(error))
    except KeyboardInterrupt:
        sys.exit(130)


if __name__ == "__main__":
    raise SystemExit(main())
