"""Compare stationary near-beacon captures with the shell absent, intact, or at the seam."""

import argparse
import csv
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from calibrate_head_bench import MAX_MISSING_FRACTION, MIN_PEAK_COUNTS, MIN_SIGNAL_OVER_DARK, percentile, read_position
from check_head_bearing import capture_frames, light_on_metrics
from read_head_bench import CHANNEL_COLUMNS, OBSERVATION_COLUMNS, frames, serial_chunks


STATES = ("no_shell", "intact", "seam")
MIN_OBSERVATIONS = 100
OBSERVATION_WINDOW_MS = 4
FIELDS = ("pose", "shell", "distance_mm", "pitch_deg", "bearing_deg", "reference_margin_deg",
          "observation", "diagnostic")
HEIGHT_FIELDS = (*FIELDS, "pcb_rise_mm")
CAPTURE_KINDS = ("observation", "diagnostic")


def prepare_height_manifest(path, distance, rise, margin):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(HEIGHT_FIELDS)
        for height_label, height in (("stock", 0), ("raised", rise)):
            for angle_label, bearing in (("front", 0), ("between", 22.5)):
                pose = f"{height_label}-{angle_label}"
                for state in STATES:
                    stem = f"{path.stem}-captures/{pose}-{state}"
                    writer.writerow((pose, state, distance, 0, bearing, margin, f"{stem}-obs.csv", f"{stem}-adc.csv", height))


def prepare_pitch_manifest(path, distance, rise, margin, centre, tilt):
    """Compare one fixed pitch and its two extremes at one measured pivot position."""
    if (not all(map(isfinite,(distance,rise,margin,centre,tilt))) or
            not (distance>0 and 0<=rise<=10 and 0<=margin<11.25 and 0<tilt<=15 and
                 abs(centre)+tilt<=15)):
        raise ValueError("Use positive distance, 0..10 mm rise, <11.25 deg margin and pitches within +/-15 deg")
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open("x",encoding="utf-8-sig",newline="") as stream:
        w=csv.writer(stream,lineterminator="\n")
        w.writerow(HEIGHT_FIELDS)
        for view,bearing in (("front",0),("between",22.5)):
            for label,pitch in (("centre",centre),("up",centre+tilt),("down",centre-tilt)):
                pose=f"{label}-{view}"
                for state in STATES:
                    stem=f"{path.stem}-captures/{pose}-{state}"
                    w.writerow((pose,state,distance,pitch,bearing,margin,f"{stem}-obs.csv",f"{stem}-adc.csv",rise))


def read_manifest(path, check_data=True):
    poses = {}
    used = set()
    paths_used = set()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        header = tuple(reader.fieldnames or ())
        if header not in (FIELDS, HEIGHT_FIELDS):
            raise ValueError("Use the documented near-beacon CSV header")
        for row in reader:
            try:
                if None in row or None in row.values():
                    raise ValueError("missing or extra columns")
                pose, shell = row["pose"].strip(), row["shell"].strip()
                distance, pitch, bearing, margin = (float(row[key]) for key in FIELDS[2:6])
                rise = float(row["pcb_rise_mm"]) if header == HEIGHT_FIELDS else None
                geometry = (distance, pitch, bearing, margin, rise)
                if (not pose or shell not in STATES or not all(map(isfinite, geometry[:4])) or
                        distance <= 0 or abs(pitch) >= 90 or abs(bearing) > 180 or not 0 <= margin < 11.25):
                    raise ValueError("invalid pose, shell state or measured geometry")
                if rise is not None and not 0 <= rise <= 10:
                    raise ValueError("PCB rise must be between 0 and 10 mm")
                reference, captures = poses.setdefault(pose, (geometry, {}))
                if reference != geometry or shell in captures:
                    raise ValueError("matching shell states must have the same geometry and appear once per pose")
                files = []
                for field in ("observation", "diagnostic"):
                    name = row[field].strip()
                    if not name:
                        raise ValueError(f"missing {field} capture")
                    capture = (path.parent / name).resolve()
                    if capture in paths_used or capture == path.resolve():
                        raise ValueError("reused capture data path")
                    paths_used.add(capture)
                    if check_data:
                        digest = sha256(capture.read_bytes()).digest()
                        if digest in used:
                            raise ValueError("reused capture data")
                        used.add(digest)
                    files.append(capture)
                captures[shell] = files
            except (OSError, ValueError) as error:
                raise ValueError(f"Row {reader.line_num}: {error}") from error
    if not poses or any(set(captures) != set(STATES) for _, captures in poses.values()):
        raise ValueError("Each pose requires no_shell, intact and seam captures")
    return poses


def read_observations(path):
    observations, missing, _ = capture_frames(path)
    if len(observations) < MIN_OBSERVATIONS:
        raise ValueError(f"{path.name} needs at least {MIN_OBSERVATIONS} delivered observations")
    return observations, missing


def capture_status(poses, kind, seen_digests):
    index = CAPTURE_KINDS.index(kind)
    ready, pending, invalid = [], [], []
    for pose, (geometry, captures) in poses.items():
        for state in STATES:
            path = captures[state][index]
            if not path.exists():
                pending.append((pose, geometry, state, path))
                continue
            try:
                validate_saved_capture(path, kind == "diagnostic")
                digest = sha256(path.read_bytes()).digest()
                if digest in seen_digests:
                    raise ValueError(f"same data as {seen_digests[digest]}")
                seen_digests[digest] = path
            except (OSError, TypeError, ValueError) as error:
                invalid.append({"pose": pose, "shell": state, "path": str(path), "error": str(error)})
                continue
            ready.append(path)
    return ready, pending, invalid


def validate_saved_capture(path, diagnostic):
    if diagnostic:
        _, coverage = read_position(path)
        excessive_loss = excessive_diagnostic_loss(coverage)
    else:
        observations, missing = read_observations(path)
        excessive_loss = missing > .02 * (len(observations) + missing)
    if excessive_loss:
        raise ValueError("too many missing windows for an optical comparison")


def capture_inventory(poses):
    seen_digests = {}
    report = {}
    for kind in CAPTURE_KINDS:
        ready, pending, invalid = capture_status(poses, kind, seen_digests)
        report[kind] = {"ready": len(ready), "missing": [{"pose": pose, "shell": state, "path": str(path)}
                                                       for pose, _, state, path in pending], "invalid": invalid}
    return report


def record_captures(poses, port, capture_kind, seconds):
    seen_digests = {}
    _, pending, invalid = capture_status(poses, capture_kind, seen_digests)
    if invalid:
        detail = "; ".join(f"{item['path']}: {item['error']}" for item in invalid)
        raise ValueError(f"Existing capture needs a new filename before retry: {detail}")
    if not pending:
        print("此类采集已齐全。", file=sys.stderr)
        return
    try:
        import serial
    except ImportError as error:
        raise ValueError("Live capture requires pyserial") from error
    diagnostic = capture_kind == "diagnostic"
    header = CHANNEL_COLUMNS if diagnostic else OBSERVATION_COLUMNS
    with serial.Serial(port, 115200, timeout=0.05) as stream:
        for pose, (distance, pitch, bearing, _, rise), state, path in pending:
            height = f"，PCB 升高 {rise:g} mm" if rise is not None else ""
            print(f"{pose} / {state}，灯距 {distance:g} mm，俯仰 {pitch:g}°，方位 {bearing:g}°{height}。放稳后按回车。",
                  file=sys.stderr)
            input()
            stream.reset_input_buffer()
            path.parent.mkdir(parents=True, exist_ok=True)
            with TemporaryDirectory(dir=path.parent) as temp:
                candidate = Path(temp) / path.name
                with candidate.open("w", encoding="utf-8", newline="") as capture:
                    writer = csv.writer(capture)
                    writer.writerow(header)
                    writer.writerows(frames(serial_chunks(stream, seconds), channels=diagnostic))
                validate_saved_capture(candidate, diagnostic)
                digest = sha256(candidate.read_bytes()).digest()
                if digest in seen_digests:
                    raise ValueError(f"{pose}/{state}: capture repeats {seen_digests[digest]}")
                # Open exclusively so an existing capture survives an accidental rerun.
                with path.open("xb") as capture:
                    try:
                        capture.write(candidate.read_bytes())
                        capture.flush()
                    except (OSError, KeyboardInterrupt):
                        capture.close()
                        path.unlink()
                        raise
                seen_digests[digest] = path
            print(f"已保存 {path.name}", file=sys.stderr)


def diagnostic_metrics(path):
    readings, coverage = read_position(path)
    count = coverage["windows"]
    channels = {
        channel: {"carrier_peak_p10_counts": percentile([r[1] for r in rows], .10),
                  "carrier_peak_median_counts": percentile([r[1] for r in rows], .5),
                  "carrier_peak_p90_counts": percentile([r[1] for r in rows], .90),
                  "carrier_peak_p95_counts": percentile([r[1] for r in rows], .95),
                  "clipped_fraction": sum(r[3] > 0 for r in rows) / count}
        for channel, rows in readings.items()
    }
    return channels, coverage


def excessive_diagnostic_loss(coverage):
    missing = coverage["missing_windows"]
    return missing / (coverage["windows"] + missing) > MAX_MISSING_FRACTION


def carrier_ratios(reference, shell, dark):
    comparisons = {}
    for channel, baseline in reference.items():
        noise = dark[channel]["carrier_peak_p95_counts"]
        low = baseline["carrier_peak_p10_counts"]
        if low < max(MIN_PEAK_COUNTS, MIN_SIGNAL_OVER_DARK * max(1.0, noise)):
            continue
        measurement = shell[channel]
        if any(row["clipped_fraction"] > 0 for row in (dark[channel], baseline, measurement)):
            comparisons[channel] = {"issue": "clipped capture"}
            continue
        weak_fraction = max(0.0, measurement["carrier_peak_p10_counts"] - noise) / baseline["carrier_peak_p90_counts"]
        comparisons[channel] = {
            "median_fraction": measurement["carrier_peak_median_counts"] / baseline["carrier_peak_median_counts"],
            "weak_fraction": min(1.0, weak_fraction),
        }
    return comparisons


def check_geometry_pairs(poses, pairs, *, height=False):
    for reference, changed in pairs:
        if reference not in poses or changed not in poses:
            raise ValueError("Geometry pairs need two known pose IDs")
        distance, pitch, bearing, _, rise = poses[reference][0]
        other_distance, other_pitch, other_bearing, _, other_rise = poses[changed][0]
        if distance != other_distance or (bearing - other_bearing) % 360 != 0:
            raise ValueError(f"{reference}/{changed}: use the same horizontal distance and bearing")
        if height and (pitch != other_pitch or rise is None or other_rise is None or other_rise <= rise):
            raise ValueError(f"{reference}/{changed}: compare increasing PCB rise at the same pitch")
        if not height and (pitch == other_pitch or rise != other_rise):
            raise ValueError(f"{reference}/{changed}: compare different pitch at the same PCB rise")


def compare_geometry(reports, reference, changed, *, height=False):
    reference_pose, changed_pose = reports[reference], reports[changed]
    comparisons = {}
    for state in STATES:
        baseline, candidate = reference_pose["captures"][state], changed_pose["captures"][state]
        if not baseline["sufficient_capture"] or not candidate["sufficient_capture"]:
            comparisons[state] = {"status": "insufficient_capture"}
            continue
        base_pass = baseline["passes_observation_limits"]
        changed_pass = candidate["passes_observation_limits"]
        if base_pass == changed_pass:
            status = "passed_both" if base_pass else "failed_both"
        else:
            status = "passes_reference_only" if base_pass else "passes_changed_only"
        base_error, changed_error = (result["absolute_error_p95_deg"] for result in (baseline, candidate))
        window_delta = candidate["longest_unusable_windows"] - baseline["longest_unusable_windows"]
        comparisons[state] = {
            "status": status,
            "detection_change_pp": 100 * (candidate["usable_fraction"] - baseline["usable_fraction"]),
            "longest_unusable_change_windows": window_delta,
            "longest_unusable_change_ms": OBSERVATION_WINDOW_MS * window_delta,
            "bearing_error_p95_change_deg": (changed_error - base_error
                                             if base_error is not None and changed_error is not None else None),
        }
        if height:
            if state in ("intact", "seam") and "carrier_retention" in reference_pose:
                original = reference_pose["carrier_retention"][state]
                raised = changed_pose["carrier_retention"][state]
                comparisons[state]["weak_carrier_fraction_change_pp"] = {
                    channel: 100 * (raised[channel]["weak_fraction"] - value["weak_fraction"])
                    for channel, value in original.items()
                    if channel in raised and "weak_fraction" in value and "weak_fraction" in raised[channel]
                }
    return {
        "reference_pose": reference, "changed_pose": changed,
        "reference_pitch_deg": reference_pose["pitch_deg"], "changed_pitch_deg": changed_pose["pitch_deg"],
        "distance_mm": reference_pose["distance_mm"], "bearing_deg": reference_pose["bearing_deg"],
        **({"reference_pcb_rise_mm": reference_pose["pcb_rise_mm"], "changed_pcb_rise_mm": changed_pose["pcb_rise_mm"]}
           if height else {}),
        "shell_conditions": comparisons,
    }


def evaluate(poses, dark=None, replay_poses=(), pitch_pairs=(), height_pairs=()):
    reports, incomplete = {}, []
    for pose, (geometry, captures) in poses.items():
        distance, pitch, bearing, margin, rise = geometry
        results = {}
        for state in STATES:
            observation, diagnostic = captures[state]
            observations, missing = read_observations(observation)
            metrics = light_on_metrics(observations, missing, bearing, margin, max_age_ms=20)
            channels, coverage = diagnostic_metrics(diagnostic)
            sufficient = missing / (len(observations) + missing) <= .02 and not excessive_diagnostic_loss(coverage)
            if not sufficient:
                incomplete.append(f"{pose}/{state}: capture loss is too high for an optical comparison")
            passed = (metrics["usable_fraction"] >= .98 and metrics["longest_unusable_windows"] <= 10 and
                      metrics["absolute_error_p95_deg"] is not None and metrics["absolute_error_p95_deg"] <= 6 and
                      metrics["absolute_error_worst_deg"] <= 12)
            results[state] = {**metrics, "passes_observation_limits": passed, "sufficient_capture": sufficient,
                              "received": len(observations), "missing": missing, "diagnostic_windows": coverage,
                              "channels": channels}
        reference, intact, seam = (results[state] for state in STATES)
        reports[pose] = {
            "distance_mm": distance, "pitch_deg": pitch, "bearing_deg": bearing, "captures": results,
            "intact_vs_no_shell_detection_change_pp": 100 * (intact["usable_fraction"] - reference["usable_fraction"]),
            "seam_vs_intact_detection_change_pp": 100 * (seam["usable_fraction"] - intact["usable_fraction"]),
        }
        if rise is not None:
            reports[pose]["pcb_rise_mm"] = rise
        if dark is not None:
            reports[pose]["carrier_retention"] = {
                state: carrier_ratios(reference["channels"], results[state]["channels"], dark)
                for state in ("intact", "seam")
            }
    report = {"poses": reports, "capture_issues": incomplete}
    if replay_poses:
        report["replay_poses"] = list(replay_poses)
        report["replay_retention"] = replay_retention(reports, replay_poses, incomplete)
    if pitch_pairs:
        report["pitch_comparisons"] = [compare_geometry(reports, *pair) for pair in pitch_pairs]
    if height_pairs:
        report["height_comparisons"] = [compare_geometry(reports, *pair, height=True) for pair in height_pairs]
    return report


def replay_retention(reports, selected, issues):
    if issues:
        return None
    candidates = {"intact": [], "seam": []}
    for pose in selected:
        result = reports[pose]
        if not result["captures"]["no_shell"]["passes_observation_limits"]:
            issues.append(f"{pose}: the no-shell reference did not meet the observation limits")
            continue
        for state, values in result["carrier_retention"].items():
            if not values or any("issue" in row for row in values.values()):
                issues.append(f"{pose}/{state}: no clean comparison across the illuminated reference channels")
                continue
            candidates[state].extend(row["weak_fraction"] for row in values.values())
    return None if issues else {state: min(values) for state, values in candidates.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--capture", choices=CAPTURE_KINDS)
    action.add_argument("--prepare-height", nargs=3, type=float, metavar=("DISTANCE_MM", "RISE_MM", "ANGLE_ERROR_DEG"),
                        help="Write a height-comparison manifest at the measured distance and PCB rise")
    action.add_argument("--prepare-pitch", nargs=5,type=float,
                        metavar=("DISTANCE_MM","RISE_MM","ANGLE_ERROR_DEG","CENTRE_DEG","TILT_DEG"),
                        help="Prepare front and between-channel pitch trials with no shell, face and seam")
    action.add_argument("--status", action="store_true", help="List missing and invalid captures without opening the UART")
    parser.add_argument("--port", help="Live PCB2 UART port, for example COM7")
    parser.add_argument("--seconds", type=float, default=3.0, help="Seconds per live capture")
    parser.add_argument("--dark-diagnostic", type=Path, help="Light-off diagnostic CSV from the same bench session")
    parser.add_argument("--replay-pose", action="append", default=[],
                        help="Include a measured through-shell pose in the simulation comparison")
    parser.add_argument("--pitch-pair", action="append", nargs=2, metavar=("REFERENCE", "CHANGED"), default=[],
                        help="Compare two measured pitches at a fixed lamp distance and bearing")
    parser.add_argument("--height-pair", action="append", nargs=2, metavar=("REFERENCE", "RAISED"), default=[],
                        help="Compare PCB heights at a fixed distance, bearing and pitch using pcb_rise_mm")
    args = parser.parse_args()
    if bool(args.capture) != bool(args.port) or not isfinite(args.seconds) or args.seconds <= 0:
        parser.error("Specify --capture and --port together and use a positive finite capture duration")
    try:
        if args.capture or args.prepare_height or args.prepare_pitch or args.status:
            if args.dark_diagnostic or args.replay_pose or args.pitch_pair or args.height_pair:
                parser.error("Comparison and replay options apply only to offline analysis")
        if args.prepare_pitch:
            prepare_pitch_manifest(args.manifest,*args.prepare_pitch)
            return 0
        if args.prepare_height:
            distance, rise, margin = args.prepare_height
            if not all(map(isfinite, args.prepare_height)) or not (distance > 0 and 0 < rise <= 10 and 0 <= margin < 11.25):
                parser.error("Height preparation needs positive distance and rise, and angle error below 11.25 degrees")
            prepare_height_manifest(args.manifest, distance, rise, margin)
            return 0
        if args.status:
            report = capture_inventory(read_manifest(args.manifest, check_data=False))
            print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))
            return int(any(items["missing"] or items["invalid"] for items in report.values()))
        if args.capture:
            record_captures(read_manifest(args.manifest, check_data=False), args.port, args.capture, args.seconds)
            return 0
        poses = read_manifest(args.manifest)
        check_geometry_pairs(poses, args.pitch_pair)
        check_geometry_pairs(poses, args.height_pair, height=True)
        if args.replay_pose and (not args.dark_diagnostic or set(args.replay_pose) - poses.keys() or
                                 len(set(args.replay_pose)) != len(args.replay_pose)):
            parser.error("Replay selection requires a dark diagnostic capture and unique known pose IDs")
        if len({poses[pose][0][4] for pose in args.replay_pose}) > 1:
            parser.error("Replay poses must use one PCB height; save a separate report for each height")
        dark = None
        if args.dark_diagnostic:
            dark_digest = sha256(args.dark_diagnostic.read_bytes()).digest()
            if any(sha256(path.read_bytes()).digest() == dark_digest
                   for _, captures in poses.values() for _, path in captures.values()):
                raise ValueError("Dark diagnostic must be an independent capture")
            dark, coverage = diagnostic_metrics(args.dark_diagnostic)
            if excessive_diagnostic_loss(coverage):
                raise ValueError("Dark diagnostic capture lost too many windows")
        report = evaluate(poses, dark, args.replay_pose, args.pitch_pair, args.height_pair)
    except (EOFError, KeyboardInterrupt):
        print("采集已停止，先前完成的记录已保存。", file=sys.stderr)
        return 130
    except (OSError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))
    return int(bool(report["capture_issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
