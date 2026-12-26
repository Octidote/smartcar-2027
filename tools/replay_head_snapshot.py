"""Compare optical decoders on single-rate RAW1 or two-rate RAW2 SWD records."""

import argparse
from hashlib import sha256
import json
from math import degrees, isfinite, remainder
from pathlib import Path
import struct
import subprocess
from tempfile import TemporaryDirectory
from zlib import crc32

ROOT = Path(__file__).resolve().parents[1]
HEADER = struct.pack("<4sIII", b"RAW1", 160000, 640, 8)
LENGTH = len(HEADER) + 640 * 8 * 2
DUAL = struct.Struct("<4s7I")
DUAL_LENGTH = DUAL.size + (640 + 288) * 8 * 2
PROFILE = struct.Struct("<4s3I" + "I3f" * 3 + "24sI")


def check_profile(record, data, results):
    """Compare a stopped board's PRF1 report with host replay of the same RAW2."""
    if len(record) != PROFILE.size or len(data) != DUAL_LENGTH - DUAL.size:
        raise ValueError("Expected one 92-byte PRF1 record and its RAW2 payload")
    values = PROFILE.unpack(record)
    if values[0] != b"PRF1" or values[-1] != crc32(data):
        raise ValueError("Uncommitted profile or different ADC data")
    reason, separator, rest = values[-2].partition(b"\0")
    if not separator or any(rest) or not reason:
        raise ValueError("Malformed confirmation reason")
    reason = reason.decode("ascii")
    ticks = values[1:4]
    if not all(ticks):
        raise ValueError("Missing timer readings")
    mismatch = []
    if reason != results["confirmed"]["check"]:
        mismatch.append("reason")
    timings = {}
    for i, mode in enumerate(("reject", "pool", "confirmed")):
        seen, rad, peak, quality = values[4+4*i:8+4*i]
        ref = results[mode]
        if seen > 1 or not all(map(isfinite, (rad, peak, quality))) or not 0 <= quality <= 1 or peak < 0:
            raise ValueError(f"Invalid {mode} reading")
        if (bool(seen) != ref["detected"] or abs(peak - ref["peak_counts"]) > .002 or
                abs(quality - ref["directionality"]) > .0001 or
                (seen and abs(remainder(degrees(rad) - ref["bearing_deg"], 360)) > .02)):
            mismatch.append(mode)
        timings[mode] = {"us": ticks[i] / 12, "detected": bool(seen),
                         "bearing_deg": degrees(rad) if seen else None, "peak_counts": peak, "directionality": quality}
    return {"stages": timings, "decode_us": sum(ticks) / 12, "check": reason, "mismatch": mismatch}


def read_capture(path):
    with path.open("rb") as f:
        record = f.read(DUAL_LENGTH + 1)
    info = {"path": str(path), "sha256": sha256(record).hexdigest()}
    if len(record) == LENGTH and record.startswith(HEADER):
        data = record[len(HEADER):]
        info["format"] = "RAW1"
    elif len(record) == DUAL_LENGTH and record.startswith(b"RAW2"):
        magic, rate, scans, channels, rate2, scans2, gap, clock = DUAL.unpack_from(record)
        if (rate, scans, channels, rate2, scans2, clock) != (160000, 640, 8, 150000, 288, 12000000) or gap > 12000:
            raise ValueError(f"{path}: invalid RAW2 timing or dimensions")
        data = record[DUAL.size:]
        info.update(format=magic.decode(), gap_us=gap / 12)
    else:
        raise ValueError(f"{path}: expected one RAW1 ({LENGTH} bytes) or RAW2 ({DUAL_LENGTH} bytes) record")
    samples = struct.unpack(f"<{len(data)//2}H", data)
    if max(samples) > 4095:
        raise ValueError(f"{path}: invalid 12-bit ADC samples")
    rails = [sum(value in (0, 4095) for value in samples[ch::8]) for ch in range(8)]
    return data, dict(info, rail_hits_d1_to_d8=rails)


def build(cc, folder, stress=False, stream=False, coherent=False):
    flags = [cc, "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-Wshadow",
             "-pedantic", "-Ifirmware/head", "-DHEAD_BENCH_REJECT_10K", "-DHEAD_BENCH_PROFILE"]
    pooled = folder / "pooled.o"
    exe = folder / "replay.exe"
    subprocess.run([*flags, "-DTEST_PHASE_POOL", "-Dweak_carrier=pooled_carrier",
                    "-c", "firmware/head/weak_carrier.c", "-o", pooled], check=True, cwd=ROOT)
    source = "test/dual_rate_check.c" if stress else "test/head_snapshot_replay.c"
    extra = []
    if stress:
        queued = folder / "queued.o"
        subprocess.run([*flags, "-DHEAD_BENCH_QUEUED", "-UHEAD_BENCH_PROFILE",
                        "-Dbeacon_acquire=queued_acquire", "-Dbeacon_observe=queued_observe",
                        "-c", "firmware/head/beacon.c", "-o", queued], check=True, cwd=ROOT)
        extra.append(queued)
    if stream:
        for name in ("test/stream_150k.c", "firmware/head/beacon_150k.c"):
            obj = folder / (Path(name).stem + ".o")
            subprocess.run([*flags, "-UHEAD_BENCH_REJECT_10K", "-UHEAD_BENCH_PROFILE",
                            "-DHEAD_BENCH_QUEUED", "-DHEAD_BENCH_150K",
                            *(["-DTEST_STREAM_COHERENT"] if coherent else []),
                            "-Dbeacon_acquire=acquire150", "-Dbeacon_prepare_axes=prepare150",
                            "-c", name, "-o", obj], check=True, cwd=ROOT)
            extra.append(obj)
        flags.append("-DTEST_RATE150")
    subprocess.run([*flags, source, "firmware/head/beacon.c", "firmware/head/weak_carrier.c",
                    "firmware/head/confirm_carrier.c", "firmware/head/snapshot_profile.c",
                    pooled, *extra, "-lm", "-o", exe], check=True, cwd=ROOT)
    return exe


def replay(exe, data, expected=None, dark=False):
    dual = len(data) == DUAL_LENGTH - DUAL.size
    raw = subprocess.check_output([exe, "2"] if dual else [exe], input=data).decode("ascii")
    results = {}
    for line in raw.splitlines():
        if dual and line.startswith("check,"):
            results["confirmed"]["check"] = line.split(",", 1)[1]
            continue
        mode, seen, angle, peak, quality = line.split(",")
        detected = bool(int(seen))
        item = {"detected": detected, "bearing_deg": float(angle) if detected else None,
                "peak_counts": float(peak), "directionality": float(quality)}
        if expected is not None:
            item["error_deg"] = abs(remainder(float(angle) - expected, 360)) if detected else None
            item["correct"] = detected and item["error_deg"] <= 22.5
        if dark:
            item["correct"] = not detected
        results[mode] = item
    if set(results) != ({"reject", "weak", "pool", "confirmed"} if dual else {"reject", "weak", "pool"}):
        raise ValueError("Missing decoder output")
    if dual and not results["confirmed"].get("check"):
        raise ValueError("Missing confirmation reason")
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="*", type=Path)
    parser.add_argument("--stress", action="store_true", help="Run the synthetic dual-rate matrix, emitting CSV")
    parser.add_argument("--stress-150k", action="store_true", help="Pair continuous 150 and pooled 160 kS/s on 4 ms windows")
    parser.add_argument("--stream-coherent", action="store_true", help="Test the host-only weak 4 ms coherent recovery trial")
    parser.add_argument("--cc", default="gcc")
    parser.add_argument("--profile", type=Path, help="Compare one PRF1 timing record with one RAW2 file")
    truth = parser.add_mutually_exclusive_group()
    truth.add_argument("--dark", action="store_true", help="Report any detection as a false positive")
    truth.add_argument("--bearing-deg", type=float, help="Known relative bearing, D1 = 0, CCW positive")
    args = parser.parse_args()
    if args.stream_coherent and not args.stress_150k:
        parser.error("--stream-coherent requires --stress-150k")
    if args.stress_150k:
        if args.stress:
            parser.error("Choose one stress matrix")
        args.stress = True
    if args.profile and (args.stress or len(args.files) != 1):
        parser.error("--profile requires one RAW2 capture")
    if args.stress and (args.files or args.dark or args.bearing_deg is not None):
        parser.error("--stress takes no recorded captures or ground truth")
    if not args.files and not args.stress:
        parser.error("Supply at least one SWD record or use --stress")
    if args.bearing_deg is not None and not (isfinite(args.bearing_deg) and -180 <= args.bearing_deg <= 180):
        parser.error("Use a bearing in [-180,180]")
    output, seen = [], set()
    try:
        with TemporaryDirectory() as temp:
            exe = build(args.cc, Path(temp), args.stress, args.stress_150k, args.stream_coherent)
            if args.stress:
                print(subprocess.check_output([exe], text=True), end="")
                return 0
            for path in args.files:
                data, row = read_capture(path)
                if row["sha256"] in seen:
                    raise ValueError(f"{path}: repeated snapshot")
                seen.add(row["sha256"])
                row["results"] = replay(exe, data, args.bearing_deg, args.dark)
                if args.profile:
                    with args.profile.open("rb") as f:
                        row["profile"] = check_profile(f.read(PROFILE.size + 1), data, row["results"])
                output.append(row)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
    print(json.dumps({"expected_deg": args.bearing_deg, "dark": args.dark, "captures": output},
                     ensure_ascii=False, indent=2, allow_nan=False))
    return int(any(r.get("profile", {}).get("mismatch") or any(r["rail_hits_d1_to_d8"]) or
                   any(m.get("correct") is False for m in r["results"].values())
                   for r in output))


if __name__ == "__main__":
    raise SystemExit(main())
