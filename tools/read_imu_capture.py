"""Export a frozen RT1186 calibration capture and integrate a chosen sample window."""

import argparse
import csv
import json
from math import isfinite
from pathlib import Path
import struct
import sys


HEADER = struct.Struct("<4s5I")
SAMPLE = struct.Struct("<I6fI")
COLUMNS = ("index", "time_ms", "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s",
           "accel_x_mps2", "accel_y_mps2", "accel_z_mps2", "saturated")


def read(data):
    if len(data) < HEADER.size:
        raise ValueError("Capture is shorter than its header")
    magic, version, capacity, written, frozen, _ = HEADER.unpack_from(data)
    if magic != b"SIMU" or version != 1 or len(data) != HEADER.size + capacity * SAMPLE.size:
        raise ValueError("Invalid calibration capture format or dump size")
    if frozen != 1 or not 2 <= written <= capacity:
        raise ValueError("Freeze the calibration buffer after recording at least two samples")
    samples = [SAMPLE.unpack_from(data, HEADER.size + i * SAMPLE.size) for i in range(written)]
    if any(row[-1] not in (0, 1) or not all(map(isfinite, row[1:-1])) for row in samples):
        raise ValueError("Invalid IMU samples in capture")
    return samples


def integrate(samples, first, last):
    if not 0 <= first < last < len(samples):
        raise ValueError("Use two increasing zero-based sample indices from the capture")
    window = samples[first:last + 1]
    if any(row[-1] for row in window):
        raise ValueError("Saturated IMU sample inside the selected window")
    total_ms = 0
    integral = [0.0, 0.0, 0.0]
    for previous, current in zip(window, window[1:]):
        interval_ms = (current[0] - previous[0]) & 0xffffffff
        if not 1 <= interval_ms <= 8:
            raise ValueError("Missing or irregular sample inside the selected window")
        total_ms += interval_ms
        for axis in range(3):
            integral[axis] += (previous[axis + 1] + current[axis + 1]) * interval_ms / 2000
    return {"duration_s": total_ms / 1000, **dict(zip(
        ("integral_x_rad", "integral_y_rad", "integral_z_rad"), integral, strict=True))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dump", type=Path)
    parser.add_argument("--integrate", type=int, nargs=2, metavar=("FIRST", "LAST"),
                        help="Print integrated raw gyro angles for an inclusive window")
    args = parser.parse_args()
    try:
        samples = read(args.dump.read_bytes())
        if args.integrate:
            print(json.dumps(integrate(samples, *args.integrate), indent=2))
        else:
            writer = csv.writer(sys.stdout, lineterminator="\n")
            writer.writerow(COLUMNS)
            writer.writerows((index, *sample) for index, sample in enumerate(samples))
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
