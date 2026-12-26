"""Fit relative 40 kHz channel phases from adjacent-pair RAW2 records. Offline only."""
import argparse
import cmath
from hashlib import sha256
import json
import math
from pathlib import Path
import struct

from replay_head_snapshot import read_capture


def estimate(samples, rate, hz):
    """Remove DC and 10 kHz by fitting an integer number of periods."""
    n = len(samples) // 8
    if rate not in (150000,160000) or hz not in (30000,40000,50000) or n*10000 % rate or len(samples) != n*8 or n < 120:
        raise ValueError("Need whole periods of both tones")
    kernel = [cmath.exp(-1j*math.tau*hz*i/rate) for i in range(n)]
    return [2/n * sum(x*y for x,y in zip(samples[ch::8], kernel, strict=True)) for ch in range(8)]


def wrap(angle):
    return math.remainder(angle, math.tau)


def relative(raw, pair):
    if len(raw) != 14848 or not 0 <= pair < 8:
        raise ValueError("Invalid RAW2 payload or channel pair")
    readings = []
    a, b = pair, (pair+1)%8
    # Short blocks avoid the exact null of a 4 ms DFT at +/-250 Hz.
    # Never combine absolute phases across a restart.
    for rate, blocks in [(160000, [(i*160,160) for i in range(4)]), (150000, [(640,150),(790,120)])]:
        cross = []
        for start, length in blocks:
            samples = struct.unpack_from(f"<{length*8}H", raw, start*16)
            z = estimate(samples, rate, 40000)
            if min(abs(z[a]), abs(z[b])) < 12 or min(abs(z[a]),abs(z[b])) < .35*max(map(abs,z)):
                raise ValueError("Insufficient adjacent-pair response")
            # At 160 kS/s, 110 and 190 kHz fold to 50 and 30 kHz. On the
            # second rate they coincide with the 40 kHz calibration tone.
            if rate == 160000:
                for hz in (30000,50000):
                    image = estimate(samples, rate, hz)
                    if any(abs(image[ch]) > .15*abs(z[ch]) for ch in (a,b)):
                        raise ValueError("30/50 kHz contamination in phase calibration")
            cross.append(z[b]*z[a].conjugate())
        mean = cmath.phase(sum(cross))
        if max(abs(wrap(cmath.phase(v)-mean)) for v in cross) > math.radians(5):
            raise ValueError("Channel phase changed within a snapshot")
        readings.append(mean)
    if abs(wrap(readings[0]-readings[1])) > math.radians(5):
        raise ValueError("Incompatible phase between the two rates")
    return readings[1]


def fit(pairs):
    if len(pairs) != 8 or any(len(p) < 3 for p in pairs):
        raise ValueError("Require at least three records per adjacent pair")
    edges = []
    for group in pairs:
        if not all(map(math.isfinite, group)):
            raise ValueError("Invalid phase")
        mean = cmath.phase(sum(cmath.exp(1j*x) for x in group))
        if max(abs(wrap(x-mean)) for x in group) > math.radians(3):
            raise ValueError("Inconsistent repeats")
        edges.append(mean)
    closure = wrap(sum(edges))
    if abs(closure) > math.radians(6):
        raise ValueError("D8 to D1 loop disagrees with other pairs")
    angles = [0.]
    for edge in edges[:7]:
        angles.append(wrap(angles[-1]+edge-closure/8))
    return angles, closure


def collect(folder, minimum):
    expected = {f"D{c+1}-D{1+(c+1)%8}" for c in range(8)}
    if not folder.is_dir() or {d.name for d in folder.iterdir() if d.is_dir()} != expected:
        raise ValueError("Expected eight adjacent-pair directories D1-D2 through D8-D1")
    if list(folder.glob("*.bin")):
        raise ValueError("Place each capture inside its adjacent-pair directory")
    return read_pairs(folder, minimum)


def read_pairs(folder, minimum):
    hashes, pairs = {}, []
    for c in range(8):
        name = f"D{c+1}-D{1+(c+1)%8}"
        group = []
        for path in sorted((folder/name).glob("*.bin")):
            raw, info = read_capture(path)
            if info["format"] != "RAW2" or any(info["rail_hits_d1_to_d8"]):
                raise ValueError(f"{path}: need unclipped RAW2")
            # A changed gap header must not turn one ADC payload into a repeat.
            digest = sha256(raw).hexdigest()
            if digest in hashes.values():
                raise ValueError(f"{path}: duplicate input")
            hashes[path.relative_to(folder).as_posix()] = digest
            group.append(relative(raw, c))
        if len(group) < minimum:
            raise ValueError(f"{name}: need at least {minimum} independent RAW2 captures")
        pairs.append(group)
    return hashes, pairs


def calibrate(folder, holdout=None):
    hashes, pairs = collect(folder, 3)
    angles, closure = fit(pairs)
    extra = {}
    if holdout is not None:
        unseen, trials = collect(holdout, 1)
        if set(hashes.values()) & set(unseen.values()):
            raise ValueError("Calibration and validation share ADC data")
        residuals = [max(abs(math.degrees(wrap(v-angles[(c+1)%8]+angles[c]))) for v in group)
                     for c, group in enumerate(trials)]
        if max(residuals) > 5:
            raise ValueError("Validation residual exceeds 5 deg at D"+str(residuals.index(max(residuals))+1))
        extra = dict(holdout_max_deg=residuals, holdout_payload_sha256=unseen)
    return dict(phase_deg=[math.degrees(x) for x in angles], loop_error_deg=math.degrees(closure),
                records=len(hashes), payload_sha256=hashes, **extra)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory", type=Path)
    p.add_argument("--holdout", type=Path, help="Independent RAW2 captures at the same eight positions")
    args = p.parse_args()
    try:
        print(json.dumps(calibrate(args.directory, args.holdout), indent=2))
    except (ValueError, OSError) as e:
        p.error(str(e))
