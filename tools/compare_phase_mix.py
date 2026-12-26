"""Reproducible mixed-source trials with PCB2 component extremes and simulated calibration."""
import argparse
import cmath
import csv
from math import cos, sin, tau
from pathlib import Path
from random import Random
import struct
import subprocess
import tempfile

from calibrate_scan_phase import fit, relative
from check_optical_frontend import Receiver, component_corners
from compare_scan_phase import ROOT, rows, save


def boards():
    nominal = Receiver()
    corners = list(component_corners(nominal))
    corners.sort(key=lambda r: cmath.phase(r.transimpedance(40000)/nominal.transimpedance(40000)))
    rng = Random(7890)
    return [[nominal]*8, [corners[0], corners[-1]]*4, [corners[-1], corners[0]]*4,
            *[rng.sample(corners, 8) for _ in range(5)]]


def responses(board):
    return [[r.transimpedance(hz)/Receiver().transimpedance(hz) for r in board]
            for hz in (40000,110000,190000)]


def synth_pair(gains, step, c, trial):
    rng = Random(8942+c*77+trial)
    values = []
    for rate, n, offset in [(160000, 640, 0), (150000, 288, .0041)]:
        for i in range(n):
            for j,z in enumerate(gains):
                t = i/rate+step*1e-9*j+offset
                amp = 80*max(0,cos(tau*(j-c-.5)/8))
                values.append(round(2048+amp*abs(z)*cos(tau*40000*t+trial+cmath.phase(z))+
                                    13*sin(tau*10000*t)+rng.uniform(-8,8)))
    return struct.pack("<7424H", *values)


def inputs(ids):
    boards_set = boards()
    for board_id in ids:
        gains = responses(boards_set[board_id])
        for step in (560,700):
            records = [[relative(synth_pair(gains[0], step, c, t), c) for t in range(3)] for c in range(8)]
            angles, _ = fit(records)
            coeffs = [v for band in gains for z in band for v in (z.real, z.imag)]
            yield " ".join(map(str, (board_id, step, *coeffs, *angles)))


def simulate(ids=range(8), *, margin=False, replay=False, clock="uniform", holdout=False, timer_ppm=None,
             records=None, fit_ppm=None, weak_guard=False):
    if weak_guard and (clock!="sweep" or not replay):
        raise ValueError("Weak bearing history requires a mission replay of the sweep")
    if fit_ppm is not None and (type(fit_ppm)!=int or abs(fit_ppm)>30500 or clock!="sweep"):
        raise ValueError("Use a measured sweep estimate within +/-30500 ppm")
    if timer_ppm is not None and (type(timer_ppm)!=int or abs(timer_ppm)>30000 or clock!="sweep"):
        raise ValueError("Timer sensitivity is for the sweep only, -30000..30000 ppm")
    if clock not in ("uniform","stagger","sweep"):
        raise ValueError("Unknown sampling clock")
    with tempfile.TemporaryDirectory() as folder:
        exe = Path(folder)/"mix.exe"
        subprocess.run(["gcc","-std=c11","-O2","-Werror","-Wconversion","-Wall","-Wextra","-Wshadow",
                        "-pedantic","-Ifirmware/head","-DHEAD_BENCH_QUEUED","-DHEAD_BENCH_150K",
                        "-DTEST_STREAM_COHERENT","-DTEST_SCAN_PHASE","-DTEST_PHASE_COMPARE",
                        *(["-DTEST_WEAK_GUARD"] if weak_guard else []),
                        *([f"-DTEST_SWEEP_FIT_PPM={fit_ppm}"] if fit_ppm is not None else []),
                        *([f"-DTEST_PHASE_TIMER_PPM={timer_ppm}"] if timer_ppm is not None else []),
                        *(["-DTEST_PHASE_MARGIN"] if margin else []),
                        *(["-DTEST_PHASE_HOLDOUT"] if holdout else []),
                        *(["-DTEST_MISSION_REPLAY","-Ifirmware/common","-Ifirmware/body",
                           "firmware/head/observation_link.c","firmware/common/head_link.c",
                           "firmware/body/mission.c"] if replay else []),
                        *(["-DTEST_STREAM_STAGGER"] if clock != "uniform" else []),
                        *(["-DTEST_SWEEP_CLOCK"] if clock == "sweep" else []),
                        "test/scan_phase_mix.c","test/stream_150k.c",
                        "test/sweep_clock.c" if clock == "sweep" else "firmware/head/beacon_150k.c",
                        "-lm","-o",exe],check=True,cwd=ROOT)
        if records is None:
            records = "\n".join(inputs(ids))+"\n"
        data = subprocess.check_output([exe],input=records,text=True,cwd=ROOT)
        return list(csv.DictReader(data.splitlines()))


def group(r):
    if r["image"] == "0":
        return "lamp"
    if r["lamp"] == "0":
        return "alias"
    return "mixed"


def report(data):
    by_condition = {}
    for r in data:
        key = tuple(int(r[k]) for k in ("board","step_ns","offset_hz","lamp","image_hz","image","separation_deg"))
        by_mode = by_condition.setdefault(key, {})
        if r["mode"] in by_mode:
            raise ValueError("Duplicate trial")
        by_mode[r["mode"]] = r
        if (not 0 <= int(r["longest_wrong"]) <= min(6,int(r["wrong"])) or
                not 0 <= int(r["triple_wrong"]) <= int(r["wrong"])//3 or
                (int(r["longest_wrong"]) >= 3) != (int(r["triple_wrong"]) > 0) or
                int(r["aligned"]) < 0 or int(r["seen"]) != int(r["aligned"])+int(r["wrong"]) or
                not 0 <= int(r["seen"]) <= int(r["windows"]) == 96):
            raise ValueError("Invalid counts")
    expected = set()
    for board in range(8):
        for step in (560,700):
            for level in (2,7):
                expected.add((board,step,0,level,0,0,0))
            for offset in (-200,0,200):
                for hz in (110000,190000):
                    for lamp,image,gap in ((0,3,0),(0,16,0),(7,3,90),(7,7,45),
                                           (7,7,90),(7,16,90),(7,7,180),(7,7,0)):
                        expected.add((board,step,offset,lamp,hz,image,gap))
    if by_condition.keys() != expected:
        raise ValueError("Missing conditions")
    for modes in by_condition.values():
        if modes.keys() != {"original","nominal","calibrated"}:
            raise ValueError("Missing mode")
        for r in modes.values():
            for k in ("wrong","aligned"):
                if int(r[k]) > int(modes["original"][k]):
                    raise ValueError("Veto cannot introduce observations")
    for kind in ("lamp","alias","mixed"):
        for mode in ("original","nominal","calibrated"):
            selected = [r for r in data if group(r)==kind and r["mode"]==mode]
            print(kind, mode, *(sum(int(r[k]) for r in selected)
                               for k in ("windows","aligned","wrong","triple_wrong")),
                  max(int(r["longest_wrong"]) for r in selected))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",type=Path)
    p.add_argument("--margin",action="store_true")
    p.add_argument("--generate",action="store_true")
    args = p.parse_args()
    if args.generate:
        if args.path.exists():
            p.error("Use a new path")
        result = simulate(margin=args.margin)
        report(result)
        save(args.path, [result])
    else:
        report(rows(args.path))
