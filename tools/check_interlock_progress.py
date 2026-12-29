"""Check one-sided progress faults in temporary C ELFs, never a physical harness."""
import argparse
import json
from pathlib import Path
import struct
import tempfile

from check_interlock_arm import (DEPS, G4, MUX, PDIR, PDOR, REQUEST, Runner, check,
                                 compile_images, image_path)
from check_interlock_link import send
from read_navigation_trace import read_trace


def sample(b, side, count, phase):
    # RT1186 M33 EQDCx UPOS, LPOSH, INTCTRL.SABIRQ. Preload the hold
    # register explicitly. These are CPU inputs, not simulated quadrature edges.
    eq = (0x42710000, 0x42720000)[side]
    for address, value in ((0x0c, count >> 16), (0x16, count), (0x38, 2 if phase else 0)):
        b.cpu.mem_write(eq+address, struct.pack('<H', value & 0xffff))


def trial(image, command, mode, side=0, at=166, end=560):
    b = Runner(image)
    base = b.syms["rt1186_bench"]
    trace = b.syms.get("rt1186_navigation_trace")
    b.cpu.mem_write(b.syms["imu_healthy"], b"\x01")
    b.cpu.mem_write(base+44, struct.pack("<6fB3x", 0, 0, 9.80665, 0, 0, 0, 0))
    b.put(G4+PDIR, 1 << 17)
    counts = [0, 0]
    stopped = trip = None
    peak = 0
    for t in range(1, end+1):
        if t in (25, at+300):
            b.put(base, command)
        if t == 60:
            b.put(G4+PDIR, (1 << 17) | (1 << 15))
        if command == 9 and t > 26 and t % 4 == 0:
            send(b, t-1, t//4, "")
        if t % 5 == 0:
            for i in range(2):
                step = 0 if t < 110 else 1 if t < 150 else 2
                affected = t >= at and i == side
                phase = affected and mode == "phase" and t-at < 5
                if mode == "both":
                    step = 0
                elif affected:
                    if mode == "frozen" and t < at+280:
                        step = 0
                    if mode == "short" and t < at+40:
                        step = 0
                    if mode == "wrong" and t < at+100:
                        step = -3
                    if mode == "jump" and t-at < 5:
                        step = 100
                    if mode == "chatter" and t < at+100:
                        step = (-1)**(t//5)
                counts[i] += step if i == 0 else -step
                sample(b, i, counts[i], phase)
        if t == end and command == 9:
            b.put(trace+32, 1)
        b.put(base+12, t-1)
        b.call("SysTick_Handler")
        gate = bool(b.get(G4+PDOR) & REQUEST)
        pwm = 1 in tuple(b.get(m) for m in MUX)
        guard = b.get(base+32)
        if mode in ("normal", "short") and t >= at:
            check(gate and pwm and not guard, "False trip during a brief gap")
        if t == at-1:
            check(gate and pwm and not guard, "Fixture did not reach normal drive")
        if t >= at and not gate and stopped is None:
            stopped, trip = t, guard
        if stopped is not None:
            check(not gate and not pwm and guard == trip, "Unexpected restart after trip")
        if not gate:
            b.expect()
        peak = max(peak, b.stack_top-b.low)
    if command == 9:
        rows = read_trace(bytes(b.cpu.mem_read(trace, 36+896*132)))
        fault = next((r["wheel_fault"] for r in rows if r["wheel_fault"]), 0)
    else:
        fault = b.get(b.syms["rt1186_wheel_loop_log"]+16)
    return stopped, trip, fault, peak


def run(folder):
    counts = dict(continuous=0, brief_gap=0, both_still=0, one_sided=0)
    peaks = {}
    for command in (8, 9):
        image = image_path(folder, command-7).read_bytes()
        peak = 0

        def expect(mode, stop, guard, fault, side=0, at=166):
            nonlocal peak
            result = trial(image, command, mode, side, at)
            peak = max(peak, result[3])
            check(result[:3] == (stop, guard, fault),
                  f"cmd={command} {mode} side={side} at={at} got={result} want={(stop, guard, fault)}")

        expect("normal", None, None, 0)
        counts["continuous"] += 1
        expect("both", 335 if command == 8 else 345, 512, 4)
        counts["both_still"] += 1
        # Inject at every 1 ms phase of a 5 ms control interval. All first
        # affected readings are at 170. Counts return, then a fresh request
        # arrives, neither of which may clear a guard.
        for side in range(2):
            for at in range(166, 171):
                expect("short", None, None, 0, side, at)
                counts["brief_gap"] += 1
                for mode, stop, guard, fault in (
                        ("phase", 170, 128, 0 if command == 8 else 2),
                        ("jump", 170, 512, 2),
                        ("frozen", 225, 512, 4+side),
                        ("chatter", 230, 512, 4+side),
                        ("wrong", 235, 512, 7+side)):
                    expect(mode, stop, guard, fault, side, at)
                    counts["one_sided"] += 1
        peaks[command] = peak
    return dict(test="C requests 8 and 9, synthetic EQDC, no physical stop time",
                runs=sum(counts.values()), **counts, observed_stack_bytes=peaks)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--deps", type=Path, default=DEPS)
    parser.add_argument("--existing", type=Path, help="Temporary images from check_interlock_arm")
    args = parser.parse_args()
    if args.existing:
        result = run(args.existing)
    else:
        with tempfile.TemporaryDirectory() as folder:
            compile_images(Path(folder), args.deps)
            result = run(Path(folder))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
