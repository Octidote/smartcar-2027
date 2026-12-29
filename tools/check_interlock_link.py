"""Inject head-link faults into a temporary RT1186 C navigation ELF. No device I/O."""

import argparse
import binascii
import json
from pathlib import Path
import struct
import tempfile

from check_interlock_arm import (DEPS, G4, MUX, PDIR, PDOR, REQUEST, STOP,
                                 Runner, check, compile_images, image_path)

LINK = 1 << 5
ADDRESS = STOP + 128
# RT1186 SDK M33 LPUART1 non-secure registers. Present one byte per IRQ.
UART = 0x44380000
STAT, DATA, WATER = UART+0x14, UART+0x1C, UART+0x2C
NAV = "rt1186_navigation_bench_"


def send(b, ms, seq, mode):
    if mode == "overrun":
        b.put(STAT, 1 << 19)
        b.call("LPUART1_IRQHandler")
        b.put(STAT, 0)
    elif mode == "uart":
        b.call(NAV + "link_error")
    elif mode == "bad":
        b.call(NAV + "note_bad_candidates", 1)
    elif mode != "silence":
        flags, quality, session, age, angle = 17, 96, 1, 2, 0
        if mode == "dark":
            flags, quality = 16, 0
        elif mode == "weak":
            quality = 54
        elif mode == "jump":
            angle = 4501
        elif mode == "duplicate":
            seq -= 1
        elif mode == "replay":
            seq -= 2
        elif mode == "session":
            session += 1
        elif mode == "old":
            age = 30  # 30 ms plus a conservative transport bound of 20 + 10 ms
        elif mode == "expired":
            age = 70
        elif mode == "near":
            age = 27
        elif mode == "burst":
            send(b, ms, seq, "")
            seq += 1
        frame = struct.pack("<BBIHHhH", flags, quality, session, seq % 65536, age, angle, 0)
        crc = binascii.crc_hqx(frame, 0xffff) ^ int(mode in ("crc", "wire_crc"))
        data = frame + struct.pack("<H", crc)
        if mode.startswith("wire"):
            for byte in data:
                b.put(DATA, byte)
                b.put(WATER, 1 << 24)
                b.call("LPUART1_IRQHandler")
            b.put(WATER, 0)
        else:
            b.cpu.mem_write(ADDRESS, data)
            b.call(NAV + "receive", ADDRESS, ms)
        if mode == "bad_after":
            b.call(NAV + "note_bad_candidates", 1)


def trial(image, mode, phase=0, before=False, wrap=False):
    """Logical ms. A packet just before SysTick(t) carries the previous clock value t-1."""
    b = Runner(image)
    base = b.syms["rt1186_bench"]
    b.cpu.mem_map(UART, 4096)
    b.put(b.syms["clock_ms"], base+8)
    b.cpu.mem_write(b.syms["imu_healthy"], b"\x01")
    b.cpu.mem_write(base+44, struct.pack("<6fB3x", 0, 0, 9.80665, 0, 0, 0, 0))
    b.put(G4+PDIR, 1 << 17)
    event = (90 if before else 130) + phase
    seq = 65516 if wrap else 0
    readings = {}
    for t in range(1, 236):
        if t == 25:
            b.put(base, 9)
        if t == 60:
            b.put(G4+PDIR, (1 << 17) | (1 << 15))
        if t > 26 and (t-phase) % 5 == 0:
            seq += 1
            what = mode if t == event else ""
            if mode == "silence" and event <= t < event + 80:
                what = "silence"
            if mode == "short" and event <= t < event + 10:
                what = "silence"
            if mode == "boundary" and event <= t < event + 15:
                what = "silence"
            if mode == "dark_off" and event <= t < event + 40:
                what = "dark" if t == event else "silence"
            if mode == "one" and t == event:
                what = "silence"
            if mode == "burst" and t == event:
                seq += 1
            send(b, t-1, seq-int(what == "burst"), what)
        if t == event + 25 and not before:
            b.put(base, 9)  # another request must not clear the latch
        b.put(base+12, t-1)
        b.call("SysTick_Handler")
        gate = bool(b.get(G4+PDOR) & REQUEST)
        mux = tuple(b.get(m) for m in MUX)
        readings[t] = gate, 1 in mux, b.get(base+32)
        if not gate:
            b.expect()
    return event, readings


def edges(event, readings):
    return [(t, int(g), int(p), f"0x{m:x}") for t, (g, p, m) in readings.items()
            if t > 1 and readings[t-1] != (g, p, m)]


def run(image):
    hard = ("uart", "overrun", "bad", "bad_after", "crc", "wire_crc", "duplicate",
            "replay", "session", "old", "expired", "near", "silence", "boundary", "dark_off")
    soft = {"dark": (0, 15), "weak": (0, 15), "jump": (0, 15),
            "burst": (0, 10), "short": (10, 20)}
    counts = dict(latched=0, reacquired=0, pre_gate=0, continuous=0)
    for phase in range(5):
        for mode in hard:
            event, states = trial(image, mode, phase)
            key = f"{phase}/{mode} {edges(event, states)}"
            # Last good packet is stamped event-6. A dark packet at event-1
            # replaces it only in dark_off. 'near' has 3 ms of age left.
            latch = event + dict(near=2, silence=14, boundary=14, dark_off=19).get(mode, 0)
            drop = event if mode in ("dark_off", "near") else latch
            check(states[drop-1] == (True, True, 0), key)
            for t in range(drop, 236):
                check(states[t] == (False, False, LINK if t >= latch else 0), key)
            counts["latched"] += 1

        for mode, (after, lock) in soft.items():
            event, states = trial(image, mode, phase)
            key = f"{phase}/{mode} {edges(event, states)}"
            drop = event + after
            rearm = ((event+lock+4)//5)*5
            check(states[drop-1] == (True, True, 0), key)
            for t in range(drop, 236):
                check(states[t] == (t >= rearm, t >= rearm+10, 0), key)
            counts["reacquired"] += 1

        for mode in ("wire_crc", "uart", "old", "bad_after", "session", "silence"):
            event, states = trial(image, mode, phase, before=True)
            key = f"{phase}/{mode} before gate {edges(event, states)}"
            rearm = ((event+(90 if mode == "silence" else 15)+4)//5)*5
            for t, state in states.items():
                check(state == (t >= rearm, t >= rearm+10, 0), key)
            counts["pre_gate"] += 1

        for mode, wrap in (("", False), ("one", False), ("wire", False), ("", True)):
            event, states = trial(image, mode, phase, wrap=wrap)
            for t, state in states.items():
                check(state == (t >= 95, t >= 105, 0), f"{phase}/{mode}/{wrap}/{t} {state}")
            counts["continuous"] += 1

    return dict(test="C request 9 only, simulated registers, no physical stop time",
                runs=sum(counts.values()), **counts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--deps", type=Path, default=DEPS)
    parser.add_argument("--existing", type=Path, help="Temporary images from check_interlock_arm")
    args = parser.parse_args()
    if args.existing:
        result = run(image_path(args.existing, 2).read_bytes())
    else:
        with tempfile.TemporaryDirectory() as folder:
            compile_images(Path(folder), args.deps)
            result = run(image_path(Path(folder), 2).read_bytes())
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
