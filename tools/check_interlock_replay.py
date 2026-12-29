"""Feed paired wireless observations to the C wired link guard in a temporary ELF.

Uses receive timestamps, not clocks or RF hardware. This only tests the veto.
The bench session number is substituted and its CRC is recalculated after the
original recording passes all TX, RX and task checks. Never load this on hardware.
"""
import argparse
import base64
import binascii
import json
from pathlib import Path
import struct
import tempfile

import build_shadow_watch as example
import check_shadow_watch as watch
from check_interlock_arm import DEPS, G4, PDIR, REQUEST, PDOR, Runner, check, compile_images, image_path
from check_interlock_link import ADDRESS, NAV


def sample():
    obj = json.loads(example.EXAMPLE.read_bytes())
    example.audit_sample(obj)
    buf, *pair = (base64.b64decode(obj["files"][k], validate=True) for k in example.KEYS)
    return buf, pair


def replay(image, buf, pair, *, sweep=True, physical=False):
    report, rows = watch.inspect(buf, pair, sweep=sweep, physical=physical, diagnostic=True)
    reference = report["c_link_comparison"]
    h, _ = watch.unpack(buf, sweep)
    packets = watch.short.unpack(*pair[:2], sweep=sweep)[2]
    b = Runner(image)
    base = b.syms["rt1186_bench"]
    b.cpu.mem_write(b.syms["imu_healthy"], b"\x01")
    b.cpu.mem_write(base+44, struct.pack("<6fB3x", 0, 0, 9.80665, 0, 0, 0, 0))
    b.put(G4+PDIR, 1 << 17)
    # Initialise the real navigation fixture, but never grant a start.
    for t in range(1, 26):
        if t == 25:
            b.put(base, 9)
        b.put(base+12, t-1)
        b.call("SysTick_Handler")
    check(b.get(base+4) == 6 and not b.get(base+32), "C fixture failed to start")
    # Shift the time origin to avoid a negative first time when origin=first+1.
    origin = 32
    times = [origin+watch.elapsed(p[0], h["first"])-watch.elapsed(h["origin"], h["first"])
             for p in packets]
    latched = None
    prev = pos = withheld = 0
    armed = False
    changes = []
    by_time = {origin+r["relative_ms"]: r for r in rows}

    def deliver():
        nonlocal pos
        _, seq, age, angle, q, _, _, seen, _ = packets[pos]
        head = struct.pack("<BBIHHhH", 16 | seen, q, 1, seq, age, angle, 0)
        b.cpu.mem_write(ADDRESS, head+struct.pack("<H", binascii.crc_hqx(head, 0xffff)))
        b.call(NAV+"receive", ADDRESS, times[pos])
        pos += 1

    for now in range(times[0], max(by_time)+1):
        rel = now-origin
        row = by_time.get(now)
        # A packet timestamped at a control boundary can fall either side of
        # it. Respect which packet the BFO1 trace actually observed.
        while pos < len(times) and times[pos] <= now and (not row or pos < row["sequence"]):
            deliver()
        status = b.call(NAV+"head_status", now)
        if status != prev:
            changes.append([rel, status])
            prev = status
        if status == 2 and latched is None:
            latched = rel
        if latched is not None:
            check(status == 2, "C guard recovered without reset")
        if row:
            check(pos == row["sequence"], "Different receiver order")
            if row["request"] and not armed:
                check(status == 1, "Original request without optical lock")
                b.call(NAV+"arm_link")
                armed = True
            check(row["comparison_latched"] == int(status == 2), f"Veto mismatch at {rel}")
            if row["request"]:
                check(status != 0, f"Unexpected lost lock at {rel}")
                withheld += int(status == 2)
        while pos < len(times) and times[pos] == now:
            deliver()
        check(not (b.get(G4+PDOR) & REQUEST), "Unexpected gate request")
    check(latched == reference["first_latch_ms"] and withheld == reference["withheld_ticks"],
          "ARM vs offline mismatch")
    check(pos == len(times), "Missed packets")
    b.expect()
    return dict(session=report["session"], source=report["source"], packets=pos, ticks=len(rows),
                armed_at=report["first_request_ms"], latch_ms=latched, withheld=withheld,
                states=changes, physical_stop_verified=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--deps", type=Path, default=DEPS)
    parser.add_argument("--existing", type=Path, help="Synthetic local check_interlock_arm images")
    parser.add_argument("--capture", type=Path, help="Defaults to the built-in synthetic SRF1 sample")
    parser.add_argument("--source", choices=("fixed", "sensors"))
    parser.add_argument("--session", choices=("SRF1", "NRF1"))
    args = parser.parse_args()
    if bool(args.capture) != bool(args.source) or bool(args.capture) != bool(args.session):
        parser.error("Provide capture, source and session together")
    sweep = args.session != "NRF1"
    trace = watch.load(args.capture, sweep) if args.capture else sample()
    with tempfile.TemporaryDirectory() as temp:
        folder = args.existing or Path(temp)
        if not args.existing:
            compile_images(folder, args.deps)
        result = replay(image_path(folder, 2).read_bytes(), *trace, sweep=sweep,
                        physical=args.source == "sensors")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
