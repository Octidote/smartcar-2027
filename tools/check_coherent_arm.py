"""Replay WCH1 on a Cortex-M33 emulator. Measured instructions are not CPU cycles."""
import argparse
import csv
import math
from pathlib import Path
import struct
import subprocess
import tempfile

from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from check_head_queue_arm import ROOT, SYSTICK, Bench, chunks, faults, require, synth150
from read_head_bench import frames

NAME = "head-coherent-150k-direct-3v3"
HEADER = "case,peak,angle,hz,sequence,reason,detected,packet_hex,max_irq,max_poll,total_irq_poll,encode".split(",")


def samples():
    for angle in range(-180, 180, 45):
        for peak, hz in [(0, 40000), (2, 40000), (7, 39750), (7, 40250), (80, 40000),
                         (7, 110000), (7, 190000), (7, 120000)]:
            yield ("steady", peak, angle, hz), synth150(peak, angle, hz)
    on = synth150(80, 45)
    for label, tail in [("off", synth150(0, 45)), ("turn", synth150(80, -45))]:
        yield (label, 80, 45, 40000), on[:4816] + tail[4816:]
    for word in (0, 120, 4679, 4799):
        pos = 16 + 2 * word
        yield (f"clip{word}", 80, 45, 40000), on[:pos] + (b"\xff\x0f" if word % 2 else bytes(2)) + on[pos+2:]


def host(cc, inputs):
    with tempfile.TemporaryDirectory() as d:
        exe = Path(d) / "coherent.exe"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wshadow",
                        "-Wconversion", "-pedantic", "-Ifirmware/head", "-Ifirmware/common",
                        "-DHEAD_BENCH_QUEUED", "-DHEAD_BENCH_150K", "-DTEST_STREAM_COHERENT",
                        "-DTEST_STREAM_REASONS", "test/coherent_reference.c", "test/stream_150k.c",
                        "firmware/head/beacon_150k.c", "firmware/head/observation_link.c",
                        "firmware/common/head_link.c", "-lm", "-o", exe], cwd=ROOT, check=True)
        out = subprocess.run([exe], input=b"".join(raw[16:] for _, raw in inputs),
                             stdout=subprocess.PIPE, check=True).stdout
        return list(csv.reader(out.decode("ascii").splitlines()))


def packet(b, seq, stamp):
    require(b.call("coherent_packet", b.sp, seq, stamp, b.sp+16) == 1, "encode")
    raw = bytes(b.cpu.mem_read(b.sp+16, 16))
    row, = frames([raw[:3], raw[3:]], coherent=True)
    require(row[0] == seq and not list(frames([raw])), "session isolation")
    return raw, row


def check_faults(path):
    faults(path, synth150)
    base = 0x4009f000
    for ready, offset in [(0xc00000, 0), (0xc00000, 7), (0, 1), (0x800000, 16)]:
        b = Bench(path, False)
        b.cpu.mem_map(base, 4096)
        b.word(base+0x14, ready)
        b.cpu.mem_write(b.sp, bytes(range(16)))
        sent, ticks = [], []

        def tx(cpu, access, address, size, value, context):
            sent.append(value)

        def tick(cpu, access, address, size, value, context):
            ticks.append(address)
            b.word(SYSTICK, (-len(ticks)*12000) & 0xffffff)

        b.cpu.hook_add(UC_HOOK_MEM_READ, tick, begin=SYSTICK, end=SYSTICK+3)
        b.cpu.hook_add(UC_HOOK_MEM_WRITE, tx, begin=base+28, end=base+31)
        done = ready == 0xc00000
        require(b.call("coherent_drain", b.sp, offset) == int(done), (ready, offset))
        require(sent == (list(range(offset, 16)) if done else []), sent)
    for word in (0, 119, 120, 239):
        b = Bench(path, False)
        data = bytearray(next(chunks(synth150(80, 45))))
        data[word*4+3] ^= 128
        b.irq(bytes(data))
        b.discard()
    b = Bench(path, False)
    b.cpu.mem_write(b.sp, struct.pack("<fffB", 0.5, 20, .9, 1))
    start = 71
    for seq, (delay, age) in enumerate([(47999, 2), (48000, 3), (143999, 3), (144000, 4),
                                        (153599, 4), (153600, 0), (0, 0)], 1):
        b.word(SYSTICK, start-delay & 0xffffff)
        if seq == 7:
            b.cpu.ctl_flush_tb()
            reads = []
            def slow_encode(cpu, access, address, size, value, context):
                reads.append(address)
                if len(reads) == 2:
                    b.word(SYSTICK, start-153600 & 0xffffff)
            b.cpu.hook_add(UC_HOOK_MEM_READ, slow_encode, begin=SYSTICK, end=SYSTICK+3)
        _, row = packet(b, seq, start)
        require(row[4] == age and row[1] == int(age != 0), (seq, row))
    counters = struct.unpack("<8I", b.cpu.mem_read(b.sym["coherent_stats"], 32))
    require(counters == (7, 2, 153600, 153600, 1, 2, 2, 7), counters)


def replay(path, inputs, expected):
    b = Bench(path)
    low = b.sym["__StackLimit"]
    b.cpu.mem_write(low, b"\xa5" * (b.sp-low))
    for i, ((key, raw), (hexstr, reason, *values)) in enumerate(zip(inputs, expected, strict=True)):
        seq = (65531+i) % 65536
        irq, poll = [], []
        for j, data in enumerate(chunks(raw)):
            end = b.irq(data)
            irq.append(b.instructions)
            status, obs, timestamp = b.poll()
            poll.append(b.instructions)
            require(status == int(j == 19) and timestamp == (end if j == 19 else 0xffffffff), (j, key))
            require(j == 19 or obs == bytes(13), "early bearing")
        raw_packet, row = packet(b, seq, end)
        require(raw_packet.hex() == hexstr, (key, raw_packet.hex(), hexstr))
        require(row[1] == int(reason in ("valid", "coherent")) and row[4] == 2, (key, reason, row))
        floats = struct.unpack_from("<fff", obs)
        require(all(math.isclose(f, float(v), rel_tol=2e-6, abs_tol=2e-6)
                    for f, v in zip(floats, values, strict=True)), (key, floats, values))
        if key[0] != "steady" or key[1] == 0 or key[3] == 120000:
            require(obs == bytes(13), key)
        elif key[3] == 40000:
            require(row[1] and abs(math.remainder(row[2]-key[2], 360)) < 8, (key, row))
        yield [*key, seq, reason, row[1], raw_packet.hex(), max(irq), max(poll), sum(irq+poll), b.instructions]
    require(b.cpu.mem_read(low, 32) == b"\xa5"*32, "stack guard")
    require(b.stats()[0] == 1 and not any(b.stats()[4:]), "queue fault")
    check_faults(path)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--image", type=Path, default=ROOT / "firmware/head/build" / (NAME+".elf"))
    p.add_argument("--cc", default="gcc")
    p.add_argument("--reference-elf", type=Path)
    group = p.add_mutually_exclusive_group()
    group.add_argument("--output", type=Path)
    group.add_argument("--verify", type=Path)
    args = p.parse_args()
    inputs = list(samples())
    expected = host(args.cc, inputs)
    rows = list(replay(args.image, inputs, expected))
    if args.reference_elf:
        before = list(replay(args.reference_elf, inputs, expected))
        require(all(x[:8] == y[:8] and x[10] > y[10] for x, y in zip(before, rows, strict=True)),
                "fold comparison")
        print("IRQ+poll per window before/after", sum(x[10] for x in before)/len(rows),
              sum(x[10] for x in rows)/len(rows))
    if args.verify:
        with args.verify.open(encoding="utf-8-sig", newline="") as f:
            require(list(csv.reader(f)) == [HEADER, *[list(map(str, r)) for r in rows]], "CSV mismatch")
    if args.output:
        with args.output.open("x", encoding="utf-8", newline="") as f:
            csv.writer(f, lineterminator="\n").writerows([HEADER, *rows])
    print("Matched", len(rows), "windows. Max IRQ, poll, total IRQ+poll, encode instructions:",
          *(max(r[k] for r in rows) for k in range(8, 12)))


if __name__ == "__main__":
    main()
