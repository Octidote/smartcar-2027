"""Run the MCXA153 DMA handler and foreground poll in the linked bench images.

Register values are injected. Instruction counts exclude exception entry and
return, startup, UART and memory stalls. This is not a cycle-accurate model.
"""
import argparse
import csv
import math
from pathlib import Path
import struct
import sys

from unicorn import UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
                               UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC)
from check_head_profile_arm import ROOT, load_arm
from test_head_snapshot import record

TIMER, SYSTICK = 0x40006008, 0xe000e018
DMA, ADC = 0x40081000, 0x400af000
REGIONS = (0x40004000, TIMER & ~4095, DMA, ADC, SYSTICK & ~4095)
STOP = 0xff00


def require(condition, context):
    if not condition:
        raise ValueError(context)


def chunks(data):
    words = 240 if len(data) == 9616 else 256
    for raw in struct.iter_unpack(f"<{words}H", data[16:]):
        yield struct.pack(f"<{words}I", *[(0x82000000 if i % 8 == 7 else 0x81000000 | (i % 8 << 20))
                                    | (v << 3) for i, v in enumerate(raw)])


class Bench:
    def __init__(self, path, measure=True):
        self.cpu, self.sym = load_arm(path)
        self.half = 960 if "150k" in path.name else 1024
        self.sp = self.sym["__StackTop"] - 32
        for base in REGIONS:
            self.cpu.mem_map(base, 4096)
        self.index = 0
        self.queued = "pending" in self.sym
        self.cpu.mem_write(self.sym["running"], b"\x01")
        if self.queued:
            self.call("beacon_prepare_axes", self.sym["bench_calibration"])
        if measure:
            self.cpu.hook_add(UC_HOOK_CODE, self.count)

    def count(self, cpu, address, size, context):
        self.instructions += 1

    def call(self, name, *arguments):
        self.instructions = 0
        for reg, arg in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), arguments):
            self.cpu.reg_write(reg, arg)
        self.cpu.reg_write(UC_ARM_REG_LR, STOP | 1)
        self.cpu.reg_write(UC_ARM_REG_SP, self.sp)
        self.cpu.emu_start(self.sym[name] | 1, STOP, timeout=3000000)
        require(self.cpu.reg_read(UC_ARM_REG_PC) == STOP and self.cpu.reg_read(UC_ARM_REG_SP) == self.sp, name)
        return self.cpu.reg_read(UC_ARM_REG_R0)

    def word(self, address, value):
        self.cpu.mem_write(address, struct.pack("<I", value & 0xffffffff))

    def stats(self):
        return struct.unpack("<7I", self.cpu.mem_read(self.sym["queue_stats"], 28))

    def irq(self, data, *, wrong_slot=False, late=0, error=False):
        slot = self.index & 1
        require(len(data) == self.half, "DMA half size")
        self.cpu.mem_write(self.sym["ring"] + slot * self.half, data)
        self.word(DMA + 0x30, self.sym["ring"] + (slot if wrong_slot else slot ^ 1) * self.half)
        self.word(DMA + 4, 0x80000000 if error else 0)
        self.word(DMA + 8, 1)
        self.index += 1
        self.now = 0xffffe000 + self.index * 2400 + late
        self.word(TIMER, self.now)
        stamp = (0x30000 - self.index * 19200) & 0xffffff
        self.word(SYSTICK, stamp)
        self.call("DMA_CH0_IRQHandler")
        return stamp

    def poll(self, delay=0, interrupts=()):
        self.word(TIMER, self.now + delay)
        self.cpu.mem_write(self.sp, b"\xff" * 20)
        if interrupts:
            # Pause immediately before reduction, when the source slot is
            # occupied. Interrupts run with a separate frame on the same stack.
            self.cpu.reg_write(UC_ARM_REG_SP, self.sp)
            self.cpu.reg_write(UC_ARM_REG_LR, STOP | 1)
            for reg, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3),
                                  (self.sym["bench_calibration"], self.sp, 0, self.sp + 16)):
                self.cpu.reg_write(reg, value)
            reduce = self.sym["beacon_acquire"] & ~1
            self.cpu.ctl_flush_tb()
            self.cpu.emu_start(self.sym["mcxa153_capture_poll"] | 1, reduce, timeout=3000000)
            require(self.cpu.reg_read(UC_ARM_REG_PC) == reduce, "reduction not reached")
            saved = self.cpu.context_save()
            previous = self.sp
            self.sp = self.cpu.reg_read(UC_ARM_REG_SP) - 32
            for item in interrupts:
                self.irq(item)
            self.sp = previous
            self.cpu.context_restore(saved)
            self.cpu.ctl_flush_tb()
            self.cpu.emu_start(reduce | 1, STOP, timeout=3000000)
            require(self.cpu.reg_read(UC_ARM_REG_PC) == STOP, "preempted poll did not return")
            result = self.cpu.reg_read(UC_ARM_REG_R0)
        else:
            result = self.call("mcxa153_capture_poll", self.sym["bench_calibration"], self.sp, 0, self.sp + 16)
        return result, bytes(self.cpu.mem_read(self.sp, 13)), struct.unpack("<I", self.cpu.mem_read(self.sp + 16, 4))[0]

    def discard(self, delay=0):
        status, obs, stamp = self.poll(delay)
        require(status == 2 and obs == bytes(13) and stamp == 0xffffffff, "fault leaked an observation")
        require(self.cpu.mem_read(self.sym["running"], 1) == bytes(1), "capture did not stop")


def synth150(peak, angle, hz=40000):
    data = []
    for scan in range(600):
        for ch in range(8):
            t = scan / 150000 + ch * .56e-6
            gain = max(0, math.cos(math.radians(angle) - ch * math.pi / 4))
            data.append(round(2048 + peak * gain * math.cos(math.tau * hz * t)
                              + 18 * math.sin(math.tau * 10000 * t)))
    return bytes(16) + struct.pack("<4800H", *data)


def faults(path, source=record):
    words = list(chunks(source(80, 45)))
    late = 41 if source is synth150 else 38
    for fault in ("full", "wrong_slot", "error", "timeout", "late", "tags", "fifo", "trigger", "stale"):
        b = Bench(path, False)
        # Trigger failures with a nearly complete window, never just on an empty receiver.
        for item in words[:-1]:
            b.irq(item)
            require(b.poll()[0] == 0, fault)
        last = words[-1]
        if fault == "tags":
            last = last[:-4] + bytes(4)
        b.irq(last, wrong_slot=fault == "wrong_slot", late=late if fault == "late" else 0, error=fault == "error")
        if fault in ("full", "stale"):
            for i in range(8 if fault == "full" else 7):
                b.irq(words[i])
        if fault == "fifo":
            b.word(ADC + 0x14, 2)
        if fault == "trigger":
            b.word(ADC + 0x38, 1)
        b.discard(4801 if fault == "timeout" else 2400 if fault == "stale" else 0)
        require(b.stats()[4:] == (int(fault == "full"), int(fault == "wrong_slot"), int(fault == "stale")), fault)
    b = Bench(path, False)
    b.word(b.sym["published"], 0xfffffff8)
    b.word(b.sym["consumed"], 0xfffffff8)
    b.word(b.sym["last_interrupt"], 0xffffe000)
    for i in range(0, 40, 8):
        stamps = [b.irq(item) for item in (words * 2)[i:i+8]]
        for j in range(8):
            result, obs, stamp = b.poll()
            ready = (i+j+1) % 20 == 0
            require(result == int(ready) and obs[12] == int(ready), "wrapped queue")
            require(stamp == (stamps[j] if ready else 0xffffffff), "queued timestamp")
        require(b.poll()[0] == 0, "empty queue")
    require(b.stats()[0] == 8 and b.stats()[3] == 9600, "high water or latency")
    for depth in (3, 7, 8):
        b = Bench(path, False)
        for item in words[:-1]:
            b.irq(item)
            require(b.poll()[0] == 0, "partial window")
        expected = b.irq(words[-1])
        status, obs, stamp = b.poll(interrupts=list(chunks(source(0, 0)))[:depth])
        if depth == 8:
            require(status == 2 and obs == bytes(13) and stamp == 0xffffffff and b.stats()[4] == 1,
                    "in-flight overflow forwarded an old bearing")
        else:
            require(status == 1 and obs[12] and stamp == expected and b.stats()[3] == depth * 2400,
                    "preemption changed the window timestamp")
            for _ in range(depth):
                require(b.poll()[0] == 0, "failed to drain")


def compare(directory):
    names = ("head-bench-carrier-check-reject-10k-direct-3v3.elf", "head-queued-uart-direct-3v3.elf")
    before, after = [Bench(directory / name) for name in names]
    require(not before.queued and after.queued, "wrong images")
    for peak, angle, hz in [(0, 0, 40000), (7, 45, 40000), (80, 45, 40000), (80, -165, 40000),
                            (80, 90, 40250), (80, 135, 40500), (80, 180, 40000), (80, -45, 120000),
                            (12, 0, 40000), (13, 22.5, 40000), (40, -90, 39750), (1024, 157.5, 40000)]:
        for index, data in enumerate(chunks(record(peak, angle, hz)), 1):
            row = [peak, angle, hz, index]
            outputs = []
            for bench in (before, after):
                expected = bench.irq(data)
                row.append(bench.instructions)
                result, obs, stamp = bench.poll()
                row.append(bench.instructions)
                require(result == int(index == 20) and stamp == (expected if index == 20 else 0xffffffff),
                        (peak, angle, hz, index, result, stamp))
                outputs.append(obs)
            require(outputs[0] == outputs[1], ("changed observation", row))
            require(index == 20 or outputs[0] == bytes(13), "partial window detected")
            if index == 20:
                require(bool(outputs[0][12]) == (peak >= 12 and hz != 40500), ("unexpected decision", row))
            yield [*row, outputs[0][12]]
    faults(directory / names[1])


def stream150(directory):
    path = directory / "head-uart-150k-direct-3v3.elf"
    b = Bench(path)
    for peak, angle, hz in [(0, 0, 40000), (3, 45, 40000), (7, -165, 39750), (80, 135, 40250),
                            (80, -90, 40500), (80, 90, 120000), (80, 90, 200250), (80, 90, 110000),
                            (80, 90, 190000), (1024, 157.5, 40000), (80, 0, 40000), (80, 45, 40000)]:
        raw = synth150(peak, angle, hz)
        if angle == 0 and peak:
            raw = raw[:-2] + bytes(2)  # clipped last conversion
        for index, data in enumerate(chunks(raw), 1):
            expected = b.irq(data)
            irq = b.instructions
            status, obs, stamp = b.poll()
            ready = index == 20
            require(status == int(ready) and stamp == (expected if ready else 0xffffffff), (index, hz))
            detect = ready and angle != 0 and hz in (39750, 40000, 40250, 110000, 190000)
            require(bool(obs[12]) == detect, (index, peak, angle, hz, obs))
            if detect:
                error = math.degrees(struct.unpack_from("<f", obs)[0]) - angle
                require(abs(math.remainder(error, 360)) < 8, (angle, error))
            else:
                require(obs == bytes(13), "stale output")
            yield [peak, angle, hz, index, irq, b.instructions, obs[12]]
    faults(path, synth150)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=ROOT / "firmware/head/build")
    parser.add_argument("--verify", type=Path, help="Compare instruction counts with a saved CSV")
    parser.add_argument("--rate150", action="store_true", help="Exercise the continuous 150 kS/s image")
    args = parser.parse_args()
    rows = list(stream150(args.directory) if args.rate150 else compare(args.directory))
    header = ("peak,angle,hz,chunk,queued_irq,queued_poll,detected" if args.rate150 else
              "peak,angle,hz,chunk,base_irq,base_poll,queued_irq,queued_poll,detected").split(",")
    if args.verify:
        with args.verify.open(encoding="utf-8-sig", newline="") as stream:
            require(list(csv.reader(stream)) == [header, *[list(map(str, row)) for row in rows]],
                    "saved instruction counts differ")
        print(f"Matched {len(rows)} DMA chunks. Faults, wrap and in-flight queue tests passed.")
        sys.exit(0)
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(header)
    writer.writerows(rows)
