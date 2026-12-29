"""Run the revision C wheel outputs in linked Cortex-M33 images, with modeled register inputs.

Temporary synthetic calibration exists only for compilation. Do not flash these images.
This does not emulate motor physics, analog pins, clocks, ISR latency or actual RF traffic.
"""
import argparse
import binascii
from io import BytesIO
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

from elftools.elf.elffile import ELFFile
from read_navigation_trace import read_trace
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_WRITE, UC_HOOK_MEM_READ
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M33, UC_ARM_REG_R0, UC_ARM_REG_R1,
                               UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK)

ROOT = Path(__file__).resolve().parents[1]
DEPS = ROOT / "tmp/rt1186-rebuild-deps"
MODES = ("wheel-bench", "wheel-loop-bench", "navigation-trial")
G1, G2, G4 = 0x47400000, 0x43810000, 0x43830000
MUX = (0x42A10048, 0x42A1004C)
PDOR, PSOR, PCOR, PDIR, ISFR = 0x40, 0x44, 0x48, 0x50, 0x120
REQUEST, PG = 1 << 12, 1 << 8
A, B = (1 << 9, 1 << 10), (1 << 6, 1 << 7)
MASK = sum(A + B)
INPUTS = ((G4, 1 << 15), (G4, 1 << 17), (G1, 1 << 6), (G1, 1 << 7), (G2, PG))
STOP = 0xF000


def check(condition, message):
    if not condition:
        raise ValueError(message)


def compile_images(folder, deps=DEPS):
    sdk = deps / "sdk"
    args = [sys.executable, str(ROOT/"tools/build_body_bench.py"),
            "--toolchain-bin", str(deps/"arm/bin"), "--out", str(folder)]
    for flag, pattern in zip(("core", "device", "examples", "components", "cmsis"),
                             ("mcuxsdk-core", "mcux-devices-rt", "mcuxsdk-examples",
                              "mcux-component", "CMSIS_5"), strict=True):
        checkout, = sdk.glob(pattern + "-*")
        args.extend(("--"+flag, str(checkout)))

    def synthetic(name, data):
        path = folder / ("synthetic-" + name + ".json")
        path.write_text(json.dumps(data), "ascii")
        return str(path)

    wheel = dict(speed_feedforward=1.2, meters_per_count=0.00012, ki=1.5, kp=0.35, static_effort=0.09)
    loop = ["--wheel-loop-config", synthetic("wheel", dict(
        target_mps=0.08, max_effort=0.3,
        left=dict(**wheel, encoder_polarity=1, dir_forward_high=True),
        right=dict(**wheel, encoder_polarity=-1, dir_forward_high=False)))]
    odometry = dict(left_meters_per_count=0.00012, right_meters_per_count=0.00012,
                    left_encoder_polarity=1, right_encoder_polarity=-1, forward_scale=1.0, yaw_arm_m=0.041,
                    gyro_bias_x_rad_s=0.0, gyro_bias_y_rad_s=0.0, gyro_bias_z_rad_s=0.0,
                    gyro_rate_error_rad_s=0.005, gyro_scale_error=0.016, distance_error_per_m=0.037,
                    residual_drift_mps=0.004, max_position_error_m=0.38, max_heading_error_rad=0.26,
                    start_x_m=0.65, start_y_m=0.65, start_heading_rad=0,
                    start_position_error_m=0.012, start_heading_error_rad=0.011)
    nav = ["--powered-navigation", *loop, "--bench-max-mps", "0.08", "--head-mount-yaw-rad", "0",
           "--odometry-profile", synthetic("odom", odometry),
           "--field-profile", synthetic("field", dict(width_m=5.5, length_m=6.5)),
           "--stop-profile", synthetic("stop", dict(stop_latency_s=0.1, brake_mps2=0.4, max_speed_mps=0.1)),
           "--head-link-profile", synthetic("transport", dict(transport_ms=20, uncertainty_ms=10))]
    for options in (["--powered-wheel"], ["--powered-wheel", *loop], nav):
        subprocess.run([*args, "--interlock-c", *options], cwd=ROOT, check=True)


def image_path(folder, i):
    return folder / f"rt1186-{MODES[i]}-interlock-c.elf"


class Runner:
    def __init__(self, data):
        elf = ELFFile(BytesIO(data))
        self.syms = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        check("rt1186_bench_interlock_ready" in self.syms, "Use a C revision fixture")
        self.cpu = uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M33)
        for address, size in ((STOP, 4096), (0x0FFE0000, 0x20000), (0x20000000, 0x20000),
                              (0x44450000, 0x10000), (0xE0000000, 0x10000), (0x42710000, 0x20000)):
            uc.mem_map(address, size)
        for base in (G1, G2, G4, 0x42A10000, 0x42680000):
            uc.mem_map(base, 4096)
        for sect in elf.iter_sections():
            if sect["sh_flags"] & 2 and sect["sh_size"] and sect["sh_type"] != "SHT_NOBITS":
                uc.mem_write(sect["sh_addr"], sect.data())
        # Only substitute the clock tree query. Run the real SDK GPIO, duty and mux functions.
        clock = self.syms["CLOCK_GetFreq"] & ~1
        uc.mem_write(clock, b"\x00\x48\x70\x47"+struct.pack("<I", 132_000_000))  # ldr r0,[pc]; bx lr
        check(clock % 4 == 0, "Unaligned clock stub")
        self.events = []
        self.clear_flags = 0
        self.inject = None
        self.events_at = 0
        self.stack_top, self.stack_limit = (self.syms[k] for k in ("__StackTop", "__StackLimit"))
        check(self.stack_top - self.stack_limit >= 8192 and self.syms["__StackStart"] <= self.stack_limit,
              "Insufficient stack")
        self.sp = self.stack_top-256
        self.low = self.sp
        # A stack memory hook can change conditional IT-block execution in Unicorn 2.1.4.
        # Paint the unused region instead. Check the lower boundary after every call.
        self.paint = bytes([0xA5]) * (self.stack_top - self.stack_limit)
        uc.mem_write(self.stack_limit, self.paint)
        uc.hook_add(UC_HOOK_MEM_WRITE, self.write, begin=0x40000000, end=0x4fffffff)
        uc.hook_add(UC_HOOK_MEM_READ, self.apply_w1c, begin=G2+ISFR, end=G2+ISFR+3)
        for port, bit in INPUTS:
            self.put(port+PDIR, self.get(port+PDIR) | bit)
        check(self.wheel("init") == 1, "Wheel bench init")
        self.expect()
        check(all(self.get(0x42A10010+i*4) == 5 for i in (6, 7, 8, 9, 10, 14, 15)), "GPIO pin mux")
        outputs = MASK | (3 << 14)
        check(self.get(G2+0x54) & (outputs | PG) == outputs, "GPIO directions")
        check(self.get(G2+PDOR) & outputs == 0, "GPIO idle levels")
        self.events.clear()

    def stack_check(self):
        painted = bytes(self.cpu.mem_read(self.stack_limit, len(self.paint)))
        used = len(painted.lstrip(b"\xa5"))
        self.low = min(self.low, self.stack_top - used)
        check(self.low - self.stack_limit >= 512, "Painted stack reserve below 512 bytes")

    def put(self, addr, data):
        self.cpu.mem_write(addr, struct.pack("<I", data & 0xffffffff))

    def get(self, addr):
        return int.from_bytes(self.cpu.mem_read(addr, 4), "little")

    def apply_w1c(self, uc, access, addr, size, value, _):
        if self.clear_flags:
            self.put(G2+ISFR, self.get(G2+ISFR) & ~self.clear_flags)
            self.clear_flags = 0

    def write(self, uc, access, addr, size, value, _):
        if addr == G2+ISFR:
            check(value == PG, "Only acknowledge the falling edge on DRV_PWR_GOOD")
            self.clear_flags = value
        for port in (G2, G4):
            if addr in (port+PSOR, port+PCOR):
                prev = self.get(port+PDOR)
                new = prev | value if addr == port+PSOR else prev & ~value
                self.put(port+PDOR, new)
                if port == G2:
                    check(new & (3 << 14) == 0, "GPIO never sources PWM high")
                    for i in range(2):
                        pair = A[i] | B[i]
                        check((new & pair) != pair, "Both legs commanded high")
                        if (prev ^ new) & pair:
                            check(self.get(MUX[i]) == 5, "Direction changed without quiescing PWM")
        if addr in MUX:
            i = MUX.index(addr)
            check(value in (1, 5), "Unexpected mux")
            if value == 1:
                check(uc.reg_read(UC_ARM_REG_PRIMASK), "PWM connected outside critical section")
                check(self.get(G2+PDOR) & (A[i] | B[i]) in (A[i], B[i]), "PWM without direction")
        if addr in (*MUX, G2+PSOR, G2+PCOR, G4+PSOR, G4+PCOR):
            self.events.append((addr, value))
            if len(self.events) == self.events_at and self.inject:
                self.inject(self)

    def call(self, name, *args):
        uc = self.cpu
        for reg, x in zip((UC_ARM_REG_R0, UC_ARM_REG_R1), args):
            uc.reg_write(reg, int.from_bytes(struct.pack("<f", x), "little") if isinstance(x, float) else x)
        uc.reg_write(UC_ARM_REG_SP, self.sp)
        uc.reg_write(UC_ARM_REG_LR, STOP | 1)
        try:
            uc.emu_start(self.syms[name] | 1, STOP, count=200000)
            self.apply_w1c(uc, None, None, None, None, None)
        except Exception as exc:
            raise ValueError(f"{name} at {uc.reg_read(UC_ARM_REG_PC):#010x} {exc}") from exc
        check(uc.reg_read(UC_ARM_REG_PC) == STOP and uc.reg_read(UC_ARM_REG_PRIMASK) == 0,
              f"{name} failed to return with IRQs restored")
        self.stack_check()
        return uc.reg_read(UC_ARM_REG_R0)

    def wheel(self, name, *args):
        return self.call("rt1186_wheel_bench_" + name, *args)

    def expect(self, left=0, right=0, mux=(5, 5)):
        actual = (self.get(G2+PDOR) & MASK, tuple(self.get(m) for m in MUX))
        check(actual == (left | right, mux), f"Expected {(left|right, mux)}, got {actual}")

    def trip(self):
        self.put(G2+ISFR, PG)
        # Stack the priority-0 handler below the deepest write seen so far plus a full basic frame.
        # Functional calls are sequential, not cycle-accurate preemption.
        saved = self.sp
        self.sp = (self.low - 32) & ~7
        self.call("GPIO2_0_IRQHandler")
        self.sp = saved
        check(self.get(G2+ISFR) == 0, "ISR left the trip pending")
        check(not self.get(G4+PDOR) & REQUEST and not self.wheel("power_good"), "ISR did not latch")
        self.expect()


def one_shot(runner, mode, command, failure=None, early_start=False):
    """Run SysTick and the real wheel driver. Feed stationary encoders and valid synthetic IMU data."""
    b = runner
    base = b.syms["rt1186_bench"]
    b.cpu.mem_write(b.syms["imu_healthy"], b"\x01")
    b.cpu.mem_write(base+44, struct.pack("<6fB3x", 0, 0, 9.80665, 0, 0, 0, 0))
    b.put(G4+PDIR, 1 << 17)
    request_at = pwm_at = None
    start = 32 if early_start else 60
    fault_at = 135
    after = {0: 1 << 4, 1: 1 << 2, 2: 1, 3: 2, 4: 1 << 6, 5: 1 << 3, 6: 1 << 10}
    for t in range(1, 191):
        if t == 25:
            b.put(base, command)
        if t == start:
            b.put(G4+PDIR, (1 << 17) | (1 << 15))
        if t > 26 and mode == 2 and t % 5 == 0:
            packet = struct.pack("<BBIHHhH", 17, 96, 1, t//5, 2, 0, 0)
            b.cpu.mem_write(STOP+128, packet+struct.pack("<H", binascii.crc_hqx(packet, 0xffff)))
            b.call("rt1186_navigation_bench_receive", STOP+128, t-1)
        if t == fault_at and failure is not None:
            if failure == 6:
                b.put(G4+PDOR, b.get(G4+PDOR) & ~REQUEST)
            elif failure == 5:
                b.cpu.mem_write(b.syms["imu_healthy"], b"\0")
            else:
                port, bit = INPUTS[failure]
                b.put(port+PDIR, b.get(port+PDIR) & ~bit)
                if failure == 4:
                    b.trip()
        if t == fault_at+2 and failure is not None:
            for port, bit in INPUTS:
                b.put(port+PDIR, b.get(port+PDIR) | bit)
            b.cpu.mem_write(b.syms["imu_healthy"], b"\x01")
        if t == fault_at+6 and failure is not None:
            b.put(base, command)
        b.put(base+12, t-1)
        b.call("SysTick_Handler")
        gate = bool(b.get(G4+PDOR) & REQUEST)
        mux = tuple(b.get(m) for m in MUX)
        if t < start+20 or early_start:
            check(not gate and mux == (5, 5), "Premature start")
        if t >= fault_at and failure is not None:
            b.expect()
            check(not gate and b.get(base+32) & after[failure], f"Fault not latched: {command}/{failure}/{t}")
        if gate:
            request_at = request_at or t
        if 1 in mux:
            check(gate and t >= request_at+4, "PWM without gate and wake delay")
            pwm_at = pwm_at or t
            if command < 8:
                side = (command-4)//2
                sel = [0, 0]
                sel[side] = (B if command % 2 else A)[side]
                b.expect(*sel, (5, 1) if side else (1, 5))
            else:
                b.expect(B[0], A[1], (1, 1))
    if early_start:
        check(request_at is None and pwm_at is None, "A premature edge should never be accepted")
    else:
        check(request_at == (95 if mode == 2 else 80) and pwm_at == request_at+(10 if mode == 2 else 4),
              f"Unexpected request/PWM timestamps {command}/{request_at}/{pwm_at}")
    if mode == 2 and failure is None:
        trace = b.syms["rt1186_navigation_trace"]
        b.put(trace+32, 1)
        b.put(base+8, 194)
        b.put(base+12, 194)
        b.call("SysTick_Handler")
        dump = bytes(b.cpu.mem_read(trace, 36+896*132))
        rows = read_trace(dump)
        check(any(row["gate_requested"] and row["reference_valid"] for row in rows) != early_start,
              "Navigation timing and gate mismatch")
        # Same packet layout in legacy, larger v6 ring dumps.
        legacy = bytearray(dump + bytes(64*132))
        struct.pack_into("<I", legacy, 8, 960)
        check(read_trace(legacy) == rows, "v6 ring compatibility")
    if failure is None:
        b.trip()
    return b.stack_top-b.low


def selectors(data):
    values = (-.21, 0., .13)
    previous = [0, 0]
    runs = 0
    runner = Runner(data)
    runner.put(G4+PDOR, REQUEST)
    for first in ((x, y) for x in values for y in values):
        for second in ((x, y) for x in values for y in values):
            for left, right in (first, first, second, second):
                current = [(B[0] if left > 0 else A[0]) if left else 0,
                           (A[1] if right > 0 else B[1]) if right else 0]
                mux = tuple(1 if bit and bit == old else 5 for old, bit in zip(previous, current))
                check(runner.wheel("update_navigation", left, right) == 1, "Valid output rejected")
                runner.expect(*current, mux)
                previous = current
                runs += 1
    for bad in (float("nan"), float("inf"), -float("inf"), .301, -.301):
        for pair in ((bad, .1), (.1, bad)):
            check(runner.wheel("update_navigation", *pair) == 0, "Out-of-range output accepted")
            runner.expect()
            check(runner.wheel("update_navigation", .1, .1) == 1, "Neutral setup failed")
            runner.expect(B[0], A[1])
            check(runner.wheel("update_navigation", .1, .1) == 1, "PWM connection failed")
            runner.expect(B[0], A[1], (1, 1))
    return runs


def edge_trials(jog, nav):
    def drop(runner, index):
        if index == 6:
            runner.put(G4+PDOR, runner.get(G4+PDOR) & ~REQUEST)
            return
        if index == 5:
            runner.put(G2+ISFR, PG)  # edge pending but level already high
            return
        port, bit = INPUTS[index]
        runner.put(port+PDIR, runner.get(port+PDIR) & ~bit)

    count = 0
    for index in range(7):
        for command in range(4, 8):
            for during in (True, False):
                b = Runner(jog)
                b.put(G4+PDOR, REQUEST)
                b.wheel("set_direction", command)
                if during:
                    b.inject = lambda r: drop(r, index)
                    b.events_at = len(b.events)+1
                else:
                    drop(b, index)
                check(b.wheel("start_pwm", command) == 0, "Jog accepted trip")
                b.expect()
                count += 1
        for event in (0, 1, 2):
            b = Runner(nav)
            b.put(G4+PDOR, REQUEST)
            check(b.wheel("update_navigation", .10, .10) == 1, "Failed to preset")
            if event:
                b.inject = lambda r: drop(r, index)
                b.events_at = len(b.events)+event
            else:
                drop(b, index)
            check(b.wheel("update_navigation", .10, .10) == 0, "Navigation accepted trip")
            b.expect()
            count += 1
    for command in range(4, 8):
        for wrong in (command ^ 1, 9, 0):
            b = Runner(jog)
            b.put(G4+PDOR, REQUEST)
            b.wheel("set_direction", command)
            check(b.wheel("start_pwm", wrong) == 0, "Wrong direction accepted")
            b.expect()
            count += 1
        b = Runner(jog)
        b.wheel("set_direction", command)
        b.put(G4+PDOR, REQUEST)
        b.trip()
        b.wheel("set_direction", command)
        check(b.wheel("start_pwm", command) == 0, "Pending latch bypassed")
        b.expect()
        count += 1
    return count


def run(folder):
    images = [image_path(folder, i).read_bytes() for i in range(3)]
    stack = {}
    sessions = 0
    for mode, commands in enumerate(((4, 5, 6, 7), (8,), (9,))):
        peaks = []
        for command in commands:
            for failure in (None, *range(7)):
                peaks.append(one_shot(Runner(images[mode]), mode, command, failure))
                sessions += 1
        stack[MODES[mode]] = max(peaks)
    one_shot(Runner(images[2]), 2, 9, early_start=True)
    return dict(test="C simulation only", runs=sessions+1, selector_updates=selectors(images[2]),
                edge_trials=edge_trials(images[0], images[2]), invalid_efforts=10,
                stack_reserved=8192, observed_bytes_including_256_reserve_and_irq=stack)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--deps", type=Path, default=DEPS)
    parser.add_argument("--existing", type=Path, help="Local synthetic C development images from this tool")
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
