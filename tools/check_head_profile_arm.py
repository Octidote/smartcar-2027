"""Run the linked Thumb decoder, not peripheral startup. Timer reads are synthetic."""
import argparse
from pathlib import Path
import struct
import sys
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_PROT_READ, UC_PROT_EXEC
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M33, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
                              UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC)

from replay_head_snapshot import ROOT, PROFILE, build, replay, check_profile

sys.path.insert(0, str(ROOT / "test"))
from test_head_snapshot import dual_record


def cases():
    for angle in range(-180, 180, 45):
        for peak, hz in [(0, 40000), (3, 40000), (7, 39750), (7, 40000), (7, 40250), (80, 40000),
                         (7, 120000), (7, 200000), (7, 280000), (7, 360000)]:
            yield (peak, hz, angle), dual_record(peak, angle, hz)[32:]
    light = dual_record(7, 45)[32:]
    yield "turn", light[:10240] + dual_record(7, -45)[10272:]
    yield "off", light[:10240] + dual_record(0, 45)[10272:]
    yield "rail1", bytes(2) + light[2:]
    yield "rail2", light[:-2] + b"\xff\x0f"


def load_arm(image):
    cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M33)
    cpu.mem_map(0, 0x10000, UC_PROT_READ | UC_PROT_EXEC)
    cpu.mem_map(0x20000000, 0x6000)
    with image.open("rb") as stream:
        elf = ELFFile(stream)
        symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        for seg in elf.iter_segments():
            if seg["p_type"] == "PT_LOAD" and seg["p_filesz"]:
                cpu.mem_write(seg["p_vaddr"], seg.data())
    return cpu, symbols


def run(image, cc):
    cpu, symbols = load_arm(image)
    if any(s.startswith(("LPUART_Init", "si24_", "observation_encode", "head_frame_encode")) for s in symbols):
        raise ValueError("Unexpected transmitter in SWD image")
    top, limit = symbols["__StackTop"], symbols["__StackLimit"]
    raw, report = symbols["head_snapshot"] + 32, symbols["head_profile"]
    stop = 0xff00
    timer = symbols["profile_time"] & ~1
    high = 0
    with tempfile.TemporaryDirectory() as folder:
        exe = build(cc, Path(folder))
        for n, (label, data) in enumerate(cases(), 1):
            cpu.mem_write(raw, data)
            cpu.mem_write(report, bytes(PROFILE.size))
            cpu.mem_write(limit - 32, b"\xa5" * (top - limit + 32))
            for reg, arg in [(UC_ARM_REG_SP, top), (UC_ARM_REG_LR, stop | 1), (UC_ARM_REG_R0, raw),
                             (UC_ARM_REG_R1, symbols["bench_calibration"]),
                             (UC_ARM_REG_R2, symbols["profile_time"] | 1), (UC_ARM_REG_R3, report)]:
                cpu.reg_write(reg, arg)
            # Stop at each timer callback and emulate its return, including a wrap.
            addr = symbols["profile_snapshot"] | 1
            for counter in range(5):
                until = timer if counter < 4 else stop
                cpu.emu_start(addr, until, timeout=3000000)
                if cpu.reg_read(UC_ARM_REG_PC) != until:
                    raise ValueError(f"Unexpected stop for {label}")
                if counter < 4:
                    cpu.reg_write(UC_ARM_REG_R0, (0xfffffff0 + (counter + 1) * 9) & 0xffffffff)
                    addr = cpu.reg_read(UC_ARM_REG_LR)
            if (cpu.reg_read(UC_ARM_REG_PC) != stop or cpu.reg_read(UC_ARM_REG_SP) != top or
                    cpu.reg_read(UC_ARM_REG_R0) != 1 or cpu.mem_read(raw, len(data)) != data):
                raise ValueError(f"Bad return or changed ADC data for {label}")
            sentinel = cpu.mem_read(limit - 32, top - limit + 32)
            if sentinel[:32] != b"\xa5" * 32:
                raise ValueError("Stack guard overwritten")
            high = max(high, len(sentinel.lstrip(b"\xa5")))
            record = bytes(cpu.mem_read(report, PROFILE.size))
            if struct.unpack_from("<4I", record) != (0, 9, 9, 9):
                raise ValueError("Timer rollover or premature commit")
            # The hardware capture caller commits PRF1 after this routine returns.
            comparison = check_profile(b"PRF1" + record[4:], data, replay(exe, data))
            if comparison["mismatch"]:
                raise ValueError(f"ARM/host mismatch {label}: {comparison}")
    print(f"ARM decoder matched {n} captures. Deepest observed stack write {high}/{top-limit} bytes."
          " Synthetic timer, no measured latency.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("--cc", default="gcc")
    args = parser.parse_args()
    run(args.image, args.cc)
