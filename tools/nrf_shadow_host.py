"""Local gcc adapter shared by the replay CLI, unit tests and ARM comparison."""
from pathlib import Path
import struct
import subprocess

from build_nrf_shadow import COMMON, ROOT
import check_nrf_shadow as shadow
import check_nrf_capture as nrf

EVENT = struct.Struct("<I4B16s")
FAULT, GAP, IDLE, FRAME = range(4)
START = 0xfffffff8


def build(dirpath, physical, *, sweep=False):
    mode = "srf" if sweep else "nrf"
    exe = Path(dirpath)/(mode+("-sensors.exe" if physical else "-fixed.exe"))
    sources = [f"firmware/{p}.c" for p in COMMON if p != "common/si24_bench_bus"]
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-Wshadow",
                    "-pedantic", *(["-DSWEEP_RADIO_FIXTURE"] if sweep else []), "-DRADIO_NRF24L01", "-DSI24_BENCH_CHANNEL=42",
                    "-DNRF_SHADOW_SENSORS="+str(int(physical)), "-Ifirmware/common", "-Ifirmware/body",
                    *sources, "test/nrf_shadow_host.c", "-lm", "-o", exe], cwd=ROOT, check=True)
    return exe


def events(packets, until=10120, start=START, overrides=None, skip=()):
    buf = bytearray(struct.pack("<I", start))
    overrides = overrides or {}
    for t in range(1, until+1):
        if t in skip:
            continue
        frame = packets.get(t, b"")
        result, stop, bad, imu = overrides.get(t, (FRAME if frame else IDLE, 0, 0, 0))
        buf.extend(EVENT.pack((start+t)&nrf.MASK, result, stop, bad, imu, frame))
    return bytes(buf + EVENT.pack(0,255,0,0,0,b""))


def simulate(exe, packets, **options):
    result = subprocess.check_output([exe], input=events(packets, **options))
    return result[:shadow.SIZE], result[shadow.SIZE:]


def simulate_watch(exe, packets, *, sweep=False, **options):
    """Only the explicit --watch adapter emits the extra binary record."""
    result = subprocess.check_output([exe, "--watch"], input=events(packets, **options))
    end = shadow.SIZE + (4016 if sweep else shadow.FRAMES_SIZE)
    return result[:shadow.SIZE], result[shadow.SIZE:end], result[end:]
