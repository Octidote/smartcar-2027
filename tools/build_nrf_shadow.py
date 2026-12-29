"""Build the two receive-only CM33 RAM images for NRF1 or SRF1, using the pinned NXP SDK."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
from build_body_bench import DRIVERS, ROOT, TARGET
from verify_body_images import describe

OUT = ROOT / "firmware/body/build/nrf-shadow"
RF_OUT = ROOT / "firmware/body/build/sweep-radio"
RF_IMAGES = ["rt1186-srf1-fixed-ram","rt1186-srf1-sensors-ram"]
BASE = ROOT / "tmp/rt1186-rebuild-deps"
SDK = {
    "chip": "mcux-devices-rt-85cc37edc7b9d00a69f41b1072e8cb19ae6e5311",
    "core": "mcuxsdk-core-19b4cd9c4151edd6165306c82e750b06a9a4c54b",
    "boards": "mcuxsdk-examples-cc8974f843f496ac0ec959c55164766fd0d489bd",
    "component": "mcux-component-d22e3898220769f82d177d8c036e003be8efbad1",
    "cmsis": "CMSIS_5-5.9.0",
}
COMMON = ["common/head_link", "common/si24_link", "common/si24_bench_bus", "body/nrf_shadow",
          "body/nrf_shadow_watch", "body/mission", "body/navigation", "body/drive_control", "body/field_limit",
          "body/odometry", "body/wheel_drive", "body/beacon_range"]
PHYSICAL = ["body/rt1186_encoders", "body/imu"]
SUPPORT = ["tools/build_nrf_shadow.py", "tools/build_body_bench.py", "tools/verify_body_images.py",
           "firmware/body/rt1186_nrf_shadow.c", "firmware/body/params.h"]
IMAGES = ["rt1186-nrf1-fixed-ram", "rt1186-nrf1-sensors-ram"]


def hashes(sweep=False):
    names = SUPPORT + [f"firmware/{p}.{ext}" for p in COMMON + PHYSICAL for ext in ("c", "h")]
    if sweep:
        names.append("firmware/common/sweep_session.h")
    return {name: sha256((ROOT / name).read_bytes().replace(b"\r\n", b"\n")).hexdigest()
            for name in sorted(names)}


def build(base, out, physical, sweep=False):
    sdk = {k: base/"sdk"/v for k, v in SDK.items()}
    gcc = base/"arm/bin/arm-none-eabi-gcc"
    def run(name, *opts, capture=False):
        exe = gcc.with_name("arm-none-eabi-"+name)
        args = [os.path.relpath(a, ROOT) if isinstance(a, Path) and a.drive == ROOT.drive else str(a) for a in opts]
        return subprocess.run([exe, *args], check=True, cwd=ROOT,
                              stdout=subprocess.PIPE if capture else None, text=True).stdout
    version = run("gcc", "-dumpfullversion", capture=True).strip()
    multi = run("gcc", *TARGET, "-print-multi-directory", capture=True).strip()
    device = sdk["chip"]/"RT1180"
    chip, shared = device/"MIMXRT1186", device/"MIMXRT1189/drivers"
    board = sdk["boards"]/"_boards/frdmimxrt1186"
    clock = board/"common/clock"
    drivers = sdk["core"]/"drivers"
    sources = [ROOT/"firmware"/(s+".c") for s in COMMON + (PHYSICAL if physical else [])]
    sources.append(ROOT/"firmware/body/rt1186_nrf_shadow.c")
    active = {k:v for k,v in DRIVERS.items() if physical or k not in ("eqdc", "xbar_1", "lpi2c")}
    if "pwm" in active:
        raise ValueError("No PWM in this fixture")
    vendor = [board/"board.c", clock/"clock_config.c", chip/"gcc/startup_MIMXRT1186_cm33.S",
              chip/"system_MIMXRT1186_cm33.c",
              *(shared/name for name in ("fsl_clock.c", "fsl_dcdc.c", "fsl_pmu.c", "fsl_ele_base_api.c")),
              *(drivers/directory/name for directory, name in active.items())]
    opts = [*TARGET, "-O2", "-fstack-usage", "-ffunction-sections", "-fdata-sections", "-DNDEBUG",
            "-DCPU_MIMXRT1186CVJ8C_cm33", "-D__START=main", "-D__STARTUP_CLEAR_BSS",
            "-DRADIO_NRF24L01", "-DSI24_BENCH_CHANNEL=42", f"-DNRF_SHADOW_SENSORS={int(physical)}",
            "-I", ROOT/"firmware/common", "-I", ROOT/"firmware/body"]
    if sweep:
        opts.append("-DSWEEP_RADIO_FIXTURE")
    for path in (board, clock, sdk["component"]/"debug_console_lite", chip, device/"periph",
                 shared, sdk["cmsis"]/"CMSIS/Core/Include", *(drivers/sub for sub in active)):
        opts.extend(["-isystem", path])
    kind = (RF_IMAGES if sweep else IMAGES)[int(physical)]
    objdir = out/(kind + "-objects")
    objdir.mkdir(exist_ok=True, parents=True)
    objects = []
    for path in [*sources, *vendor]:
        obj = objdir/(path.name+".o")
        warnings = ["-std=c11", "-Wall", "-Wextra", "-Wshadow", "-Wconversion", "-Werror", "-Wframe-larger-than=1024"] if path in sources else []
        run("gcc", *opts, *warnings, "-c", path, "-o", obj)
        objects.append(obj)
    elf = out/(kind+".elf")
    run("gcc", *TARGET, "-L", base/"arm/lib/gcc/arm-none-eabi"/version/multi,
        "-L", base/"arm/arm-none-eabi/lib"/multi,
        "-nostartfiles", "--specs=nano.specs", "--specs=nosys.specs", "-Wl,--gc-sections",
        "-Wl,--defsym=__heap_size__=0", "-Wl,--defsym=__stack_size__=0x2000", "-Xlinker", "-Map", "-Xlinker", out/(kind+".map"),
        "-T", chip/"gcc/MIMXRT1186xxxxx_cm33_ram.ld", *objects, "-lm", "-o", elf)
    run("objcopy", "--strip-debug", elf)
    run("size", elf)
    symbols = {line.split()[-1] for line in run("nm", "--defined-only", elf, capture=True).splitlines() if line.split()}
    for name in ["shadow_poll", "shadow_clock", "shadow_frames", "shadow_report", "shadow_stop", "shadow_watch", "watch_step",
                 "si24_poll", "navigation_tick", "body_mission_receive", "drive_control_tick"]:
        if name not in symbols:
            raise ValueError("Missing linked symbol "+name)
    if any(name.startswith(("PWM_", "rt1186_wheel_bench_", "si24_begin_send", "si24_send",
                            "rt1186_navigation_bench_effort")) for name in symbols):
        raise ValueError("Unexpected motor or transmit symbol")
    for name in ["imu_configure", "imu_read_sample", "rt1186_encoders_sample"]:
        if (name in symbols) != physical:
            raise ValueError("Wrong sensor variant: "+name)
    return {"physical_inputs": physical, "gcc": version, **describe(elf.read_bytes())}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--deps", default=BASE, type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--sweep", action="store_true", help="Pair with SRF1 only")
    args = ap.parse_args()
    out = (args.out or (RF_OUT if args.sweep else OUT)).absolute()
    images_list = RF_IMAGES if args.sweep else IMAGES
    manifest = "srf-shadow.json" if args.sweep else "nrf-shadow.json"
    try:
        before = hashes(args.sweep)
        images = {name+".elf": build(args.deps.absolute(), out, bool(i),args.sweep) for i,name in enumerate(images_list)}
        if hashes(args.sweep) != before:
            raise ValueError("Source changed during the build")
        report = {"channel": 42, "session": "SRF1" if args.sweep else "NRF1", "motor_outputs": False, "sdk": SDK,
                  "sources_lf": before, "images": images}
        (out/manifest).write_text(json.dumps(report, indent=2)+"\n", encoding="utf8", newline="\n")
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        sys.exit(str(exc))


if __name__ == "__main__":
    main()
