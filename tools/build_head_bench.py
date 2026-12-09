"""Build the MCXA153VLH first-article firmware using NXP's GCC startup and linker script."""

import argparse
from pathlib import Path
import subprocess
import sys

from calibrate_head_bench import load_gains


ROOT = Path(__file__).resolve().parents[1]
DEVICE = Path("devices/MCXA153")
DRIVERS = {
    "common": "fsl_common_arm.c",
    "ctimer": "fsl_ctimer.c",
    "edma4": "fsl_edma.c",
    "inputmux": "fsl_inputmux.c",
    "lpadc": "fsl_lpadc.c",
    "lpuart": "fsl_lpuart.c",
    "mcx_spc": "fsl_spc.c",
}
PROJECT_SOURCES = (
    "firmware/head/mcxa153_bench.c",
    "firmware/head/mcxa153_capture.c",
    "firmware/head/beacon.c",
    "firmware/head/head_battery.c",
    "firmware/head/observation_link.c",
    "firmware/common/head_link.c",
)
TARGET = ("-mcpu=cortex-m33+nodsp", "-mthumb", "-mfloat-abi=soft")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", required=True, type=Path, help="Legacy MCUXpresso SDK checkout")
    parser.add_argument("--cmsis", required=True, type=Path, help="CMSIS_5 checkout")
    parser.add_argument("--toolchain-bin", type=Path, help="Directory containing arm-none-eabi-gcc")
    parser.add_argument("--calibration", action="store_true", help="Build the eight-channel calibration UART image")
    parser.add_argument("--direct-3v3", action="store_true", help="Use isolated J201 bench supply, with J301 disconnected")
    parser.add_argument("--gain-profile", type=Path, help="Validated gain profile from calibrate_head_bench.py")
    parser.add_argument("--carrier-check", action="store_true", help="Enable the experimental block-phase carrier check")
    parser.add_argument("--bearing-check", action="store_true", help="Enable the experimental within-window bearing check")
    parser.add_argument("--alias-diagnostic", action="store_true", help="Build the 100 kS/s comparison for eight-channel bench captures")
    parser.add_argument("--out", type=Path, default=ROOT / "firmware/head/build")
    args = parser.parse_args()
    if args.alias_diagnostic and (not args.calibration or args.carrier_check):
        parser.error("--alias-diagnostic requires --calibration and does not use --carrier-check")

    sdk = args.sdk.resolve()
    device = sdk / DEVICE
    cmsis_include = args.cmsis.resolve() / "CMSIS/Core/Include"
    out = args.out.resolve()
    linker = device / "gcc/MCXA153_flash.ld"
    vendor_sources = [
        device / "gcc/startup_MCXA153.S",
        device / "system_MCXA153.c",
        *(device / "drivers" / driver for driver in ("fsl_clock.c", "fsl_edma_soc.c", "fsl_reset.c")),
        *(sdk / "drivers" / directory / name for directory, name in DRIVERS.items()),
    ]
    project_sources = [ROOT / name for name in PROJECT_SOURCES]
    for path in [linker, cmsis_include / "core_cm33.h", *vendor_sources, *project_sources]:
        if not path.is_file():
            parser.error(f"Missing build dependency: {path}")

    def run(tool, *arguments):
        name = f"arm-none-eabi-{tool}"
        executable = str(args.toolchain_bin.resolve() / name) if args.toolchain_bin else name
        subprocess.run([executable, *map(str, arguments)], check=True)

    common_flags = [
        *TARGET, "-O2", "-g", "-ffunction-sections", "-fdata-sections", "-DNDEBUG",
        "-DCPU_MCXA153VLH", "-D__START=main", "-D__STARTUP_CLEAR_BSS",
        "-I", ROOT / "firmware/common",
    ]
    driver_paths = [sdk / "drivers" / name for name in (*DRIVERS, "port")]
    for include in (device, device / "drivers", cmsis_include, *driver_paths):
        common_flags.extend(("-isystem", include))
    stem = "head-calibration" if args.calibration else "head-bench"
    if args.calibration:
        common_flags.append("-DHEAD_BENCH_DIAGNOSTICS")
    if args.carrier_check:
        common_flags.append("-DHEAD_BENCH_CARRIER_CHECK")
        stem += "-carrier-check"
    if args.bearing_check:
        common_flags.append("-DHEAD_BENCH_BEARING_CHECK")
        stem += "-bearing-check"
    if args.alias_diagnostic:
        common_flags.append("-DHEAD_BENCH_ALIAS_DIAGNOSTIC")
        stem += "-100ksps"
    if args.gain_profile:
        try:
            gains = load_gains(args.gain_profile)
        except (OSError, ValueError) as error:
            parser.error(str(error))
        common_flags.append("-DHEAD_BENCH_GAINS=" + ",".join(f"{gain:.8f}f" for gain in gains))
        stem += "-tuned"
    if args.direct_3v3:
        stem += "-direct-3v3"
        common_flags.append("-DHEAD_BENCH_DIRECT_3V3")
    warnings = ("-std=c11", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-Wshadow")

    out.mkdir(parents=True, exist_ok=True)
    objects = []
    try:
        for source in [*project_sources, *vendor_sources]:
            obj = out / (source.name + ".o")
            flags = warnings if source in project_sources else ()
            run("gcc", *common_flags, *flags, "-c", source, "-o", obj)
            objects.append(obj)
        elf = out / f"{stem}.elf"
        run("gcc", *TARGET, "-nostartfiles", "--specs=nano.specs", "--specs=nosys.specs",
            "-Wl,--gc-sections", "-Wl,--defsym=__heap_size__=0", "-Xlinker", "-Map", "-Xlinker",
            out / f"{stem}.map", "-T", linker, *objects, "-lm", "-o", elf)
        run("objcopy", "-O", "binary", elf, out / f"{stem}.bin")
        run("size", elf)
    except (OSError, subprocess.CalledProcessError) as error:
        sys.exit(f"MCXA153 bench build failed: {error}")


if __name__ == "__main__":
    main()
