"""Build the MCXA153VLH first-article firmware using NXP's GCC startup and linker script."""

import argparse
import os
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
    parser.add_argument("--radio-channel", type=int, choices=range(2, 81), metavar="2..80",
                        help="Build the separate J203 Si24R1 optical transmitter bench")
    parser.add_argument("--nrf24l01", action="store_true",
                        help="With --radio-channel and --direct-3v3, build the isolated 10 s NRF1 transmitter")
    parser.add_argument("--gain-profile", type=Path, help="Validated gain profile from calibrate_head_bench.py")
    parser.add_argument("--carrier-check", action="store_true", help="Enable the experimental block-phase carrier check")
    parser.add_argument("--reject-10k", action="store_true", help="UART bench only, includes the carrier phase check")
    parser.add_argument("--coherent-150k", action="store_true",
                        help="Isolated coherent 150 kS/s UART bench, dedicated session, no vehicle receiver")
    parser.add_argument("--uart-150k", action="store_true", help="Isolated 150 kS/s 4 ms UART experiment")
    parser.add_argument("--queued-uart", action="store_true",
                        help="Isolated 160 kS/s UART bench with an eight-chunk queue and trigger rejection")
    parser.add_argument("--bearing-check", action="store_true", help="Enable the experimental within-window bearing check")
    parser.add_argument("--alias-diagnostic", action="store_true", help="Build the 100 kS/s comparison for eight-channel bench captures")
    parser.add_argument("--snapshot", action="store_true", help="SWD only, capture one raw 4 ms ADC window on isolated 3.3 V")
    parser.add_argument("--dual-snapshot", action="store_true",
                        help="SWD only, pair the 160 kS/s window with a 150 kS/s confirmation")
    parser.add_argument("--sweep-snapshot", action="store_true",
                        help="SWD only, 600 capture stamps and 4800 tagged ADC samples with variable periods")
    parser.add_argument("--profile-snapshot", action="store_true",
                        help="SWD only, time the three decoders after a dual-rate capture")
    parser.add_argument("--out", type=Path, default=ROOT / "firmware/head/build")
    parser.add_argument("--reference-fold", action="store_true",
                        help="Replay only, original per-scan bins for the coherent UART experiment")
    args = parser.parse_args()
    if args.sweep_snapshot:
        permitted = {"sweep_snapshot", "direct_3v3", "sdk", "cmsis", "toolchain_bin", "out"}
        if not args.direct_3v3 or any(v for k, v in vars(args).items() if k not in permitted):
            parser.error("--sweep-snapshot requires --direct-3v3 and no other modes")
    if args.nrf24l01 and (not args.radio_channel or not args.direct_3v3 or any((
            args.alias_diagnostic, args.calibration, args.carrier_check, args.bearing_check,
            args.snapshot, args.dual_snapshot, args.profile_snapshot, args.gain_profile,
            args.reject_10k, args.queued_uart, args.uart_150k, args.coherent_150k, args.reference_fold))):
        parser.error("--nrf24l01 needs --radio-channel and --direct-3v3, without additional bench modes")
    if args.reference_fold and not args.coherent_150k:
        parser.error("--reference-fold requires --coherent-150k")
    if args.coherent_150k:
        if args.uart_150k:
            parser.error("Select one 150 kS/s decoder")
        args.uart_150k = True
    if args.uart_150k and (not args.direct_3v3 or any((
            args.queued_uart, args.snapshot, args.dual_snapshot, args.profile_snapshot,
            args.radio_channel, args.alias_diagnostic, args.calibration, args.carrier_check,
            args.reject_10k, args.bearing_check, args.gain_profile))):
        parser.error("--uart-150k needs --direct-3v3 and cannot combine with other bench modes")
    if args.queued_uart:
        if not args.direct_3v3 or any((args.snapshot, args.dual_snapshot, args.profile_snapshot,
                                      args.radio_channel, args.alias_diagnostic, args.calibration,
                                      args.bearing_check, args.gain_profile)):
            parser.error("--queued-uart needs --direct-3v3 and the default optical axes, without other outputs")
        args.reject_10k = True
    if args.profile_snapshot:
        if args.dual_snapshot:
            parser.error("Choose only one snapshot format")
        args.dual_snapshot = True
    if args.dual_snapshot:
        if args.snapshot:
            parser.error("Choose only one snapshot format")
        args.snapshot = True
    if args.snapshot:
        if not args.direct_3v3 or any((args.calibration, args.alias_diagnostic, args.radio_channel,
                                      args.carrier_check, args.bearing_check, args.gain_profile, args.reject_10k)):
            parser.error("--snapshot requires --direct-3v3 only, without any transmitter or processing options")
    if args.reject_10k:
        if args.alias_diagnostic or args.calibration or args.radio_channel:
            parser.error("--reject-10k needs the 160 kS/s UART observation bench")
        args.carrier_check = True
    if args.alias_diagnostic and (not args.calibration or args.carrier_check):
        parser.error("--alias-diagnostic requires --calibration and does not use --carrier-check")

    if args.radio_channel and (args.calibration or args.alias_diagnostic):
        parser.error("Calibration captures require UART")
    sdk = args.sdk.absolute()
    device = sdk / DEVICE
    cmsis_include = args.cmsis.absolute() / "CMSIS/Core/Include"
    out = args.out.absolute()
    linker = device / "gcc/MCXA153_flash.ld"
    vendor_sources = [
        device / "gcc/startup_MCXA153.S",
        device / "system_MCXA153.c",
        *(device / "drivers" / driver for driver in ("fsl_clock.c", "fsl_edma_soc.c", "fsl_reset.c")),
        *(sdk / "drivers" / directory / name for directory, name in DRIVERS.items()),
    ]
    project_sources = [ROOT / name for name in PROJECT_SOURCES]
    if args.sweep_snapshot:
        project_sources = [ROOT / "firmware/head/sweep_snapshot.c"]
        vendor_sources = [s for s in vendor_sources if s.name != "fsl_lpuart.c"]
    if args.uart_150k:
        project_sources[project_sources.index(ROOT / "firmware/head/beacon.c")] = ROOT / "firmware/head/beacon_150k.c"
    if args.profile_snapshot:
        project_sources.extend(ROOT / "firmware/head" / name for name in
                               ("snapshot_profile.c", "weak_carrier.c", "confirm_carrier.c"))
    if args.radio_channel:
        project_sources.extend(ROOT / "firmware/common" / name for name in ("si24_link.c", "si24_bench_bus.c"))
    for path in [linker, cmsis_include / "core_cm33.h", *vendor_sources, *project_sources]:
        if not path.is_file():
            parser.error(f"Missing build dependency: {path}")

    def run(tool, *arguments):
        name = f"arm-none-eabi-{tool}"
        executable = str(args.toolchain_bin.absolute() / name) if args.toolchain_bin else name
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
    if args.sweep_snapshot:
        common_flags.extend(("-DHEAD_BENCH_SWEEP_SNAPSHOT", "-DHEAD_BENCH_150K",
                             "-DTEST_STREAM_COHERENT", "-DHEAD_BENCH_QUEUED", "-fstack-usage"))
        stem = "head-sweep-snapshot"
    if args.snapshot:
        common_flags.extend(["-DHEAD_BENCH_SNAPSHOT", "-DHEAD_BENCH_DIAGNOSTICS"])
        stem = "head-snapshot"
        if args.dual_snapshot:
            common_flags.append("-DHEAD_BENCH_DUAL_SNAPSHOT")
            stem = "head-dual-snapshot"
    if args.profile_snapshot:
        common_flags.extend(("-DHEAD_BENCH_PROFILE", "-DHEAD_BENCH_CARRIER_CHECK",
                             "-DHEAD_BENCH_REJECT_10K", "-DTEST_PHASE_POOL", "-fstack-usage"))
        stem = "head-profile-snapshot"
    if args.radio_channel:
        common_flags.append(f"-DSI24_BENCH_CHANNEL={args.radio_channel}")
        stem += f"-radio-ch{args.radio_channel}"
        if args.nrf24l01:
            common_flags.extend(("-DRADIO_NRF24L01", "-DHEAD_BENCH_QUEUED", "-DHEAD_BENCH_REJECT_10K",
                                 "-DHEAD_BENCH_CARRIER_CHECK", "-fstack-usage"))
            stem = f"head-nrf24l01-ch{args.radio_channel}"
    if args.calibration:
        common_flags.append("-DHEAD_BENCH_DIAGNOSTICS")
    if args.carrier_check:
        common_flags.append("-DHEAD_BENCH_CARRIER_CHECK")
        stem += "-carrier-check"
    if args.reject_10k:
        common_flags.append("-DHEAD_BENCH_REJECT_10K")
        stem += "-reject-10k"
    if args.queued_uart:
        common_flags.extend(("-DHEAD_BENCH_QUEUED", "-fstack-usage"))
        stem = "head-queued-uart"
    if args.uart_150k:
        common_flags.extend(("-DHEAD_BENCH_QUEUED", "-DHEAD_BENCH_150K", "-fstack-usage"))
        stem = "head-uart-150k"
        if args.coherent_150k:
            common_flags.extend(("-DHEAD_BENCH_COHERENT", "-DTEST_STREAM_COHERENT"))
            stem = "head-coherent-150k"
            if args.reference_fold:
                common_flags.append("-DHEAD_BENCH_REFERENCE_FOLD")
                stem += "-reference"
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
        # MinGW ld can lose non-ASCII characters in GCC's implicit search
        # paths. Supply relative paths within this checkout when available.
        search = []
        if os.name == "nt" and args.toolchain_bin and not str(args.toolchain_bin.absolute()).isascii():
            tc = args.toolchain_bin.absolute().parent
            multilib = "thumb/v8-m.main/nofp"
            gcc_libs = list((tc/"lib/gcc/arm-none-eabi").glob("*/"+multilib+"/libgcc.a"))
            if len(gcc_libs)==1:
                for directory in (tc/"arm-none-eabi/lib"/multilib, gcc_libs[0].parent):
                    if directory.drive == Path.cwd().drive:
                        search.extend(("-L",os.path.relpath(directory)))
        elf = out / f"{stem}.elf"
        run("gcc", *TARGET, *search, "-nostartfiles", "--specs=nano.specs", "--specs=nosys.specs",
            "-Wl,--gc-sections", "-Wl,--defsym=__heap_size__=0",
            *(["-Wl,--defsym=__stack_size__=0xe00"] if args.profile_snapshot else []),
            "-Xlinker", "-Map", "-Xlinker",
            out / f"{stem}.map", "-T", linker, *objects, "-lm", "-o", elf)
        if args.coherent_150k or args.nrf24l01 or args.sweep_snapshot:
            # Keep named SWD records and replay symbols, omit local DWARF paths.
            run("objcopy", "--strip-debug", elf)
        run("objcopy", "-O", "binary", elf, out / f"{stem}.bin")
        run("size", elf)
    except (OSError, subprocess.CalledProcessError) as error:
        sys.exit(f"MCXA153 bench build failed: {error}")


if __name__ == "__main__":
    main()
