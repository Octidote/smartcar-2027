"""Build the FRDM-IMXRT1186 Cortex-M33 bench ELF for debugger loading into RAM."""

import argparse
import json
from math import hypot, isclose, isfinite, pi
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
TARGET = ("-mcpu=cortex-m33", "-mthumb", "-mfloat-abi=soft")
DRIVERS = {
    "common": "fsl_common_arm.c",
    "eqdc": "fsl_eqdc.c",
    "lpi2c": "fsl_lpi2c.c",
    "lpuart": "fsl_lpuart.c",
    "rgpio": "fsl_rgpio.c",
    "cache/xcache": "fsl_cache.c",
    "trdc": "fsl_trdc.c",
    "s3mu": "fsl_s3mu.c",
    "xbar_1": "fsl_xbar.c",
}
APPROACH_OPTIONS = (
    ("--bench-max-mps", "RT1186_BENCH_MAX_SPEED_MPS", "Global speed limit for navigation observation"),
    ("--bench-no-range-mps", "RT1186_BENCH_NO_RANGE_MPS", "Speed cap without a beacon distance"),
    ("--bench-crossing-mps", "RT1186_BENCH_CROSSING_MPS", "Speed cap inside the ranged approach zone"),
    ("--bench-accel-mps2", "RT1186_BENCH_ACCEL_MPS2", "Maximum increase of the body speed command per second"),
    ("--bench-range-error-m", "RT1186_BENCH_RANGE_ERROR_M", "One-sided range error allowance"),
)
BEARING_FIELDS = (
    ("optical_error_rad", "ERROR_RAD", 0, pi / 2),
    ("optical_offset_m", "OFFSET_M", 0, None),
    ("min_baseline_m", "BASELINE_M", 0, None),
    ("parallax_margin_rad", "PARALLAX_RAD", 0, pi / 2),
    ("max_span_m", "MAX_SPAN_M", 0, None),
)
ODOMETRY_FIELDS = {
    "left_meters_per_count": (1e-7, 0.002),
    "right_meters_per_count": (1e-7, 0.002),
    "forward_scale": (0.01, 10.0),
    "yaw_arm_m": (0.001, 1.0),
    "gyro_bias_x_rad_s": (-0.25, 0.25),
    "gyro_bias_y_rad_s": (-0.25, 0.25),
    "gyro_bias_z_rad_s": (-0.25, 0.25),
    "gyro_rate_error_rad_s": (1e-6, 1.0),
    "gyro_scale_error": (1e-6, 1.0),
    "distance_error_per_m": (1e-6, 1.0),
    "residual_drift_mps": (1e-6, 1.0),
    "max_position_error_m": (1e-6, 1.0),
    "max_heading_error_rad": (1e-6, pi),
    "start_x_m": (0.0, 20.0),
    "start_y_m": (0.0, 20.0),
    "start_heading_rad": (-pi, pi),
    "start_position_error_m": (0.0, 1.0),
    "start_heading_error_rad": (0.0, pi),
}
DEFAULT_FIELD_M = (5.5, 6.5)
BENCH_FOOTPRINT_AND_MARGIN_M = 0.23
DEFAULT_ANCHOR = (0.65, 0.65, 0.01)
WHEEL_STEP_SIGNS = {"forward": (1, 1), "reverse": (-1, -1), "left": (-1, 1), "right": (1, -1)}


def read_field_profile(path):
    field = json.loads(path.read_text(encoding="utf-8"))
    dimensions_keys = {"width_m", "length_m"}
    margin_key = "boundary_margin_m"
    if not isinstance(field, dict) or field.keys() not in (dimensions_keys, dimensions_keys | {margin_key}):
        raise ValueError("Field profile needs width_m, length_m and optional boundary_margin_m")
    dimensions = (field["width_m"], field["length_m"])
    # The bench can reproduce reduced fields as well as full-size courses.
    if any(type(value) not in (int, float) or not 0.5 <= value <= 20.0 for value in dimensions):
        raise ValueError("Field dimensions must each be between 0.5 and 20 m")
    boundary_margin = field.get(margin_key, 0.0)
    if type(boundary_margin) not in (int, float) or not 0.0 <= boundary_margin < min(dimensions) / 2:
        raise ValueError("Field boundary_margin_m must be nonnegative and leave a nonempty interior")
    return dimensions, boundary_margin


def check_anchor_in_field(field_m, x_m, y_m, error_m, boundary_margin=0.0):
    width_m, length_m = field_m
    if min(x_m, y_m, width_m - x_m, length_m - y_m) - error_m <= BENCH_FOOTPRINT_AND_MARGIN_M + boundary_margin:
        raise ValueError("Starting anchor and its uncertainty overlap the bench field margin")


def odometry_definitions(path, field_m=DEFAULT_FIELD_M, boundary_margin=0.0):
    config = json.loads(path.read_text(encoding="utf-8"))
    return validate_odometry_profile(config, field_m, boundary_margin)


def validate_odometry_profile(config, field_m, boundary_margin):
    polarities = ("left_encoder_polarity", "right_encoder_polarity")
    required = ODOMETRY_FIELDS.keys() | set(polarities)
    lateral_key = "lateral_error_per_m"
    constant_scale_key = "constant_gyro_scale"
    wheel_scale_key = "constant_wheel_scale_error"
    rate_integral_key = "bound_gyro_rate_by_displacement"
    if (not isinstance(config, dict) or not required <= config.keys() or
            config.keys() - required - {lateral_key, constant_scale_key, wheel_scale_key, rate_integral_key}):
        raise ValueError("Supply exactly the documented odometry profile fields")
    definitions = []
    for key, (low, high) in ODOMETRY_FIELDS.items():
        value = config[key]
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"Odometry {key} must be between {low} and {high}")
        definitions.append(f"-DRT1186_ODOM_{key.upper()}={value:.9e}f")
    if lateral_key in config:
        value = config[lateral_key]
        if type(value) not in (int, float) or not 0 < value <= config["distance_error_per_m"]:
            raise ValueError("Odometry lateral_error_per_m must be positive and within the radial error")
        definitions.append(f"-DRT1186_ODOM_LATERAL_ERROR_PER_M={value:.9e}f")
    if constant_scale_key in config:
        value = config[constant_scale_key]
        if type(value) is not bool:
            raise ValueError("Odometry constant_gyro_scale must be true or false")
        definitions.append(f"-DRT1186_ODOM_CONSTANT_GYRO_SCALE={int(value)}")
    if wheel_scale_key in config:
        value = config[wheel_scale_key]
        if type(value) not in (int, float) or not 0 < value < 1 or not config.get(constant_scale_key):
            raise ValueError("A positive constant_wheel_scale_error below one requires constant_gyro_scale")
        definitions.append(f"-DRT1186_ODOM_CONSTANT_WHEEL_SCALE_ERROR={value:.9e}f")
    if rate_integral_key in config:
        value = config[rate_integral_key]
        if type(value) is not bool or (value and not config.get(constant_scale_key)):
            raise ValueError("Odometry bound_gyro_rate_by_displacement must be boolean and requires constant_gyro_scale when true")
        definitions.append(f"-DRT1186_ODOM_BOUND_GYRO_RATE_BY_DISPLACEMENT={int(value)}")
    for key in polarities:
        value = config[key]
        if type(value) is not int or value not in (-1, 1):
            raise ValueError(f"Odometry {key} must be -1 or 1")
        definitions.append(f"-DRT1186_ODOM_{key.upper()}={value}")
    if hypot(*(config[f"gyro_bias_{axis}_rad_s"] for axis in "xyz")) > 0.25:
        raise ValueError("Odometry gyro bias magnitude is too large for the bench")
    if (config["start_position_error_m"] >= config["max_position_error_m"] or
            not config["start_heading_error_rad"] < config["max_heading_error_rad"] < pi):
        raise ValueError("Start uncertainties must fit within the odometry budgets")
    check_anchor_in_field(field_m, config["start_x_m"], config["start_y_m"], config["start_position_error_m"], boundary_margin)
    return definitions


def bearing_definitions(path):
    config = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("Bearing range calibration must be a JSON object")
    keys = {name for name, *_ in BEARING_FIELDS} | {"window_ms"}
    if not keys <= config.keys() or config.keys() - keys - {"use_for_speed"}:
        raise ValueError("Supply exactly the documented bearing calibration fields")
    definitions = []
    for key, suffix, low, high in BEARING_FIELDS:
        value = config[key]
        if (type(value) not in (int, float) or not isfinite(value) or not low <= value < 3.4e38 or
                (key != "optical_offset_m" and value == 0) or (high is not None and value >= high)):
            raise ValueError(f"Invalid bearing range calibration value for {key}")
        definitions.append(f"-DRT1186_BEARING_{suffix}={value:.9e}f")
    window = config["window_ms"]
    use_for_speed = config.get("use_for_speed", False)
    if type(window) is not int or not 0 < window <= 0x7fffffff or type(use_for_speed) is not bool:
        raise ValueError("Bearing range window_ms must be a positive integer and use_for_speed a Boolean")
    return [*definitions, f"-DRT1186_BEARING_WINDOW_MS={window}u",
            f"-DRT1186_BEARING_USE_FOR_SPEED={int(use_for_speed)}"]


def wheel_loop_definitions(path, powered_navigation=False):
    config = json.loads(path.read_text(encoding="utf-8"))
    return wheel_profile_definitions(config, powered_navigation)


def wheel_profile_definitions(config, powered_navigation=False):
    if not isinstance(config, dict) or config.keys() != {"left", "right", "target_mps", "max_effort"}:
        raise ValueError("Wheel loop needs left, right, target_mps, and max_effort")

    def bounded(value, key, low, high):
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"Wheel loop {key} must be between {low} and {high}")
        return value

    limit = bounded(config["max_effort"], "max_effort", 0.05, 0.30)
    target = bounded(config["target_mps"], "target_mps", 0.06 if powered_navigation else 0.02, 0.15)
    mode = "RT1186_POWERED_NAVIGATION" if powered_navigation else "RT1186_WHEEL_LOOP_BENCH"
    definitions = [f"-D{mode}", f"-DWHEEL_LOOP_MAX_EFFORT={limit:.9e}f",
                   f"-DWHEEL_LOOP_TARGET_MPS={target:.9e}f"]
    fields = {"meters_per_count": (1e-7, 0.002), "static_effort": (0.0, limit - 0.01),
              "speed_feedforward": (0.001, 10.0), "kp": (0.001, 5.0), "ki": (0.001, 15.0)}
    for side in ("left", "right"):
        wheel = config[side]
        if not isinstance(wheel, dict) or wheel.keys() != fields.keys() | {"encoder_polarity", "dir_forward_high"}:
            raise ValueError(f"Wheel loop {side} needs per-wheel scale, PI, effort, and pin polarity")
        polarity, dir_high = wheel["encoder_polarity"], wheel["dir_forward_high"]
        if type(polarity) is not int or polarity not in (-1, 1) or type(dir_high) is not bool:
            raise ValueError(f"Wheel loop {side}: encoder_polarity must be -1 or 1 and dir_forward_high Boolean")
        prefix = f"WHEEL_LOOP_{side.upper()}"
        definitions.extend((f"-D{prefix}_ENCODER_POLARITY={polarity}", f"-D{prefix}_DIR_HIGH={int(dir_high)}"))
        for key, (low, high) in fields.items():
            value = bounded(wheel[key], f"{side}.{key}", low, high)
            definitions.append(f"-D{prefix}_{key.upper()}={value:.9e}f")
    return definitions


def stop_definitions(path, requested_max, requested_crossing=None):
    config = json.loads(path.read_text(encoding="utf-8"))
    fields = {"stop_latency_s": "STOP_LATENCY_S", "brake_mps2": "BRAKE_MPS2", "max_speed_mps": "MAX_SPEED_MPS"}
    direction = "stop_direction_deviation_rad"
    crossing = "crossing_speed_mps"
    if (not isinstance(config, dict) or not fields.keys() <= config.keys() or
            config.keys() - fields.keys() - {direction, crossing}):
        raise ValueError("Use a stopping or crossing-and-stopping profile")
    has_validated_crossing = crossing in config
    if direction in config:
        value = config[direction]
        if type(value) not in (int, float) or not 0 < value < pi / 2:
            raise ValueError("Invalid stop direction angular bound")
        fields[direction] = "STOP_DIRECTION_DEVIATION_RAD"
    if crossing in config:
        fields[crossing] = "CROSSING_MPS"
    for key, value in config.items():
        if type(value) not in (int, float) or not 1e-6 <= value < 1e3:
            raise ValueError(f"Invalid stop profile value for {key}")
    if crossing in config and config[crossing] > config["max_speed_mps"]:
        raise ValueError("Profile crossing speed exceeds its global speed limit")
    if requested_max is not None:
        if requested_max > config["max_speed_mps"]:
            raise ValueError("Requested speed exceeds the validated profile speed")
        config["max_speed_mps"] = requested_max
    if crossing in config:
        if requested_crossing is not None and requested_crossing > config[crossing]:
            raise ValueError("Requested crossing speed exceeds the validated crossing speed")
        config[crossing] = min(config[crossing], config["max_speed_mps"],
                               requested_crossing if requested_crossing is not None else config[crossing])
    elif requested_crossing is not None:
        fields[crossing] = "CROSSING_MPS"
        config[crossing] = requested_crossing
    definitions = [f"-DRT1186_BENCH_{suffix}={config[key]:.9e}f" for key, suffix in fields.items()]
    if has_validated_crossing:
        # A bearing-only observation could already be at the lamp.
        definitions.append("-DRT1186_BENCH_LIMIT_UNRANGED_TO_CROSSING")
    return definitions


def reverse_profile_definition(path, wheel_speed_mps, odometry):
    profile = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(profile, dict) or profile.keys() != {"reverse_timeout_ms", "covered_wheel_speed_mm_s", "encoders"}:
        raise ValueError("Use the JSON profile generated by calibrate_reverse_wait.py")
    timeout = profile["reverse_timeout_ms"]
    speed_mm_s = profile["covered_wheel_speed_mm_s"]
    if (type(timeout) is not int or not 600 <= timeout <= 5000 or
            type(speed_mm_s) is not int or not 40 <= speed_mm_s <= 450):
        raise ValueError("Invalid measured reversal timeout or wheel speed coverage")
    if wheel_speed_mps > speed_mm_s / 1000:
        raise ValueError(f"Wheel target exceeds reversal calibration coverage of {speed_mm_s} mm/s")
    encoders = profile["encoders"]
    if not isinstance(encoders, dict) or encoders.keys() != {"left", "right"}:
        raise ValueError("Reversal calibration needs both encoders")
    for side, calibration in encoders.items():
        if (not isinstance(calibration, list) or len(calibration) != 2 or
                type(calibration[0]) not in (int, float) or type(calibration[1]) is not int or
                not isclose(calibration[0], odometry[f"{side}_meters_per_count"], rel_tol=1e-8) or
                calibration[1] != odometry[f"{side}_encoder_polarity"]):
            raise ValueError(f"{side} encoder scale or polarity differs from the reversal calibration")
    return f"-DRT1186_BENCH_REVERSE_TIMEOUT_MS={timeout}u"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--core", required=True, type=Path, help="mcuxsdk-core checkout")
    parser.add_argument("--device", required=True, type=Path, help="mcux-devices-rt checkout")
    parser.add_argument("--examples", required=True, type=Path, help="mcuxsdk-examples checkout")
    parser.add_argument("--components", required=True, type=Path, help="mcux-component checkout")
    parser.add_argument("--cmsis", required=True, type=Path, help="CMSIS_5 checkout")
    parser.add_argument("--toolchain-bin", type=Path, help="Directory containing arm-none-eabi-gcc")
    parser.add_argument("--out", type=Path, default=ROOT / "firmware/body/build")
    parser.add_argument("--radio-channel", type=int, choices=range(2, 81), metavar="2..80",
                        help="Build the independent receive-only Si24R1 fixture")
    parser.add_argument("--nrf24l01", action="store_true",
                        help="With --radio-channel, build the separate NRF1 receive-only fixture")
    parser.add_argument("--powered-wheel", action="store_true", help="Build the separate powered wheel one-shot bench")
    parser.add_argument("--interlock-c", action="store_true",
                        help="Use the C-only four selector wires on J402 for an isolated wheel or navigation fixture")
    parser.add_argument("--powered-navigation", action="store_true", help="Build the calibrated low-speed powered navigation trial")
    parser.add_argument("--imu-capture", action="store_true", help="Record a continuous IMU capture for stationary/turn calibration")
    parser.add_argument("--wheel-loop-config", type=Path, help="Measured setup for the powered two-wheel fixture")
    parser.add_argument("--wheel-step-motion", choices=WHEEL_STEP_SIGNS,
                        help="Fixed direction for the two-second wheel calibration run (default: forward)")
    parser.add_argument("--wheel-jog-percent", type=int, default=15, choices=range(5, 26), metavar="5..25")
    parser.add_argument("--wheel-jog-ms", type=int, default=150, choices=range(100, 601), metavar="100..600")
    parser.add_argument("--bearing-range-config", type=Path, help="Measured bearing error limits for range diagnostics")
    parser.add_argument("--stop-profile", type=Path, help="Measured stopping or crossing-and-stopping profile")
    parser.add_argument("--bench-reverse-timeout-ms", type=int, metavar="600..5000",
                        help="Manually set the coasting deadline for powered navigation")
    parser.add_argument("--reverse-profile", type=Path, help="Measured reversal timeout and wheel speed coverage")
    parser.add_argument("--bench-reverse-trace", action="store_true",
                        help="Keep a longer navigation trace after a hold for reversal calibration")
    parser.add_argument("--shadow-arc-percent", type=int, choices=(10,20,30,40),
                        help="Interior steering coefficient in percent for unpowered comparison only")
    parser.add_argument("--shadow-interior-arc", action="store_true",
                        help="Observe interior-arc steering commands with the motor gate off")
    parser.add_argument("--head-link-profile", type=Path, help="Measured head transport delay and uncertainty")
    parser.add_argument("--head-mount-yaw-rad", type=float, help="Measured static head heading minus body heading")
    parser.add_argument("--odometry-profile", type=Path, help="Measured wheel scale, IMU error and surveyed navigation start")
    parser.add_argument("--field-profile", type=Path, help="Measured navigation field width and length in meters")
    for flag, macro, help_text in APPROACH_OPTIONS:
        parser.add_argument(flag, type=float, dest=macro, help=help_text)
    args = parser.parse_args()
    if args.nrf24l01 and not args.radio_channel:
        parser.error("--nrf24l01 requires --radio-channel for the receive-only fixture")
    if args.radio_channel and any((args.powered_navigation, args.powered_wheel, args.imu_capture,
                                   args.wheel_loop_config, args.shadow_interior_arc, args.head_link_profile,
                                   args.head_mount_yaw_rad is not None, args.odometry_profile, args.field_profile,
                                   args.stop_profile, args.bearing_range_config, args.bench_reverse_trace,
                                   any(getattr(args, name) is not None for _, name, _ in APPROACH_OPTIONS))):
        parser.error("The receive-only radio fixture cannot be combined with motion or calibration options")
    definitions = []
    if args.interlock_c:
        if not (args.powered_navigation or args.powered_wheel):
            parser.error("--interlock-c requires an isolated --powered-wheel or --powered-navigation fixture")
        definitions.append("-DRT1186_INTERLOCK_C")
    if args.shadow_arc_percent is not None and not args.shadow_interior_arc:
        parser.error("--shadow-arc-percent requires --shadow-interior-arc")
    if args.shadow_interior_arc:
        if args.powered_navigation or args.powered_wheel or args.imu_capture:
            parser.error("--shadow-interior-arc is for unpowered navigation observation")
        definitions.append("-DRT1186_SHADOW_INTERIOR_ARC")
        if args.shadow_arc_percent is not None:
            definitions.append(f"-DBODY_INTERIOR_ARC_FACTOR=0.{args.shadow_arc_percent}f")
    if args.reverse_profile is not None and (not args.powered_navigation or args.bench_reverse_timeout_ms is not None):
        parser.error("--reverse-profile requires powered navigation and is mutually exclusive with --bench-reverse-timeout-ms")
    if args.bench_reverse_timeout_ms is not None:
        if not args.powered_navigation or not 600 <= args.bench_reverse_timeout_ms <= 5000:
            parser.error("--bench-reverse-timeout-ms requires powered navigation and a timeout from 600 to 5000 ms")
        definitions.append(f"-DRT1186_BENCH_REVERSE_TIMEOUT_MS={args.bench_reverse_timeout_ms}u")
    if args.bench_reverse_trace:
        if not args.powered_navigation:
            parser.error("--bench-reverse-trace requires powered navigation")
        definitions.append("-DRT1186_REVERSE_TRACE")
    if args.powered_navigation:
        if args.powered_wheel or args.imu_capture:
            parser.error("--powered-navigation is a separate build mode")
        if not all((args.wheel_loop_config, args.odometry_profile, args.stop_profile, args.head_link_profile,
                    args.field_profile, args.head_mount_yaw_rad is not None)):
            parser.error("Powered navigation needs wheel, odometry, stopping, head timing, field and head mounting calibration")
        limit = args.RT1186_BENCH_MAX_SPEED_MPS
        if limit is None or not 0.06 <= limit <= 0.15:
            parser.error("Powered navigation needs --bench-max-mps between 0.06 and 0.15")
    if args.head_mount_yaw_rad is not None:
        if args.powered_wheel or not -pi <= args.head_mount_yaw_rad <= pi:
            parser.error("--head-mount-yaw-rad applies to navigation observation and needs an angle in ±pi")
        definitions.append(f"-DRT1186_BENCH_HEAD_MOUNT_YAW_RAD={args.head_mount_yaw_rad:.9e}f")
    if args.imu_capture:
        if args.powered_wheel:
            parser.error("--imu-capture is a no-motor calibration build")
        definitions.append("-DRT1186_IMU_CAPTURE")
    if args.wheel_loop_config and not (args.powered_wheel or args.powered_navigation):
        parser.error("--wheel-loop-config requires --powered-wheel or --powered-navigation")
    if args.wheel_step_motion and not (args.powered_wheel and args.wheel_loop_config):
        parser.error("--wheel-step-motion requires a powered-wheel build with --wheel-loop-config")
    if args.powered_wheel and args.RT1186_BENCH_ACCEL_MPS2 is not None:
        parser.error("--bench-accel-mps2 applies to navigation observation mode")
    if args.stop_profile and args.powered_wheel:
        parser.error("--stop-profile is used by navigation observation, not the powered-wheel fixtures")
    if args.odometry_profile or args.field_profile:
        if args.powered_wheel:
            parser.error("Odometry and field profiles apply to RAM-only navigation observation")
        try:
            field_m, boundary_margin = read_field_profile(args.field_profile) if args.field_profile else (DEFAULT_FIELD_M, 0.0)
            if args.odometry_profile:
                definitions.extend(odometry_definitions(args.odometry_profile, field_m, boundary_margin))
            else:
                check_anchor_in_field(field_m, *DEFAULT_ANCHOR, boundary_margin)
            if args.field_profile:
                for name, dimension in zip(("WIDTH", "LENGTH"), field_m, strict=True):
                    definitions.append(f"-DRT1186_BENCH_FIELD_{name}_M={dimension:.9e}f")
                definitions.append(f"-DRT1186_BENCH_BOUNDARY_MARGIN_M={boundary_margin:.9e}f")
        except (OSError, ValueError) as error:
            parser.error(str(error))
    if args.head_link_profile:
        try:
            profile = json.loads(args.head_link_profile.read_text(encoding="utf-8"))
            if (not isinstance(profile, dict) or profile.keys() != {"transport_ms", "uncertainty_ms"} or
                    any(type(value) is not int or value < 0 for value in profile.values()) or
                    sum(profile.values()) >= 100):
                raise ValueError("Invalid transport timing profile")
            if args.interlock_c and args.powered_navigation and sum(profile.values()) >= 60:
                raise ValueError("C navigation needs transport plus uncertainty below 60 ms")
            definitions.extend((f"-DRT1186_BENCH_HEAD_TRANSPORT_MS={profile['transport_ms']}u",
                                f"-DRT1186_BENCH_HEAD_UNCERTAINTY_MS={profile['uncertainty_ms']}u"))
        except (OSError, ValueError) as error:
            parser.error(str(error))
    for flag, macro, _ in APPROACH_OPTIONS:
        value = getattr(args, macro)
        if value is not None:
            minimum = 0.0 if macro == "RT1186_BENCH_RANGE_ERROR_M" else 1e-6
            if not isfinite(value) or not minimum <= value < 3.4e38:
                parser.error(f"{flag} must be a finite {'nonnegative' if minimum == 0 else 'positive'} value")
            if not (args.stop_profile and macro in ("RT1186_BENCH_MAX_SPEED_MPS", "RT1186_BENCH_CROSSING_MPS")):
                definitions.append(f"-D{macro}={value:.9e}f")
    if args.stop_profile:
        try:
            definitions.extend(stop_definitions(args.stop_profile, args.RT1186_BENCH_MAX_SPEED_MPS,
                                                args.RT1186_BENCH_CROSSING_MPS))
        except (OSError, ValueError) as error:
            parser.error(str(error))
    if args.bearing_range_config:
        try:
            definitions.extend(bearing_definitions(args.bearing_range_config))
        except (OSError, OverflowError, ValueError) as error:
            parser.error(str(error))
    if args.wheel_loop_config:
        try:
            wheel = json.loads(args.wheel_loop_config.read_text(encoding="utf-8"))
            definitions.extend(wheel_profile_definitions(wheel, args.powered_navigation))
            if args.powered_navigation:
                odometry = json.loads(args.odometry_profile.read_text(encoding="utf-8"))
                for side in ("left", "right"):
                    if wheel[side]["encoder_polarity"] != odometry[f"{side}_encoder_polarity"]:
                        raise ValueError(f"{side} encoder polarity disagrees between the wheel and odometry profiles")
                    if not isclose(wheel[side]["meters_per_count"], odometry[f"{side}_meters_per_count"], rel_tol=1e-8):
                        raise ValueError(f"{side} meters_per_count disagrees between the wheel and odometry profiles")
                if args.reverse_profile is not None:
                    definitions.append(reverse_profile_definition(args.reverse_profile, wheel["target_mps"], odometry))
        except (OSError, OverflowError, ValueError) as error:
            parser.error(str(error))

    # Keep an explicitly mapped Windows drive instead of expanding it back to
    # a Unicode path that the Arm linker may fail to use for its libraries.
    rt1180 = args.device.absolute() / "RT1180"
    chip = rt1180 / "MIMXRT1186"
    shared = rt1180 / "MIMXRT1189/drivers"
    drivers = args.core.absolute() / "drivers"
    board = args.examples.absolute() / "_boards/frdmimxrt1186"
    clock = board / "common/clock"
    debug_console = args.components.absolute() / "debug_console_lite"
    cmsis_include = args.cmsis.absolute() / "CMSIS/Core/Include"
    out = args.out.absolute()
    linker = chip / "gcc/MIMXRT1186xxxxx_cm33_ram.ld"
    application = [ROOT / "firmware/body" / name for name in (
        "rt1186_bench.c", "rt1186_encoders.c", "rt1186_head_bench.c", "rt1186_navigation_bench.c",
        "drive_control.c", "field_limit.c", "imu.c", "mission.c", "navigation.c", "navigation_trace.c", "beacon_range.c",
        "odometry.c", "wheel_drive.c",
    )]
    application.append(ROOT / "firmware/common/head_link.c")
    driver_sources = DRIVERS.copy()
    bench_name = "rt1186-bench"
    if args.radio_channel:
        definitions.append(f"-DSI24_BENCH_CHANNEL={args.radio_channel}")
        bench_name = f"rt1186-radio-rx-ch{args.radio_channel}"
        if args.nrf24l01:
            definitions.append("-DRADIO_NRF24L01")
            bench_name = f"rt1186-nrf24l01-rx-ch{args.radio_channel}"
        application = [ROOT / "firmware" / name for name in (
            "body/rt1186_radio_bench.c", "body/mission.c", "body/si24_observation.c",
            "common/head_link.c", "common/si24_link.c", "common/si24_bench_bus.c")]
        for name in ("eqdc", "lpi2c", "xbar_1"):
            driver_sources.pop(name)
    if args.imu_capture:
        bench_name = "rt1186-imu-capture"
    if args.powered_wheel:
        definitions.append("-DRT1186_POWERED_WHEEL_BENCH")
        definitions.extend((f"-DWHEEL_JOG_DUTY_PERCENT={args.wheel_jog_percent}",
                            f"-DWHEEL_JOG_PULSE_MS={args.wheel_jog_ms}"))
        application.append(ROOT / "firmware/body/rt1186_wheel_bench.c")
        if args.wheel_loop_config:
            application.append(ROOT / "firmware/body/rt1186_wheel_loop_bench.c")
            signs = WHEEL_STEP_SIGNS[args.wheel_step_motion or "forward"]
            for side, sign in zip(("LEFT", "RIGHT"), signs, strict=True):
                definitions.append(f"-DWHEEL_STEP_{side}_SIGN={sign}")
        driver_sources["pwm"] = "fsl_pwm.c"
        bench_name = "rt1186-wheel-loop-bench" if args.wheel_loop_config else "rt1186-wheel-bench"
    if args.powered_navigation:
        application.append(ROOT / "firmware/body/rt1186_wheel_bench.c")
        driver_sources["pwm"] = "fsl_pwm.c"
        bench_name = "rt1186-navigation-trial"
    if args.interlock_c:
        bench_name += "-interlock-c"
    vendor = [
        board / "board.c", clock / "clock_config.c",
        chip / "gcc/startup_MIMXRT1186_cm33.S", chip / "system_MIMXRT1186_cm33.c",
        *(shared / name for name in ("fsl_clock.c", "fsl_dcdc.c", "fsl_pmu.c", "fsl_ele_base_api.c")),
        *(drivers / directory / name for directory, name in driver_sources.items()),
    ]
    for path in [*application, *vendor, linker, cmsis_include / "core_cm33.h", debug_console / "fsl_debug_console.h"]:
        if not path.is_file():
            parser.error(f"Missing build dependency: {path}")

    def run(tool, *arguments):
        name = f"arm-none-eabi-{tool}"
        executable = str(args.toolchain_bin.absolute() / name) if args.toolchain_bin else name
        subprocess.run([executable, *map(str, arguments)], check=True)

    common = [
        *TARGET, "-O2", "-g", "-ffunction-sections", "-fdata-sections", "-DNDEBUG",
        "-DCPU_MIMXRT1186CVJ8C_cm33", "-D__START=main", "-D__STARTUP_CLEAR_BSS",
        "-I", ROOT / "firmware/common", *definitions,
    ]
    for include in (board, clock, debug_console, chip, rt1180 / "periph", shared, cmsis_include,
                    *(drivers / name for name in driver_sources)):
        common.extend(("-isystem", include))
    warnings = ("-std=c11", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-Wshadow")
    out.mkdir(parents=True, exist_ok=True)
    objects = []
    try:
        for source in [*application, *vendor]:
            obj = out / (source.name + ".o")
            run("gcc", *common, *(warnings if source in application else ()), "-c", source, "-o", obj)
            objects.append(obj)
        elf = out / f"{bench_name}.elf"
        # Some Windows ld builds fail to open libraries when GCC supplies an
        # absolute path containing non-ASCII characters. Use the same GCC
        # multilib via relative search paths if the toolchain is local.
        search = []
        if args.toolchain_bin and not str(args.toolchain_bin.absolute()).isascii():
            import os
            root = args.toolchain_bin.absolute().parent
            compiler = args.toolchain_bin.absolute() / "arm-none-eabi-gcc"
            def query(option):
                return subprocess.check_output([compiler,*TARGET,option],text=True).strip()
            multilib = query("-print-multi-directory")
            version = query("-dumpfullversion")
            for lib in (root/"lib/gcc/arm-none-eabi"/version,root/"arm-none-eabi/lib"):
                directory = lib/multilib
                if directory.is_dir() and directory.drive == Path.cwd().drive:
                    search.extend(["-L",os.path.relpath(directory)])
        run("gcc", *TARGET, *search, "-nostartfiles", "--specs=nano.specs", "--specs=nosys.specs",
            "-Wl,--gc-sections", "-Wl,--defsym=__heap_size__=0", "-Wl,--defsym=__stack_size__=0x2000",
            "-Xlinker", "-Map", "-Xlinker",
            out / f"{bench_name}.map", "-T", linker, *objects, "-lm", "-o", elf)
        if args.nrf24l01:
            run("objcopy", "--strip-debug", elf)
        run("size", elf)
    except (OSError, subprocess.CalledProcessError) as error:
        sys.exit(f"FRDM-IMXRT1186 bench build failed: {error}")


if __name__ == "__main__":
    main()
