"""Estimate PCB4 input levels for a confirmed single-ended encoder output."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_encoder_interface import INPUT_LEVELS


SERIES_OHM = 1_000
PULL_DOWN_OHM = 47_000
POWERED_INPUT_LEAKAGE_A = 5e-6


def bounds(data, name, minimum, maximum):
    pair = data[name]
    if (not isinstance(pair, list) or len(pair) != 2 or
            any(type(value) not in (int, float) or not isfinite(value) for value in pair) or
            not minimum <= pair[0] <= pair[1] <= maximum):
        raise ValueError(f"{name} needs ordered values between {minimum:g} and {maximum:g}")
    return pair


def loaded_voltage(source, source_resistance, series, pull_down, leakage):
    upstream = source_resistance + series
    return (source - leakage * upstream) * pull_down / (upstream + pull_down)


def assess(data, tolerance):
    mode = data["output_type"]
    if mode not in ("push_pull", "internal_pullup", "external_pullup"):
        raise ValueError("Confirm a single-ended push-pull output or a compatible internal/external pull-up")
    supply_low, supply_high = bounds(data, "high_source_v", 0, 5.5)
    resistance_low, resistance_high = bounds(data, "source_resistance_ohm", 0, 200_000)
    low_voltage = bounds(data, "low_output_v", 0, 5.5)[1]
    sink_ma = bounds(data, "sink_at_low_voltage_ma", 0, 100)[0]
    series_range = (SERIES_OHM * (1 - tolerance), SERIES_OHM * (1 + tolerance))
    down_range = (PULL_DOWN_OHM * (1 - tolerance), PULL_DOWN_OHM * (1 + tolerance))
    high_lower = min(loaded_voltage(supply_low, resistance, series, down, POWERED_INPUT_LEAKAGE_A)
                     for resistance in (resistance_low, resistance_high) for series in series_range for down in down_range)
    high_upper = max(loaded_voltage(supply_high, resistance, series, down, -POWERED_INPUT_LEAKAGE_A)
                     for resistance in (resistance_low, resistance_high) for series in series_range for down in down_range)
    low_upper = max(loaded_voltage(low_voltage, 0, series, down, -POWERED_INPUT_LEAKAGE_A)
                    for series in series_range for down in down_range)
    # The PCB pull-down assists the encoder when it asserts a low.
    pullup_sink_ma = 0.0
    if mode != "push_pull":
        if resistance_low <= 0:
            raise ValueError("The pull-up needs positive minimum resistance")
        pullup_sink_ma = 1000 * supply_high / resistance_low
    required_sink_ma = pullup_sink_ma + 1000 * POWERED_INPUT_LEAKAGE_A
    low_threshold, high_threshold = INPUT_LEVELS
    passes = (low_upper <= low_threshold and high_threshold <= high_lower and high_upper <= 5.5 and
              sink_ma >= required_sink_ma)
    return {"output_type": mode, "input_high_range_v": [high_lower, high_upper], "input_low_upper_v": low_upper,
            "assumed_input_leakage_ua": 1e6 * POWERED_INPUT_LEAKAGE_A,
            "required_sink_current_upper_ma": required_sink_ma, "available_sink_current_lower_ma": sink_ma,
            "powered_static_input_screen_pass": passes}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--pcb-resistance-tolerance-percent", type=float, default=1.0)
    args = parser.parse_args()
    if not 0 <= args.pcb_resistance_tolerance_percent <= 20:
        parser.error("Use a resistor tolerance from 0 to 20 percent")
    try:
        source = json.loads(args.source.read_text(encoding="utf-8-sig"))
        result = assess(source, args.pcb_resistance_tolerance_percent / 100)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2))
    return int(not result["powered_static_input_screen_pass"])


if __name__ == "__main__":
    raise SystemExit(main())
