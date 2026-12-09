"""Check whether a measured pair of pulleys can share the side-belt plane."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_motor_packaging import BELT_WIDTH_MM, MOTOR_FACE_FROM_BELT_MM


def interval(data, key):
    value = data[key]
    if (not isinstance(value, list) or len(value) != 2 or
            any(type(v) not in (int, float) or not isfinite(v) or abs(v) > 200 for v in value) or value[0] >= value[1]):
        raise ValueError(f"{key} needs two ordered millimetre coordinates")
    return value


def pulley_planes(data, uncertainty):
    shaft_lo, shaft_hi = interval(data, "shaft_land_mm")
    screw_lo, screw_hi = interval(data, "shaft_setscrew_land_mm")
    hub_lo, hub_hi = interval(data, "pulley_bore_from_groove_mm")
    tip_lo, tip_hi = interval(data, "setscrew_contact_from_groove_mm")
    outer_lo, outer_hi = interval(data, "pulley_envelope_from_groove_mm")
    if not (shaft_lo <= screw_lo < screw_hi <= shaft_hi and
            outer_lo <= hub_lo < hub_hi <= outer_hi and hub_lo <= tip_lo < tip_hi <= hub_hi and outer_lo < 0 < outer_hi):
        raise ValueError("Keep the screw contact inside the support land or pulley bore and the pulley dimensions inside its envelope")
    groove = data["tooth_face_width_mm"]
    if type(groove) not in (float, int) or not isfinite(groove) or not 0 < groove <= outer_hi - outer_lo + 2 * uncertainty:
        raise ValueError("Supply a positive tooth-face width within the pulley envelope")

    # Both the shaft and the pulley edge can be off by one allowance.
    center_lo = max(shaft_lo - hub_lo, screw_lo - tip_lo) + 2 * uncertainty
    center_hi = min(shaft_hi - hub_hi, screw_hi - tip_hi) - 2 * uncertainty
    feasible = center_lo <= center_hi
    return {"groove_center_range_mm": [center_lo, center_hi],
            "shaft_and_setscrew_fit": feasible,
            "tooth_face_lower_mm": groove - uncertainty,
            "envelope_from_groove_mm": [outer_lo, outer_hi],
            "groove_covers_nominal_belt": groove - uncertainty >= BELT_WIDTH_MM}


def assess(measurements, uncertainty):
    pulleys = {part: pulley_planes(measurements[part], uncertainty) for part in ("motor", "wheel")}
    lower = max(pulley["groove_center_range_mm"][0] for pulley in pulleys.values())
    upper = min(pulley["groove_center_range_mm"][1] for pulley in pulleys.values())
    shared = lower <= upper and all(pulley["groove_covers_nominal_belt"] for pulley in pulleys.values())
    chosen = min(upper, max(lower, MOTOR_FACE_FROM_BELT_MM)) if shared else None
    if chosen is not None:
        for pulley in pulleys.values():
            low, high = pulley["envelope_from_groove_mm"]
            pulley["installed_axial_envelope_mm"] = [chosen + low - uncertainty, chosen + high + uncertainty]
    return {"pulleys": pulleys, "common_groove_center_range_mm": [lower, upper] if lower <= upper else None,
            "cad_plane_from_motor_face_mm": MOTOR_FACE_FROM_BELT_MM, "trial_plane_from_motor_face_mm": chosen,
            "cad_plane_in_common_range": shared and lower <= MOTOR_FACE_FROM_BELT_MM <= upper,
            "unpowered_axial_fit_screen_pass": shared}


def assembly_pulley_fit(path, uncertainty):
    if not 0 < uncertainty <= 1:
        raise ValueError("Use a positive dimension error up to 1 mm")
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    report = assess(data, uncertainty)
    if not report["unpowered_axial_fit_screen_pass"]:
        raise ValueError("The measured pulleys cannot share a supported belt plane")
    envelopes = []
    for part in ("motor", "wheel"):
        diameter = data[part]["pulley_outer_diameter_mm"]
        if type(diameter) not in (int, float) or not isfinite(diameter) or not 0 < diameter <= 40:
            raise ValueError(f"Supply a positive {part} pulley outer diameter up to 40 mm")
        low, high = report["pulleys"][part]["envelope_from_groove_mm"]
        envelopes.append((low - uncertainty, high + uncertainty, diameter + uncertainty))
    return report["trial_plane_from_motor_face_mm"], *envelopes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measurements", type=Path, help="JSON of the two shaft lands and the matching pulleys")
    parser.add_argument("--uncertainty-mm", type=float, required=True, help="One-sided error for each supplied value")
    args = parser.parse_args()
    if not 0 < args.uncertainty_mm <= 1:
        parser.error("Use a positive dimension error up to 1 mm")
    try:
        data = json.loads(args.measurements.read_text(encoding="utf-8-sig"))
        report = assess(data, args.uncertainty_mm)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))
    return int(not report["unpowered_axial_fit_screen_pass"])


if __name__ == "__main__":
    raise SystemExit(main())
