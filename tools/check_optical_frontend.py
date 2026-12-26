"""Check the 40 kHz photodiode receiver's linear model on a development PC."""

import argparse
from dataclasses import dataclass, fields, replace
from itertools import product
from math import log10, tau


ADC_LSB_V = 3.3 / 4095
MIN_CARRIER_COUNTS = 12
CARRIER_TEST_HZ = (39_750, 40_000, 40_250)
ALIAS_BANDS_HZ = {rate + sign*40_000: tuple(rate + sign*hz for hz in CARRIER_TEST_HZ)
                  for rate in (150_000, 160_000) for sign in (-1, 1)}


@dataclass(frozen=True)
class Receiver:
    bleed_ohm: float = 10_000
    bias_ohm: float = 2_000
    feedback_ohm: float = 44_200
    coupling_f: float = 22e-9
    summing_f: float = 470e-12
    feedback_f: float = 470e-12
    adc_series_ohm: float = 680
    adc_shunt_f: float = 4.7e-9
    diode_f: float = 4e-12
    opamp_input_f: float = 5e-12
    gain_bandwidth_hz: float = 20e6

    def transimpedance(self, frequency_hz):
        s = 1j * tau * frequency_hz
        # AC reference and cathode supply are stiff. Model the op amp as one open-loop pole.
        open_loop_dc = 100_000
        amplifier = open_loop_dc / (1 + s * open_loop_dc / (tau * self.gain_bandwidth_hz))
        photo = 1 / self.bleed_ohm + s * self.diode_f
        coupling = s * self.coupling_f
        photocurrent_fraction = coupling / (photo + coupling)
        input_admittance = photo * photocurrent_fraction + 1 / self.bias_ohm
        summing = s * self.summing_f
        feedback = s * self.feedback_f
        feedback_resistor = 1 / self.feedback_ohm
        opamp_input = s * self.opamp_input_f
        output_per_filter_node = -summing / (
            feedback_resistor + (summing + feedback_resistor + opamp_input) / amplifier
        )
        filter_admittance = input_admittance + summing + feedback
        filter_admittance += output_per_filter_node * (summing / amplifier - feedback)
        adc_rc = 1 / (1 + s * self.adc_series_ohm * self.adc_shunt_f)
        return photocurrent_fraction * output_per_filter_node * adc_rc / filter_admittance


def relative_db(receiver, frequency):
    direct = abs(receiver.transimpedance(40_000))
    return 20 * log10(abs(receiver.transimpedance(frequency)) / direct)


def component_corners(nominal):
    # R: 1%, tuning C0G: 5%, ADC cap and coupling cap: 10% effective values.
    # Remaining ranges are modelling assumptions, to be replaced with measurements.
    tolerances = (0.01, 0.01, 0.01, 0.10, 0.05, 0.05, 0.01, 0.10)
    corners = [
        tuple(getattr(nominal, item.name) * scale for scale in (1 - tol, 1 + tol))
        for item, tol in zip(fields(nominal), tolerances)
    ] + [(1.3e-12, 12e-12), (2e-12, 10e-12), (14e6, 24e6)]
    for values in product(*corners):
        yield Receiver(*values)


def response_corners(nominal):
    smallest_gain, largest_gain = float("inf"), 0.0
    worst_tolerance_band = 0.0
    worst_alias = dict.fromkeys(ALIAS_BANDS_HZ, -999.0)
    alias_gain = dict.fromkeys(ALIAS_BANDS_HZ, 0.0)
    max_low_frequency_gain = 0.0
    max_opamp_gain = 0.0
    for count, receiver in enumerate(component_corners(nominal), 1):
        max_low_frequency_gain = max(max_low_frequency_gain, abs(receiver.transimpedance(10_000)))
        for frequency in CARRIER_TEST_HZ:
            gain = abs(receiver.transimpedance(frequency))
            adc_denominator = abs(1 + 1j * tau * frequency * receiver.adc_series_ohm * receiver.adc_shunt_f)
            max_opamp_gain = max(max_opamp_gain, gain * adc_denominator)
            smallest_gain = min(smallest_gain, gain)
            largest_gain = max(largest_gain, gain)
            worst_tolerance_band = max(worst_tolerance_band, abs(relative_db(receiver, frequency)))
        for alias, frequencies in ALIAS_BANDS_HZ.items():
            worst_alias[alias] = max(worst_alias[alias], relative_db(receiver, alias))
            alias_gain[alias] = max(alias_gain[alias], *(abs(receiver.transimpedance(hz)) for hz in frequencies))
    return {
        "corner_count": count, "gain_min": smallest_gain, "gain_max": largest_gain,
        "carrier_deviation_db": worst_tolerance_band, "alias_db": worst_alias, "alias_gain": alias_gain,
        "max_10khz_gain": max_low_frequency_gain, "max_opamp_gain": max_opamp_gain,
    }


def check_tolerances():
    summary = response_corners(Receiver())
    smallest_gain, largest_gain = summary["gain_min"], summary["gain_max"]
    worst_tolerance_band, worst_alias = summary["carrier_deviation_db"], summary["alias_db"]
    assert smallest_gain > 14_000 and largest_gain < 20_000
    assert worst_tolerance_band < 0.2
    assert worst_alias[120_000] < -21.5 and worst_alias[200_000] < -30.5
    print(f"Corners: {summary['corner_count']} combinations, gain {smallest_gain / 1e3:.2f}-"
          f"{largest_gain / 1e3:.2f} kV/A across 39.75-40.25 kHz")
    print(f"Corners: deviation below {worst_tolerance_band:.2f} dB over the tested carrier band")
    print("Corners: alias attenuation " + ", ".join(
        f"{frequency / 1e3:.0f} kHz {attenuation:.1f} dB"
        for frequency, attenuation in worst_alias.items()
    ))
    print("Modeled input for 12 ADC counts before digital filtering or gain correction: " + ", ".join(
        f"{frequency / 1e3:.0f} kHz alias band {MIN_CARRIER_COUNTS * ADC_LSB_V / gain * 1e6:.2f} uA peak"
        for frequency, gain in summary["alias_gain"].items()
    ))
    print("150 kS/s: modeled peak current at the 73/32 count gate before other checks: " + ", ".join(
        f"{frequency / 1e3:.0f} kHz {(73/32) * ADC_LSB_V / summary['alias_gain'][frequency] * 1e6:.3f} uA"
        for frequency in (110_000, 190_000)
    ))
    return summary


def compare_filters(baseline):
    receiver = Receiver()
    candidates = (
        ("3-part", replace(receiver, bias_ohm=1000, feedback_ohm=56_200, feedback_f=680e-12)),
        ("4-part", replace(receiver, bias_ohm=1000, feedback_ohm=49_900, summing_f=560e-12, feedback_f=620e-12)),
    )
    for name, values in candidates:
        summary = response_corners(values)
        aliases = ", ".join(
            f"{frequency / 1e3:.0f} kHz {20 * log10(gain / baseline['alias_gain'][frequency]):+.2f} dB"
            for frequency, gain in summary["alias_gain"].items()
        )
        swing_ua = 1.40 / summary["max_opamp_gain"] * 1e6
        low_frequency_db = 20 * log10(summary["max_10khz_gain"] / baseline["max_10khz_gain"])
        print(f"{name}: Rbias {values.bias_ohm:g} ohm, Rfeedback {values.feedback_ohm:g} ohm, "
              f"Csum {values.summing_f * 1e12:g} pF, Cfeedback {values.feedback_f * 1e12:g} pF")
        print(f"  40 kHz {summary['gain_min'] / 1e3:.2f}-{summary['gain_max'] / 1e3:.2f} kV/A; "
              f"absolute interference gain vs baseline: 10 kHz {low_frequency_db:+.2f} dB, {aliases}; "
              f"op-amp swing estimate {swing_ua:.1f} uA peak")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compare-filters", action="store_true", help="Compare same-footprint single-channel trial values")
    args = parser.parse_args()
    receiver = Receiver()
    gain = abs(receiver.transimpedance(40_000))
    print(f"Nominal 40 kHz: {gain / 1e3:.2f} kV/A; 10 kHz: {relative_db(receiver, 10_000):.1f} dB")
    summary = check_tolerances()
    print(f"12 ADC counts require {MIN_CARRIER_COUNTS * ADC_LSB_V / summary['gain_min'] * 1e6:.2f} uA peak at the lowest gain")
    # Conservative swing at the op amp output, before the ADC RC attenuates the carrier.
    peak_ua = 1.40 / summary["max_opamp_gain"] * 1e6
    print(f"Estimated output swing limit: bench-check around {peak_ua:.1f} uA peak")
    if args.compare_filters:
        compare_filters(summary)
    print("Linear response only; rail recovery, light level and ADC acquisition require bench measurements")


if __name__ == "__main__":
    main()
