"""PCB3 model C. Check as-drawn parts and qualify what a short pulse can show."""
from argparse import ArgumentParser, Namespace
import csv
from io import StringIO
import json
import math
from pathlib import Path
import re

from check_body_power import driver_chop_trace, driver_trip_estimate, read_trace

ROOT = Path(__file__).resolve().parents[1]
PCB = ROOT / "hardware/PCB/断线联锁修订"
OVERLAY = PCB / "PCB3限流试配对照.csv"
# Use only existing 1% 0603 SKUs. The last two columns are population counts
# including reserved rows, NOT a claim that any of these parts are in stock.
CANDIDATES = {
    10000: ("C98220", "RC0603FR-0710KL", 12, 36),
    13300: ("C185373", "RC0603FR-0713K3L", 0, 1),
    9100: ("C23260", "0603WAF9101T5E", 0, 2),
    3300: ("C22978", "0603WAF3301T5E", 2, 2),
}
LANES = (("L", "U405", "R408", "C412", "J406-2"), ("R", "U406", "R410", "C417", "J406-3"))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sources():
    with (PCB / "联锁版四板按位号.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    net = json.loads((PCB / "原理图网络.json").read_bytes())["PCB3"]
    bench = (ROOT / "firmware/body/rt1186_wheel_bench.c").read_text("utf8")
    header = (ROOT / "firmware/body/params.h").read_text("utf8")
    return rows, net, bench, header


def review(rows, net, bench, header):
    board = {r["位号"]: r for r in rows if r["板号"] == "PCB3"}
    require(len(board) == sum(r["板号"] == "PCB3" for r in rows), "Duplicated PCB3 reference")
    require(board["U401"]["厂商型号"] == "TPS7A1633DGNR"
            and [net[f"U401-{i}"] for i in (1, 4, 5, 8, 9)] ==
            ["DRV_3V3", "PGND", "DRV_VM", "DRV_VM", "PGND"], "Recheck the VREF regulator")
    gate = ("L_PWM", "L_A", "IN1_L", "L_PWM", "L_B", "IN2_L", "PGND",
            "IN1_R", "R_PWM", "R_A", "IN2_R", "R_PWM", "R_B", "DRV_3V3")
    require(board["U403"]["厂商型号"] == "SN74LVC08APWR" and
            tuple(net[f"U403-{i}"] for i in range(1, 15)) == gate, "Recheck the PWM/coast logic")
    for lane, chip, r, c, pin in LANES:
        sense = "ISENSE_" + lane
        require({p for p, v in net.items() if v == sense} == {chip+"-6", r+"-1", c+"-1", pin}
                and all(net[p] == "PGND" for p in (r+"-2", c+"-2", "J406-1", "J406-4"))
                and [net[chip+p] for p in ("-1", "-2", "-3", "-4")] ==
                ["IN1_"+lane, "IN2_"+lane, "BOTH_ON", "FAULT_N"]
                and [net[chip+"-"+str(i)] for i in (8, 9, 10, 11, 15, 17)] ==
                ["MOTOR1_"+lane, "PGND", "MOTOR2_"+lane, "DRV_VM", "PGND", "PGND"]
                and all(net[chip+p] == "DRV_3V3" for p in ("-5", "-16")) and chip+"-7" not in net,
                "Unexpected IPROPI, VREF, IMODE or PMODE wiring on " + lane)
        require(board[chip]["厂商型号"] == "DRV8874PWPR" and board[r]["立创料号"] == "C22978"
                and board[r]["阶段"] == "PCB3台架" and board[c]["阶段"] == "按需空焊"
                and board[c]["立创料号"] == "C100042" and board[c]["值"] == "10nF",
                "Recheck the driver, sense resistor and DNI capacitor on " + lane)
    freq = re.findall(r"^\s*PWM_HZ\s*=\s*(\d+)\s*,", bench, flags=re.M)
    duty = re.findall(r"^#define\s+WHEEL_BENCH_DUTY_LIMIT\s+([\d.]+)f\s*$", header, flags=re.M)
    jog = re.findall(r"^#define\s+WHEEL_JOG_DUTY_PERCENT\s+(\d+)\s*$", header, flags=re.M)
    require(freq == ["20000"] and duty == ["0.30"] and jog == ["15"]
            and "WHEEL_BENCH_DUTY_LIMIT" in bench and "WHEEL_JOG_DUTY_PERCENT" in bench,
            "Recheck the wheel bench command window")
    result = driver_trip_estimate(Namespace(
        vref_range_v=[3.234, 3.366], resistor_tolerance_pct=1., resistor_ohm=list(CANDIDATES),
        required_peak_a=None, max_static_trip_a=None))
    result.update(hz=int(freq[0]), max_duty=float(duty[0]), jog_duty=int(jog[0])*.01,
                  typical_off_us=25, lanes=[list(v) for v in LANES],
                  physical_validation=False)
    for entry in result["candidates"]:
        ohms = entry["resistor_ohm"]
        sku, part, on_driver, total = CANDIDATES[ohms]
        matches = [r for r in rows if r["立创料号"] == sku]
        require(len(matches) == total and sum(r["板号"] == "PCB3" for r in matches) == on_driver
                and all((r["封装"], r["厂商型号"], r["值"]) == ("R0603", part, f"{ohms/1000:g}kΩ")
                        for r in matches), "Check SKU or inventory count for " + sku)
        entry.update(sku=sku, part=part, driver_count=on_driver, all_count=total,
                     change=0 if ohms == 3300 else 2, as_drawn=ohms == 3300)
    return result


def comparison(data):
    """Mutually exclusive proposals. No quantity column that could be ordered as a BOM."""
    out = StringIO(newline="")
    write = csv.writer(out).writerow
    write(["用途", "每行独立对照", "PCB3同换位号", "对应料号", "型号", "0603电阻_kΩ",
           "名义_A每路", "静态低_A", "静态高_A", "PCB3该料号位数含预留", "四板该料号位数含预留",
           "两路滤波", "测点", "提示"])
    for r in data["candidates"]:
        orig, start = r["as_drawn"], r["driver_count"]
        lo, hi = r["static_trip_range_a"]
        change = r["change"]
        write(["仅试算·勿下单", "原图" if orig else "候选", "R408 / R410", r["sku"], r["part"],
               f'{r["resistor_ohm"]/1000:g}', f'{r["nominal_trip_a"]:.4f}', f"{lo:.4f}", f"{hi:.4f}",
               f"{start} → {start+change}", f'{r["all_count"]} → {r["all_count"]+change}',
               "C412 / C417 留空", "左 J406-2 右 J406-3 地 1/4",
               "高于候选电机标称堵转电流" if orig else "仅换阻值，不叠焊。两路合计替代 C22978 两只。需验证起转、峰值及热。"])
    return out.getvalue().encode("utf-8-sig")


def sense_band(amps_low, amps_high):
    """TI Rev A §6.5, combined offset/gain variation. Widen at band changes."""
    require(0 <= amps_low <= amps_high <= 4, "Mirror model covers 0 to 4 A only")
    # Include both limits at the boundaries, never narrow a bracket spanning a
    # discontinuity by selecting the band of the centre of the measurement.
    bands = ((0., .4, None), (.4, 1., .075), (1., 2., .06), (2., 4., .055))
    lo, hi = [], []
    for a, b, tol in bands:
        x, y = max(a, amps_low), min(b, amps_high)
        if x <= y:
            lo.append(max(0., x-.03 if tol is None else x*(1-tol)))
            hi.append(y+.03 if tol is None else y*(1+tol))
    return min(lo), max(hi)


def resistor_screen(data, times, edges, args):
    """Look only at settled, forward-drive plateaux. Do not infer a peak or approve hardware."""
    if not args.unfiltered:
        return {"status": "not_requested", "observations": []}
    observations = []
    # Engineering screen, not guaranteed settling time. The operator has to
    # establish probe bandwidth, time alignment and absence of clipping.
    for pulse, (start, stop) in enumerate(edges, 1):
        idx = [j for j in range(start, stop)
               if data["drive_out_v"][j]-data["return_out_v"][j] >= args.drive_threshold_v]
        # Discard the high segment after an early drop. E.g. PWM-limited
        # chops near VREF cannot identify the gain of an unclamped mirror.
        if not idx or len(idx) != stop-idx[0]:
            continue
        last = times[stop-1] - 1e-6
        idx = [j for j in idx if times[idx[0]]+3e-6-1e-13 <= times[j] <= last+1e-13]
        if not idx or times[idx[-1]]-times[idx[0]] < 1.5e-6-1e-13:
            continue
        currents = [data["motor_a"][j] for j in idx]
        volts = [data["ipropi_v"][j] for j in idx]
        vref = min(data["vref_v"][j] for j in idx)
        im, iM = min(currents)-args.current_error_a, max(currents)+args.current_error_a
        vm, vM = min(volts)-args.ipropi_margin_v, max(volts)+args.ipropi_margin_v
        if (im <= .03 or iM > 4 or vm <= 0 or vM >= vref-args.ipropi_margin_v
                or max(currents)-min(currents) > 2*args.current_error_a
                or max(volts)-min(volts) > 2*args.ipropi_margin_v):
            continue
        low, high = sense_band(im, iM)
        window = [vm/(450e-6*high*1.01), vM/(450e-6*low*.99)]
        observations.append({"pulse": pulse, "sample_count": len(idx),
                             "motor_a": [im, iM], "ipropi_v": [vm, vM],
                             "candidate_nominal_ohm": window})
    if len(observations) < 3:
        return {"status": "insufficient_unclamped_plateaux", "observations": observations}
    lower = max(r["candidate_nominal_ohm"][0] for r in observations)
    upper = min(r["candidate_nominal_ohm"][1] for r in observations)
    matches = [n for n in CANDIDATES if lower <= n <= upper]
    status = ("inconsistent_plateaux" if lower > upper else
              "check_part_or_probes" if args.ohm not in matches else
              "multiple_candidates" if len(matches) > 1 else "compatible_only")
    return {"status": status, "surviving_candidate_ohm": matches, "observations": observations}


def pulse_review(args, setup):
    """Annotate, never override, the existing conservative driver-chop check."""
    for v in (args.current_error_a, args.ipropi_margin_v, args.drive_threshold_v,
              args.low_output_max_v, args.max_sample_us):
        require(math.isfinite(v) and v > 0, "Provide finite, positive tolerances/thresholds")
    require(args.max_sample_us <= .5 and args.drive_threshold_v > args.low_output_max_v,
            "Sampling must be <=0.5 us and drive threshold above the low bound")
    row = next(r for r in setup["candidates"] if r["resistor_ohm"] == args.ohm)
    options = Namespace(**vars(args), trip_range_a=row["static_trip_range_a"],
                        min_censored_off_us=2., off_window_us=(20., 30.))
    strict = driver_chop_trace(options)
    data, times = read_trace(args.file, ["pwm", "vref_v", "drive_out_v", "return_out_v",
                                          "ipropi_v", "motor_a"],
                             with_timestamps=True)
    pwm = data["pwm"]
    rises = [i for i in range(1, len(pwm)) if pwm[i] and not pwm[i-1]]
    falls = [i for i in range(1, len(pwm)) if not pwm[i] and pwm[i-1]]
    brackets = []
    issues = list(strict["issues"])
    if pwm[0] or pwm[-1] or len(rises) != len(falls) or len(rises) < 3:
        issues.append("Capture needs at least three fully bracketed high pulses and low endpoints")
    else:
        for a, b in zip(rises, falls, strict=True):
            brackets.append([(times[b-1]-times[a])*1e6, (times[b]-times[a-1])*1e6])
    period = 1e6 / setup["hz"]
    limit = period * setup["max_duty"]
    for a, b in zip(rises, rises[1:]):
        if not ((times[b-1]-times[a])*1e6 - 1e-6 <= period <= (times[b]-times[a-1])*1e6 + 1e-6):
            issues.append("PWM period inconsistent with a continuous wheel bench command")
            break
    if any(lo > limit+1e-6 for lo, _ in brackets):
        issues.append("High pulse exceeds bench setting even allowing for sampling")
    vmin, vmax = setup["vref_range_v"]
    if any(not vmin <= x <= vmax for x in data["vref_v"]):
        issues.append("VREF observation outside model, recheck supply and measurement uncertainty")
    elif any(x-args.ipropi_margin_v < vmin-1e-12 or x+args.ipropi_margin_v > vmax+1e-12
             for x in data["vref_v"]):
        issues.append("VREF with voltage uncertainty cannot be contained in the model range")
    if any(p and b-a >= args.drive_threshold_v for p, a, b in
           zip(pwm, data["drive_out_v"], data["return_out_v"], strict=True)):
        issues.append("Reverse output during PWM high, check probe order and direction")
    if not strict["events"]:
        status = "no_distinct_early_drop"
    elif strict["complete_off_intervals"]:
        status = "resumption_observed_check_timing"
    else:
        status = "truncated_by_record" if pwm[-1] else "truncated_by_pwm"
    partial = ("No full off interval captured before a PWM falling edge",)
    # Censoring can coexist with e.g. a wrong VREF or a wrong current.
    # Preserve those independent failures explicitly in both result lists.
    edges = list(zip(rises, falls, strict=True)) if brackets else []
    if strict["events"] or any(note not in partial and not note.startswith("Need at least three driven-to-low")
                               for note in issues):
        screen = {"status": "ineligible_capture", "observations": []}
    else:
        screen = resistor_screen(data, times, edges, args)
    if screen["status"] in {"inconsistent_plateaux", "check_part_or_probes"}:
        issues.append("Recheck IPROPI resistor, loading, measurement error and channel alignment")
    other = [i for i in issues if i not in partial]
    return {"physical_validation": False, "side": args.side, "ohm": args.ohm,
            "pulse_limit_us": limit, "pwm_high_ranges_us": brackets, "evidence": status,
            "pulse_shorter_than_typical_off": limit < setup["typical_off_us"],
            "other_issues": other, "issues": issues, "resistor_screen": screen,
            "power_approved": False,
            "strict_result": strict}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("--side", choices=["L", "R"], required=True)
    parser.add_argument("--ohm", type=int, choices=list(CANDIDATES), required=True)
    parser.add_argument("--current-error-a", type=float, required=True)
    parser.add_argument("--ipropi-margin-v", type=float, required=True)
    parser.add_argument("--drive-threshold-v", type=float, required=True)
    parser.add_argument("--low-output-max-v", type=float, default=1.)
    parser.add_argument("--max-sample-us", type=float, default=.5)
    parser.add_argument("--unfiltered", action="store_true",
                        help="Optional gain screen for open filter pads and aligned, unclipped probes only")
    args = parser.parse_args()
    try:
        report = pulse_review(args, review(*sources()))
    except (OSError, ValueError, csv.Error, KeyError) as error:
        parser.error(str(error))
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return int(bool(report["issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
