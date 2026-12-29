"""Calculate conditional RC limits and screen motor-free C-interlock digital captures.

A replay is evidence about the recorded logic only. It cannot qualify a driver, a
timing component, a harness, a power sequence or a stopping distance.
"""
import argparse
from collections import Counter
import csv
from hashlib import sha256
from itertools import product
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT/"hardware/PCB/断线联锁修订"
SHEET = FOLDER/"联锁版四板按位号.csv"
REPORT = FOLDER/"联锁计算.json"
# A hardware switch/relay with an independent contact yields link_closed.
# The other 7 channels are live nets, not firmware variables.
FIELDS = ("link_closed", "run_req", "armed_q", "sleep_l", "sleep_r", "echo", "fault_n", "arm_clk")
SOURCES = ("permit_l", "permit_r", "both_permits", "echo")
PROOF = ("sleep_l", "sleep_r", "echo")
LEVELS = (0, 1)


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def check_design():
    schema = json.loads((FOLDER/"原理图网络.json").read_bytes())
    with SHEET.open(encoding="utf-8-sig", newline="") as f:
        parts = {(r["板号"],r["位号"]):r for r in csv.DictReader(f)}
    for board, ref, sku, pins in (
        ("PCB1","R113","C98220","EN_ECHO GND"), ("PCB1","R114","C98220","DRIVE_EN ECHO_RC"),
        ("PCB1","R115","C22962","BLEED_N ECHO_RC"), ("PCB1","C108","C16036","ECHO_RC GND"),
        ("PCB1","U106","C37361","EN_ECHO GND ECHO_RC TRIP_N P3V3_IMU ECHO_N"),
        ("PCB1","U107","C7849","ECHO_N GND TRIP_N FAULT_N P3V3_IMU BLEED_N"),
        ("PCB3","R412","C98220","PERMIT_L PGND"), ("PCB3","R413","C98220","PERMIT_R PGND"),
        ("PCB3","R414","C22962","BOTH_ON EN_ECHO"), ("PCB3","R415","C22962","PG_FAST DRV_PWR_GOOD"),
        ("PCB3","R402","C98220","DRV_3V3 PG_RAW"), ("PCB3","R403","C25819","PG_RAW PGND"),
        ("PCB3","U407","C68245","PERMIT_L PG_FAST PERMIT_R PGND R_OK PG_RAW L_OK DRV_3V3"),
        ("PCB3","U408","C68245","PWM_L L_B LEFT_A PGND L_A DIR_L L_PWM DRV_3V3"),
        ("PCB3","U409","C68245","PWM_R R_B RIGHT_A PGND R_A DIR_R R_PWM DRV_3V3"),
    ):
        require(parts[board,ref]["立创料号"] == sku, f"{board}/{ref} review value")
        for i, net in enumerate(pins.split(), 1):
            require(schema[board][f"{ref}-{i}"] == net, f"{board}/{ref}-{i} should be {net}")
    for ref, net in (("J402-7","EN_ECHO"), ("U405-3","BOTH_ON"), ("U406-3","BOTH_ON"),
                     ("U404-1","L_OK"), ("U404-2","R_OK"), ("U404-7","PAIR_OK"), ("U404-5","PAIR_OK"),
                     ("U404-6","PG_FAST"), ("U404-3","BOTH_ON")):
        require(schema["PCB3"][ref] == net, "Check logic on "+ref)
    for ref, net in (("J101-10","EN_ECHO"), ("U104-6","HW_CLR_N"), ("U104-5","ARMED_Q"),
                     ("U103-1","SAFE_LOOP_OK"), ("U103-2","FAULT_N"), ("U103-3","HW_CLR_N"),
                     ("U103-8","DRIVE_EN"), ("U105-4","ARM_D"), ("U104-2","ARM_D")):
        require(schema["PCB1"][ref] == net, "Check logic on "+ref)


def step(start, target, threshold, tau):
    if not (min(start,target) < threshold < max(start,target) and tau > 0):
        raise ValueError("RC curve does not cross threshold")
    return tau * math.log((target-start)/(target-threshold))


def rc_sweep():
    # Conditional test envelope, not a 3.3 V characterization from 3.0 V rows.
    # Both tolerances, effective capacitance and total node leakage require bench review.
    times, reset, bleed = [], [], []
    slew = []
    for r,cap,high,leak,vpos,vneg,low in product(
            (9900.,10100.), (4.23,5.17), (2.7,3.6), (-15e-6,15e-6),
            (1.3,1.7,2.2), (.6,.9,1.1,1.3), (0.,.1)):
        # Vertices of the measured threshold box intersected with the 0.4..1.1 V hysteresis strip.
        if not .4 - 1e-9 <= vpos - vneg <= 1.1 + 1e-9:
            continue
        tau = r * cap * .001  # ohm*nF to microseconds
        ceiling = high + r * leak
        floor = low + r * leak
        # 0.50 V is a required measured upper bound on the charged-down node,
        # not the chip's guaranteed output at an unspecified current.
        for start in (0.,.5):
            times.append(step(start, ceiling, vpos, tau))
        reset.append(step(vpos, floor, vneg, tau))
        slew.append(tau)
    for a,b,leak in product((9900.,10100.),(217.8,222.2),(-15e-6,15e-6)):
        bleed.append((3.6/a+.4/b+leak)/(1./a+1./b))
    slow = max(times)
    # Line capacitance and total leakage include fixture, connector, and probe.
    falling = {}
    for name, fall in (("permit",.84), ("echo",.60)):
        falling[name] = {str(pf): step(3.6, .0505, fall, 10100*pf*1e-6) for pf in (30,100,300,1000)}
    # Conditional drive high after the two 10k shunts (TX and RX), sink 5uA.
    drive = (2.7/222.2 - 5e-6)/(1./222.2 + 2./9900)
    echo = (2.4/222.2 - 5e-6)/(1./222.2 + 1./9900)
    pg = (3/10100. - 6e-6)/(1/10100.+1/46530.)
    weakest_pg = (1.87*(1./10100.+1./46530.)+6e-6)*10100
    require(0 < min(times) < slow < 150 and min(reset) > 0, "Review RC window")
    require(max(bleed) < .50 < .6 and drive > 1.87 and echo > 2.2 and pg > 1.87, "Review levels")
    return dict(tau_us=[min(slew),max(slew)], trigger_conditional_us=[min(times),slow],
                release_conditional_us=[min(reset),max(reset)], steady_bleed_max_v=max(bleed),
                discharge_peak_bound_ma=3600/217.8, disconnected_input_max_v=.0505,
                link_decay_conditional_us=falling, permit_high_min_v=drive, echo_high_min_v=echo,
                pg_raw_high_min_v=pg, pg_required_supply_given_assumptions_v=weakest_pg,
                screening_clear_us_with_300pf_and_5us_logic_allowance=slow+falling["permit"]["300"]+
                falling["echo"]["300"]+5,
                initial_and_clamped_v=[0.,.50], threshold_reference_supply_v=3.,
                assumed_rc_leakage_abs_ua=15., assumed_effective_nf=[4.23,5.17],
                assumed_drive_high_v=[2.7,3.6], assumed_drive_low_v=[0.,.1],
                reference_rising_v=[1.3,2.2], reference_falling_v=[.6,1.3],
                corners_after_hysteresis_filter=len(reset), times_evaluated=len(times))


def bridge(enabled, pwm, a, b):
    if not enabled:
        return "sleep"
    if not pwm or not (a or b):
        return "coast"
    return "brake" if a and b else "in1" if a else "in2"


def logic_sweep():
    counts = Counter()
    for request, armed, loop, fault_n, left, right, pg, feedback in product(LEVELS, repeat=8):
        drive = request and armed and loop and fault_n
        enabled = drive and left and right and pg
        echo = enabled and feedback
        trip = drive and not echo
        counts["trip" if trip else "off" if not drive else "enabled"] += 1
        # After a long-enough trip, a healthy link alone cannot set Q.
        q = armed and loop and fault_n and not trip
        if drive and (not left or not right or not pg):
            require(not enabled and not q, "Permit logic failed")
        if not feedback and drive:
            require(not q, "Missing echo did not clear")
    opens = 0
    for a,b in ((0,0),(1,0),(0,1)):
        for pwm in LEVELS:
            before = bridge(True, pwm,a,b)
            for cut in range(3):
                bits = [pwm,a,b]
                bits[cut] = 0
                require(bridge(True,*bits) in ("coast",before), "Open wire reversed command")
                opens += 1
    return dict(truth_rows=sum(counts.values()), steady_outcomes=dict(counts), valid_command_single_opens=opens,
                invalid_command=bridge(True,1,1,1),
                uncovered=["brief_reconnect", "stuck_high", "ground_loss", "open_fault_return",
                           "shorted_direction", "motor_voltage_and_torque", "partial_power"])


def report():
    check_design()
    return dict(revision="C", hardware_verified=False, assembly_released=False, model_only=True,
                rc=rc_sweep(), logic=logic_sweep())


def read_edges(path):
    # Export from a synchronous acquisition: capture start, every change of
    # any channel, and the capture end. Repeated intermediate samples are OK.
    states = {}
    edges = {k:[] for k in FIELDS}
    previous = None
    first = None
    last = None
    n = 0
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.reader(stream, strict=True)
        require(tuple(next(rows, [])) == ("time_s", *FIELDS), "Wrong C capture header")
        for n, row in enumerate(rows, 1):
            require(len(row)==len(FIELDS)+1 and all(v in ("0","1") for v in row[1:]),
                    f"Row {n+1}: use one time and eight logic bits")
            time = float(row[0])
            require(math.isfinite(time) and (first is None or time > last), f"Row {n+1}: time must increase")
            bits = tuple(map(int,row[1:]))
            if previous is None:
                first = time
                states = dict(zip(FIELDS, bits, strict=True))
            else:
                for name, x, old in zip(FIELDS,bits,previous,strict=True):
                    if x != old:
                        require(len(edges[name]) < 24, f"Excess transitions on {name}")
                        edges[name].append((time-first)*1e6)
            last = time
            previous = bits
    require(n>=8 and first is not None and 0 < last-first < 60, "Use a complete excerpt shorter than 60 s")
    return states, edges, (last-first)*1e6, n


def assess(path, source, sample_mhz, marker_uncertainty_us):
    require(source in SOURCES, "Unknown broken lead")
    require(math.isfinite(sample_mhz) and 5 <= sample_mhz <= 2000, "Specify the actual simultaneous rate, >=5 MS/s")
    require(math.isfinite(marker_uncertainty_us) and 0 <= marker_uncertainty_us <= 2,
            "Measure marker alignment and bound its error to within 2 us for this screen")
    state, edges, end, n = read_edges(path)
    # Require a known Q=1 idle start and a second, manual arming after the fault.
    initial = (1,0,1,0,0,0,1,0)
    counts = (2,2,2,2,2,2,2,1)
    for name, bit, count in zip(FIELDS,initial,counts,strict=True):
        require(state[name] == bit, f"Wrong start state for {name}")
        require(len(edges[name]) == count, f"{name}: need {count} transitions, found {len(edges[name])}")
    cut, joined = edges["link_closed"]
    request, removed = edges["run_req"]
    clear, armed = edges["armed_q"]
    fault, free = edges["fault_n"]
    rearm, = edges["arm_clk"]
    d = 1/sample_mhz
    uncertainty = d + marker_uncertainty_us
    # Same sample is allowed for fast cascaded logic. Use conservative bounds
    # on delays and durations, never subtract timing error to declare a pass.
    require(request-d >= 1000, "Need 1 ms idle before request")
    require(min(edges[k][0] for k in PROOF) >= request, "Early enable")
    require(max(edges[k][0] for k in PROOF)+d-request <= 5, "Enable or echo rise slower than the 5 us target")
    require(edges["echo"][0]+d >= min(edges[k][0] for k in PROOF[:2]), "Echo before command")
    require(cut-max(edges[k][0] for k in PROOF)-uncertainty >= 3000, "Need 3 ms enabled before opening")
    require(joined-cut-d-2*marker_uncertainty_us >= 5000, "Hold the disconnection for 5 ms")
    require(removed-joined-uncertainty >= 20000, "Observe 20 ms with request held high after repair")
    require(rearm-removed-d >= 1000, "Request must be low before fresh ARM_CLK")
    require(armed >= rearm and armed-rearm+d <= 5 and end-armed-d >= 1000, "Missing fresh manual re-arm proof")
    lows = {k:edges[k][1] for k in PROOF}
    lows.update(fault=fault, clear=clear)
    delays = {k:v-cut+uncertainty for k,v in lows.items()}
    require(min(lows.values()) >= cut-marker_uncertainty_us-d, "Trip preceded the open circuit")
    require(max(delays.values()) <= 150, "Fault, Q, drivers or echo failed to drop within 150 us")
    require(abs(lows["sleep_l"]-lows["sleep_r"])+d <= 1, "Sides disagree for more than 1 us")
    first = "echo" if source=="echo" else "sleep_l"
    require(delays[first] <= 20, "Late direct response to open")
    require(lows["echo"]+d >= min(lows["sleep_l"],lows["sleep_r"]) if source!="echo"
            else min(lows["sleep_l"],lows["sleep_r"])+d >= lows["echo"], "Reversed fault sequence")
    require(lows["echo"]+d <= fault and clear >= fault and clear-fault+d <= 5,
            "Echo loss must precede FAULT_N and clear Q")
    require(free-clear-d >= 2 and free-cut+uncertainty <= 500 and free < joined,
            "Unproven FAULT_N hold or recovery")
    require(10 <= fault-lows["echo"]-d and fault-lows["echo"]+d <= 130,
            "Echo loss to FAULT_N outside RC screening window")
    # Require distinguishable silent interval for an echo-only break: the
    # bridges remain enabled until PCB1 trips, unlike a permit-wire break.
    if source=="echo":
        require(min(lows["sleep_l"],lows["sleep_r"]) >= fault,
                "Expected the fault to precede disable on an echo-only open")
    else:
        require(max(lows["sleep_l"],lows["sleep_r"]) <= fault,
                "Direct permit loss should disable before FAULT_N")
    return {"source":source, "rows":n, "observed_sequence":True, "motor_release":False,
            "sample_mhz":sample_mhz,"marker_uncertainty_us":marker_uncertainty_us,
            "capture_sha256":sha256(path.read_bytes()).hexdigest(),
            "edge_upper_us":delays,"minimum_latch_after_repair_ms":(removed-joined-uncertainty)/1000,
            "echo_to_fault_us":fault-lows["echo"],"minimum_fault_width_us":free-fault-d,
            "maximum_start_to_echo_us":edges["echo"][0]-request+d}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--write-model", action="store_true")
    group.add_argument("--capture", type=Path)
    group.add_argument("--header", type=Path)
    ap.add_argument("--source", choices=SOURCES)
    ap.add_argument("--sample-mhz",type=float)
    ap.add_argument("--marker-uncertainty-us",type=float)
    args = ap.parse_args()
    options = [args.source,args.sample_mhz,args.marker_uncertainty_us]
    if args.capture and any(x is None for x in options):
        ap.error("Capture requires source, simultaneous sample rate and marker uncertainty")
    if not args.capture and any(x is not None for x in options):
        ap.error("Supply --capture for recording options")
    try:
        if args.capture:
            result = assess(args.capture,*options)
            print(json.dumps(result,indent=2,allow_nan=False))
        elif args.header:
            with args.header.open("x",encoding="utf-8-sig",newline="") as dst:
                csv.writer(dst).writerow(("time_s",*FIELDS))
        else:
            data = report()
            text = json.dumps(data,indent=2,allow_nan=False)+"\n"
            if args.write_model:
                REPORT.write_text(text,"utf8",newline="\n")
            require(REPORT.read_text("utf8") == text, "Outdated C model")
            print(text)
    except (OSError, ValueError, KeyError, csv.Error) as exc:
        sys.exit(f"C screening incomplete: {exc}")


if __name__ == "__main__":
    main()
