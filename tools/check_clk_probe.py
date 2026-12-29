"""Measure CLK1 (PCB2 J202-7) using an independent digital/voltage trace plus a paired SWD dump.

Only the inside of a running acquisition should be exported. No firmware changes,
oscillator trim, production constants, or motion authorizations are generated.
"""
from argparse import ArgumentParser
import csv
from hashlib import sha256
import json
import struct
from math import isfinite
from pathlib import Path
from statistics import median, pvariance

from check_swc_capture import SIZE, inspect, check

TICKS = (82,) * 37 + (80,) + (78,) * 37
PHASE = tuple(sum(TICKS[:i]) for i in range(76))
BLOCK = sum(TICKS)
NOMINAL = 12_000_000
MAX_LINES = 8_000_000


def settings(sample_msps, edge_ns, reference_ppm):
    check(all(isfinite(x) for x in (sample_msps, edge_ns, reference_ppm))
          and 20 <= sample_msps <= 4_000 and 1000 / sample_msps <= edge_ns <= 60
          and 0 < reference_ppm <= 1000, 'Need independent timebase, >=20 MS/s and 1 sample to 60 ns per edge')
    return edge_ns * 1e-9, reference_ppm * 1e-6


def transitions(lines, sample_msps):
    reader = csv.reader(lines, strict=True)
    head = next(reader, [])
    check(head in (['time_s', 'clk1'], ['time_s', 'clk1_v']),
          'Use exactly time_s,clk1 for digital or time_s,clk1_v for DC-coupled volts')
    analog = head[1] == 'clk1_v'
    prev = level = state_time = first = None
    rise, fall = [], []
    # Samples and digital transitions are deliberately not interchangeable formats.
    for row in reader:
        i = reader.line_num
        check(i <= MAX_LINES and len(row) == 2, f'Line {i}: limit/width')
        t = float(row[0])
        check(isfinite(t) and abs(t) <= 1e4 and (prev is None or t > prev), f'Line {i}: time')
        if first is None:
            first = t
        if analog:
            check(prev is None or .95 <= (t-prev)*sample_msps*1e6 <= 1.05,
                  f'Line {i}: sample spacing or sample rate')
            v = float(row[1])
            check(-.3 <= v <= 3.65, f'Line {i}: voltage out of analysis range')
            state = 1 if v >= 2.1 else 0 if v <= 1.0 else level
            if state is None:
                raise ValueError('Start on a settled level')
        else:
            check(row[1] in ('0', '1'), f'Line {i}: need one logic state')
            state = int(row[1])
            check(state != level, f'Line {i}: trim to one initial state and actual transitions')
        if level is not None and state != level:
            if state_time is not None:
                width = t - state_time
                check(.68e-6 < width < 6.36e-6, f'Line {i}: impossible pulse or missing edge')
            state_time = t
            (rise if state else fall).append(t)
            check(len(rise) <= 150_001 and len(fall) <= 150_001, 'Too many trigger edges for one batch')
        prev, level = t, state
    check(min(len(rise), len(fall)) >= 16 * 75 + 1, 'Need at least 16 complete 75-event blocks, export 10–25 ms')
    check(max(rise[0], fall[0])-first < 8e-6 and prev-min(rise[-1], fall[-1]) < 8e-6,
          'Trim start-up/stop or gaps from both ends')
    return rise, fall


def predicted(shift, step):
    turns, j = divmod(shift+step, 75)
    return turns*BLOCK+PHASE[j]-PHASE[shift]


def infer_phase(edges, error):
    # Reject ambiguous alignments instead of selecting a best-looking schedule.
    # The chosen phase is then checked against every full turn and any tail.
    allowed = []
    for phase in range(75):
        worst = 0.
        for first in range(0, min(300, len(edges)-75), 75):
            unit = (edges[first+75]-edges[first])/BLOCK
            worst = max(worst, max(abs((edges[first+j]-edges[first])-predicted(phase, j)*unit)
                                   for j in range(1, 75)))
        if worst <= 2*error+1e-11:
            allowed.append(phase)
    check(len(allowed) == 1, 'Cannot identify the unique 82/80/78 schedule. Check edge precision or firmware')
    return allowed[0]


def bounds(ticks, dt, error, skew):
    return (ticks*(1-skew)/(dt+2*error), ticks*(1+skew)/(dt-2*error))


def fit(edges, error, skew):
    phase = infer_phase(edges, error)
    complete = (len(edges)-1)//75
    stop = complete*75
    hz = complete*BLOCK/(edges[stop]-edges[0])
    low, high = bounds(complete*BLOCK, edges[stop]-edges[0], error, skew)
    # Constant +1/-1 ticks per period can masquerade as a frequency offset.
    # Fold the local *shape* over all complete repeats after normalizing each
    # to its own duration. Compare the three hypotheses, not the nominal rate.
    folded = [0.]*75
    peaks, rates = [], []
    for i in range(0, stop, 75):
        unit = (edges[i+75]-edges[i])/BLOCK
        check(.965 <= 1/(unit*NOMINAL) <= 1.035, f'Clock outside capture range at {i}')
        residual = max(abs((edges[i+j]-edges[i])-predicted(phase, j)*unit) for j in range(1, 75))
        check(residual <= 2*error+1e-11, f'Unexpected local sweep at edge {i}')
        peaks.append(residual)
        for j in range(75):
            folded[j] += (edges[i+j]-edges[i])/unit/complete
    def shape_rms(dt):
        return pvariance(folded[j]-(predicted(phase,j)+j*dt)*80/(80+dt)
                         for j in range(75))**.5
    shape = [shape_rms(k) for k in (-1,0,1)]
    check(shape[1] < min(shape[0],shape[2]),
          'Period schedule ambiguous or off by one tick. Verify MR3, output pin and sampling rate')
    # Every period is checked, including any remainder after the last full block.
    # Evaluate that tail against a complete 75-edge span ending at the last edge.
    if stop != len(edges)-1:
        i = len(edges)-76
        unit = (edges[i+75]-edges[i])/BLOCK
        check(.965 <= 1/(unit*NOMINAL) <= 1.035, 'Clock outside capture range at tail')
        residual = max(abs((edges[i+j]-edges[i])-predicted((phase+i)%75, j)*unit) for j in range(1,75))
        check(residual <= 2*error+1e-11, 'Unexpected tail of sweep')
        peaks.append(residual)
    for i in range(0, stop-7*75, 8*75):
        rates.append(8*BLOCK/(edges[i+8*75]-edges[i]))
    return dict(phase=phase, edges=len(edges), blocks=complete, timer_hz=hz, low_hz=low, high_hz=high,
                max_phase_residual_ns=max(peaks)*1e9, min_4ms_hz=min(rates), max_4ms_hz=max(rates),
                folded_rms_ticks_minus_nominal_plus=shape,
                median_4ms_hz=median(rates), local_span_ppm=(max(rates)-min(rates))/NOMINAL*1e6)


def analyze(lines, swd, *, sample_msps, edge_ns, reference_ppm):
    error, skew = settings(sample_msps, edge_ns, reference_ppm)
    capture, _ = inspect(swd, probe=True)
    rise, fall = transitions(lines, sample_msps)
    a, b = fit(rise,error,skew), fit(fall,error,skew)
    # A new output phase must not be manufactured from unrelated edge sets.
    interleaved = sorted(rise+fall)
    hz = (a['timer_hz']+b['timer_hz'])/2
    widths = [(y-x)*hz for x,y in zip(interleaved,interleaved[1:])]
    short = [v for v in widths if v < 40]
    long = [v for v in widths if v >= 40]
    check(len(short)+len(long)==len(widths) and abs(len(short)-len(long))<=1 and
          min(short,default=0)>=9 and max(short,default=20)<=16 and
          min(long,default=0)>=61 and max(long,default=99)<=74, 'Not the 12-tick M1 pulse')
    check(all((x<40) != (y<40) for x,y in zip(widths,widths[1:])), 'Changing duty or spurious edge')
    # A 12-tick level followed by its complement must bracket corresponding edges.
    check(a['phase']==b['phase'] or (a['phase']-b['phase'])%75 in (1,74), 'Pin edge phase mismatch')
    check(abs(a['timer_hz']-b['timer_hz'])/hz <=
          4*error/(min(len(rise),len(fall))*.000006)+.00005, 'Opposite edge estimates disagree')
    lo,hi = min(a['low_hz'],b['low_hz']),max(a['high_hz'],b['high_hz'])
    ppm = lambda v: (v/NOMINAL-1)*1e6
    # Remove constant time shifts, voltage levels and file names before
    # testing the independence of timing logs. This is only a duplicate screen.
    intervals = sha256()
    for i in range(1,len(interleaved)):
        delta = interleaved[i]-interleaved[i-1]
        intervals.update(struct.pack('<I',round(delta*1e11)))
    return dict(format='CLK1', swd_sha256=capture['sha256'], mode='independent_timebase',
                interval_sha256=intervals.hexdigest(),
                measured_span_s=interleaved[-1]-interleaved[0], sample_msps=sample_msps,
                reference_ppm=reference_ppm, edge_ns=edge_ns, rising=a, falling=b, timer_hz=hz,
                timer_ppm=ppm(hz), bound_ppm=[ppm(lo),ppm(hi)],
                max_4ms_span_ppm=max(a['local_span_ppm'], b['local_span_ppm']),
                nominal_40khz_appears_hz=40000*NOMINAL/hz, sample_rate_hz=hz/80,
                sweep_ms=48_000_000/hz, review_threshold_ppm=500,
                review_clock=not (-500 <= ppm(lo) <= ppm(hi) <= 500),
                same_run_proven=False, compensation_applied=False, power_approved=False)


def inspect_files(csv_path, dump_path, **limits):
    with dump_path.open('rb') as f:
        dump = f.read(SIZE+1)
    with csv_path.open('rb') as f:
        check(0 < csv_path.stat().st_size <= 256*1024*1024, 'CSV length')
        digest = sha256()
        def lines():
            for i,line in enumerate(f):
                check(len(line) <= 256, 'One timestamp and one value per line only')
                digest.update(line)
                yield line.decode('utf-8-sig' if not i else 'utf8')
        report = analyze(lines(), dump, **limits)
    report['csv_sha256'] = digest.hexdigest()
    return report


def main():
    p=ArgumentParser(description=__doc__)
    p.add_argument('csv',type=Path)
    p.add_argument('dump',type=Path)
    p.add_argument('--sample-msps',type=float,required=True)
    p.add_argument('--edge-ns',type=float,required=True)
    p.add_argument('--reference-ppm',type=float,required=True)
    p.add_argument('--output',type=Path)
    a=p.parse_args()
    try:
        report=inspect_files(a.csv, a.dump, sample_msps=a.sample_msps, edge_ns=a.edge_ns,
                             reference_ppm=a.reference_ppm)
        text=json.dumps(report,indent=2,allow_nan=False)
        if a.output:
            with a.output.open('x',encoding='utf8',newline='\n') as f:
                f.write(text+'\n')
        print(text)
    except (ValueError, OSError, csv.Error) as exc:
        p.error(str(exc))


if __name__=='__main__':
    main()
