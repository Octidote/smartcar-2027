"""Verify stationary NRF1 or SRF1 traces against one common-clock eight-channel digital export.

Only the observed SPI/CE interval is measured. The radio timestamp in the MCU is
taken before reading the FIFO. Neither that timestamp nor CE proves the time of
optical sampling, acceptance by the application, or gate turn-off.
"""
import argparse
import csv
from dataclasses import dataclass
from hashlib import file_digest, sha256
import json
import math
from pathlib import Path
import statistics
import struct

import check_nrf_capture as nrf
import check_srf_capture as sweep_pair
from check_nrf_shadow import elapsed, inspect as inspect_shadow, load_capture, require
from replay_nrf_capture import NAMES, load as load_stationary

CHANNELS = ("Time [s]", "tx_csn", "tx_sck", "tx_mosi", "tx_ce",
            "rx_csn", "rx_sck", "rx_mosi", "rx_miso")


@dataclass(frozen=True)
class Transfer:
    start: float
    finish: float
    written: bytes
    read: bytes


class Decoder:
    """Mode 0, MSB first. Times are microseconds on one clock."""
    def __init__(self, name, base):
        self.name, self.base = name, base
        self.start = self.last = None
        self.clocks = self.tx = self.rx = 0
        self.transactions = []

    def step(self, t, prior, state):
        b = self.base
        select, clock = state[b], state[b+1]
        if select != prior[b]:
            require(clock == prior[b+1] == 0, self.name+" CS edge on active SCK")
            if select == 0:
                self.start = self.last = t
                self.clocks = self.tx = self.rx = 0
            else:
                require(self.start is not None and self.clocks and self.clocks % 8 == 0,
                        self.name+" incomplete transaction")
                require(.3 <= t-self.last and t-self.start <= 210, self.name+" invalid CS hold/duration")
                count = self.clocks//8
                self.transactions.append(Transfer(self.start,t,self.tx.to_bytes(count,"big"),
                                                  self.rx.to_bytes(count,"big") if b == 5 else b""))
                self.start = self.last = None
        if clock != prior[b+1]:
            require(select == 0 and self.start is not None, self.name+" SCK outside transaction")
            require(t-self.last >= (.3 if not self.clocks else .085)-1e-6,
                    self.name+" short SPI edge or sample rate too low")
            self.last = t
            if clock:
                require(state[b+2] == prior[b+2] and (b != 5 or state[b+3] == prior[b+3]),
                        self.name+" data changes at sampling edge")
                self.tx = self.tx*2+state[b+2]
                if b == 5:
                    self.rx = self.rx*2+state[b+3]
                self.clocks += 1
                require(self.clocks <= 17*8, self.name+" payload larger than NRF1")


def decode(raw):
    reader = csv.reader(raw, strict=True)
    header = next(reader, [])
    require(len(header) == len(CHANNELS) and set(header) == set(CHANNELS), "Wrong digital CSV columns")
    mapping = [header.index(s) for s in CHANNELS]
    ce, tx, rx = [], Decoder("TX",1), Decoder("RX",5)
    previous = last = rise = None
    for row in reader:
        if len(row) != len(mapping):
            raise ValueError(f"Line {reader.line_num}: column count")
        bits = [None]
        for i in mapping[1:]:
            if row[i] not in ("0","1"):
                raise ValueError(f"Line {reader.line_num}: unknown digital state")
            bits.append(int(row[i]))
        t = float(row[mapping[0]])*1e6
        if not math.isfinite(t) or (last is not None and t <= last):
            raise ValueError(f"Line {reader.line_num}: invalid or reversed time")
        if not previous:
            require((bits[1],bits[2],bits[4],bits[5],bits[6]) == (1,0,0,1,0),
                    "Start with both SPI ports idle and TX CE low")
        else:
            try:
                if bits[1] == 0:
                    require(not (bits[4] or previous[4]), "TX CE overlaps SPI transaction")
                tx.step(t,previous,bits)
                rx.step(t,previous,bits)
                if bits[4] != previous[4]:
                    require(bits[1] == previous[1] == 1, "TX CE edge during SPI")
                    if bits[4]:
                        rise = t
                    else:
                        require(rise is not None, "Incomplete CE pulse")
                        ce.append((rise,t))
                        rise = None
            except ValueError as error:
                raise ValueError(f"Line {reader.line_num}: {error}") from error
        previous, last = bits, t
    require(previous is not None and tx.start is None and rx.start is None and rise is None,
            "Missing or incomplete final transaction")
    return tx.transactions, rx.transactions, ce


def tx_frames(transactions, pulses, margin, count=nrf.WINDOWS):
    slots = [i for i,r in enumerate(transactions) if r.written[0] == 0xa0]
    require(len(slots) == len(pulses) == count, "Missing or additional transmit packet/CE pulse")
    results = []
    previous = None
    for j, (idx, (up, down)) in enumerate(zip(slots, pulses, strict=True)):
        require(idx >= 3 and (previous is None or idx == previous+3), "Unmatched TX setup or payload")
        pre = transactions[idx-3:idx]
        require([x.written for x in pre] == [b"\x00\x00",b"\xe1",b"\x27\x70"], "TX setup/flush mismatch")
        payload = transactions[idx]
        require(len(payload.written) == 17 and payload.finish < up and
                10 <= down-up-margin and down-up+margin <= 200, f"TX {j+1}: bad CE or payload")
        k = idx+1
        require(k < len(transactions) and down < transactions[k].start and
                transactions[k].written == b"\x07\x00", "Expected TX STATUS poll after CE")
        while k < len(transactions) and transactions[k].written == b"\x07\x00":
            k += 1
        require([x.written for x in transactions[k:k+2]] == [b"\x17\x00", b"\x27\x20"],
                "TX completion reads/clear missing")
        require(transactions[k+1].finish - pre[0].start + margin < 3000, "TX completion too late")
        results.append((pre[0].start, payload, up, down))
        previous = k+2
    require(previous == len(transactions), "Unexpected TX traffic after last completion")
    return results


def rx_frames(transactions, count=nrf.WINDOWS):
    # Crop before the first payload; any leading receiver setup and empty polls
    # are outside the measured burst. All following polls must match the driver.
    reads = [i for i,r in enumerate(transactions) if r.written[0] == 0x61]
    require(len(reads) == count and reads[0] >= 2, "Missing or additional RX read")
    start = reads[0]-2
    for r in transactions[start:]:
        require(len(r.written) == len(r.read) and not r.read[0] & 0x80, "RX SPI failure")
    results = []
    while start < len(transactions):
        group = transactions[start:start+5]
        require(len(group) >= 2 and group[0].written == b"\x00\x00" and group[0].read[1] == 0x0f and
                group[1].written == b"\x17\x00", "Incomplete RX poll or invalid CONFIG")
        fifo = group[1].read[1]
        require(fifo in (0x10,0x11), "RX FIFO fault/full")
        if fifo == 0x11:
            start += 2
            continue
        require(len(group) == 5 and group[2].written == b"\x61"+bytes(16) and
                group[3].written == b"\x27\x70" and group[4].written == b"\x17\x00" and
                group[4].read[1] == 0x11, "Bad RX payload, stale FIFO or missing clear")
        require(group[-1].finish-group[0].start < 2000, "RX poll duration")
        results.append((group[0].start,group[2],group[4].finish))
        start += 5
    require(len(results) == count, "RX framing mismatch")
    return results


def align(decoded, trace, *, error_us, clock_ppm, sample_msps, relative_ppm, sweep=False):
    require(all(math.isfinite(x) for x in (error_us,clock_ppm,sample_msps,relative_ppm)) and
            20 <= sample_msps <= 2000 and 1/sample_msps <= error_us <= 1 and
            0 < clock_ppm <= 1000 and 0 < relative_ppm <= 2000,
            "Check sampling rate, per-edge uncertainty and clock bounds")
    edges = 2*error_us
    fixture = sweep_pair if sweep else nrf
    require(nrf.TRACE.unpack_from(trace) == (fixture.SESSION,42,fixture.WINDOWS,0), "Wrong SWD session")
    tx = tx_frames(decoded[0],decoded[2],edges,fixture.WINDOWS)
    rx = rx_frames(decoded[1],fixture.WINDOWS)
    rows = list(nrf.ROW.iter_unpack(trace[nrf.TRACE.size:]))
    require(len(rows) == fixture.WINDOWS, "Expected complete SWD trace")
    initial = rows[0][0]
    reference = rx[0][0]
    data = []
    for i, ((start,out,up,down),(poll,inp,finish),row) in enumerate(zip(tx,rx,rows,strict=True),1):
        t, seq, age, bearing, quality, lock, _, detected, _ = row
        packet = fixture.encode(seq,detected,age,bearing,quality)
        require(seq == i and out.written[1:] == packet == inp.read[1:], f"Packet {i}: TX/RX/SWD mismatch")
        require(inp.start-down > edges and finish > inp.finish and poll < inp.start,
                f"Packet {i}: impossible receive chronology")
        duration = finish-start
        lower = (duration-edges)/(1+clock_ppm/1e6)
        upper = (duration+edges)/(1-clock_ppm/1e6)
        # Timestamps in SWD are rounded down to milliseconds immediately before
        # reading CONFIG. Drift across the entire burst must be consistent.
        span = poll-reference
        skew = 1000*elapsed(t,initial)-span
        require(abs(skew) <= 1000+edges+span*relative_ppm/1e6,
                f"Packet {i}: SWD clock disagrees with receiver SPI")
        data.append({"sequence":i,"age_ms":age,"rx_lock":lock,"tx_ce_us":down-up,
                     "ce_to_read_us":inp.finish-up,"poll_to_empty_us":finish-poll,
                     "tx_config_to_rx_empty_us":duration,"interval_low_us":lower,"interval_high_us":upper,
                     "rx_swd_skew_us":skew})
    return data


def analyze(csv_path, folder, source, bearing, *, sweep=False, **limits):
    require(source in ("receiver","fixed","sensors"), "Wrong fixture")
    if sweep:
        require(source != "receiver","SRF1 requires the paired fixed or sensors image")
        dumps = sweep_pair.load(folder)
        names = sweep_pair.FILES
        link = sweep_pair.inspect(*dumps,source=="sensors",bearing=bearing,dark=bearing is None)[0]
        trace = dumps[1]
    elif source == "receiver":
        dumps = load_stationary(folder)
        names = NAMES
        link = nrf.inspect(*dumps, bearing, 42)
        trace = dumps[-1]
    else:
        dumps = load_capture(folder)
        names = ("shadow_report","shadow_frames","bench_stats","queue_stats","nrf_stats")
        link = inspect_shadow(*dumps, source=="sensors", bearing)[0]["link"]
        trace = dumps[1]
    with csv_path.open("r",encoding="utf-8-sig",newline="") as logic:
        decoded = decode(logic)
        logic.seek(0)
        digest = file_digest(logic.buffer,"sha256").hexdigest()
    data = align(decoded,trace,sweep=sweep,**limits)
    high = sorted(t["interval_high_us"] for t in data)
    summary = {"source":source,"session":"SRF1" if sweep else "NRF1","power_approved":False,"one_way_delay_measured":False,
               "window":"TX CONFIG CS low to RX empty FIFO CS high","link":link,
               "capture_sha256":{k+".bin":sha256(b).hexdigest() for k,b in zip(names,dumps,strict=True)},
               "raw_csv_sha256":digest,"assumptions":limits,
               "bus_high_us_median":statistics.median(high),"bus_high_us_p99":high[math.ceil(.99*len(high))-1],
               "bus_high_us_max":high[-1],"bus_under_6000us":high[-1] < 6000,
               "min_ce_width_us":min(t["tx_ce_us"] for t in data),
               "worst_sequence":max(data,key=lambda t:t["interval_high_us"])["sequence"]}
    return summary,data


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("digital",type=Path)
    ap.add_argument("directory",type=Path)
    ap.add_argument("--source",choices=("receiver","fixed","sensors"),required=True)
    ap.add_argument("--sweep",action="store_true",help="Select the paired SRF1 250-window captures")
    group=ap.add_mutually_exclusive_group(required=True)
    group.add_argument("--dark",action="store_true")
    group.add_argument("--bearing",type=float)
    ap.add_argument("--sample-msps",type=float,required=True)
    ap.add_argument("--error-us",type=float,required=True,help="Per-edge upper bound, including quantization")
    ap.add_argument("--clock-ppm",type=float,required=True,help="Analyzer timebase bound")
    ap.add_argument("--relative-ppm",type=float,required=True,help="Body-to-analyzer relative drift bound")
    ap.add_argument("--csv",type=Path,help="New file for packet details")
    args=ap.parse_args()
    try:
        summary,data=analyze(args.digital,args.directory,args.source,args.bearing,sweep=args.sweep,
                             error_us=args.error_us,clock_ppm=args.clock_ppm,
                             sample_msps=args.sample_msps,relative_ppm=args.relative_ppm)
        if args.csv:
            with args.csv.open("x",encoding="utf-8-sig",newline="") as stream:
                writer=csv.DictWriter(stream,list(data[0]))
                writer.writeheader()
                writer.writerows(data)
        print(json.dumps(summary,indent=2))
        if summary["link"].get("issues"):
            ap.error("Optical checks failed. Bus timing alone is insufficient.")
        if not summary["bus_under_6000us"]:
            ap.error("Observed bus section alone exceeds the provisional 6 ms budget")
    except (ValueError,OSError,struct.error,csv.Error) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    main()
