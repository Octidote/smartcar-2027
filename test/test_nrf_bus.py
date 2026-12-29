"""Synthetic SPI logic levels, transaction mutations and uncertainty checks. No physical evidence."""
from dataclasses import replace
from hashlib import file_digest
import io
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools"))
import check_nrf_bus as bus
import check_nrf_capture as nrf
from test_nrf_shadow import tx, burst
from replay_nrf_capture import NAMES

LIMITS = dict(error_us=.05, clock_ppm=25, sample_msps=25, relative_ppm=120)


def transactions_for(packets):
    transactions = ([], [], [])
    out, inp, pulses = transactions
    def add(port, t, written, read=b""):
        port.append(bus.Transfer(t,t+2+3.2*len(written),written,read))
    for i,packet in enumerate(packets.values(),1):
        t = i*4000
        for dt,command in [(0,b"\x00\x00"),(10,b"\xe1"),(20,b"\x27\x70"),(30,b"\xa0"+packet),
                           (140,b"\x07\x00"),(500,b"\x07\x00"),(510,b"\x17\x00"),(520,b"\x27\x20")]:
            add(out,t+dt,command)
        pulses.append((t+90,t+105))
        for dt,command,reply in [(800,b"\x00\x00",b"\x40\x0f"),(810,b"\x17\x00",b"\x40\x10"),
                (820,b"\x61"+bytes(16),b"\x40"+packet),(880,b"\x27\x70",b"\x4e\x00"),
                (890,b"\x17\x00",b"\x0e\x11"),(1800,b"\x00\x00",b"\x0e\x0f"),(1810,b"\x17\x00",b"\x0e\x11")]:
            add(inp,t+dt,command,reply)
    return transactions


def fixture():
    records = []
    packets = burst()
    transactions = transactions_for(packets)
    base = nrf.MASK-150
    for i in range(1,len(packets)+1):
        stamp = (base+4*i)&nrf.MASK
        records.append(nrf.ROW.pack(stamp,i,3,0,93,min(i,3),0,1,0))
    trace = nrf.TRACE.pack(nrf.SESSION,42,len(records),0)+b"".join(records)
    rx = nrf.RX.pack(1,0,0,0,0,10150,len(records),0,0,4,stamp,stamp+150,len(records),3,0,93)
    return transactions, (*tx(packets),rx,trace)


def levels(transactions, dest, count=1):
    """Serialize mode-0 edges on a 25 MS/s grid. Reuse each repeated transaction."""
    out, inp, pulses = transactions
    order = sorted([(r.start,1,r) for r in out[:8*count]]+[(r.start,5,r) for r in inp[:7*count]]+
                   [(p[0],4,p) for p in pulses[:count]])
    dest.write(",".join(bus.CHANNELS)+"\n")
    state=[None,1,0,0,0,1,0,0,0]
    previous=-1
    def sample(ns):
        nonlocal previous
        if ns<=previous:
            raise ValueError("test fixture reversed")
        previous=ns
        dest.write(f"{ns//1000000000}.{ns%1000000000:09d},"+",".join(map(str,state[1:]))+"\n")
    sample(0)
    for t,b,item in order:
        ns=round(t*1000)
        if b==4:
            state[4]=1
            sample(ns)
            state[4]=0
            sample(round(item[1]*1000))
            continue
        state[b]=0
        sample(ns)
        ns+=1000
        for i,value in enumerate(item.written):
            for bit in reversed(range(8)):
                state[b+2]=(value>>bit)&1
                if b==5:
                    state[b+3]=(item.read[i]>>bit)&1
                sample(ns)
                state[b+1]=1
                sample(ns+200)
                state[b+1]=0
                ns+=400
        sample(ns)
        state[b]=1
        sample(round(item.finish*1000))
    sample(previous+1000)


class CommonClock(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.channels,cls.dumps = fixture()
        cls.trace=cls.dumps[-1]

    def test_decode(self):
        sample=io.StringIO()
        levels(self.channels,sample,2)
        encoded=sample.getvalue()
        out,inp,pulses=bus.decode(io.StringIO(encoded))
        self.assertEqual([x.written for x in out],[x.written for x in self.channels[0][:16]])
        self.assertEqual([x.read for x in inp],[x.read for x in self.channels[1][:14]])
        self.assertEqual(len(pulses),2)
        for variant in [encoded.replace("tx_sck","tx_ce"),encoded.replace("0.000000000,1","0.000000000,0"),
                        encoded.replace("0.000000000,1","0.000000000,X"),encoded[:120],
                        encoded.replace("0.000000000","NaN"),encoded.replace("0.000000000","4.00000")]:
            with self.assertRaises(ValueError):
                bus.decode(io.StringIO(variant))

    def test_all_rows(self):
        data=bus.align(self.channels,self.trace,**LIMITS)
        self.assertEqual(len(data),2500)
        self.assertAlmostEqual(data[0]["tx_config_to_rx_empty_us"],898.4)
        self.assertTrue(all(898.4<r["interval_high_us"]<899 and r["rx_swd_skew_us"]==0 for r in data))

    def test_corruption(self):
        for side,index,change in [(0,3,dict(written=b"\xb0"+bytes(16))),
                                  (0,11,dict(written=b"\xa0"+bytes(16))),
                                  (0,6,dict(written=b"\x00\x00")),
                                  (1,1,dict(read=b"\x40\x12")),(1,2,dict(read=b"\x40"+bytes(16))),
                                  (1,3,dict(written=b"\x27\x20")),(1,4,dict(read=b"\x0e\x10")),
                                  (1,14,dict(start=10000)),(1,4,dict(read=b"\x8e\x11"))]:
            channels=list(map(list,self.channels))
            channels[side][index]=replace(channels[side][index],**change)
            with self.assertRaises(ValueError):
                bus.align(channels,self.trace,**LIMITS)
        for side in range(3):
            channels=list(map(list,self.channels))
            channels[side].pop(15)
            with self.assertRaises(ValueError):
                bus.align(channels,self.trace,**LIMITS)
        for pulse in [(4090,4100),(4010,4026),(4090,4350)]:
            channels=list(map(list,self.channels))
            channels[-1][0]=pulse
            with self.assertRaises(ValueError):
                bus.align(channels,self.trace,**LIMITS)

    def test_bad_evidence(self):
        for key,val in [("error_us",0),("clock_ppm",float("nan")),("sample_msps",10),("relative_ppm",-1)]:
            with self.assertRaises(ValueError):
                bus.align(self.channels,self.trace,**{**LIMITS,key:val})
        for i in [16,16*54,16*2400]:
            bad=bytearray(self.trace)
            bad[i+1]^=32
            with self.assertRaises(ValueError):
                bus.align(self.channels,bad,**LIMITS)


def exercise_full_export(path):
    """Optional slow integration with a complete synthetic raw CSV printed to a new path."""
    channels, dumps=fixture()
    with path.open("x",encoding="utf-8-sig",newline="") as dest:
        levels(channels,dest,nrf.WINDOWS)
    with tempfile.TemporaryDirectory() as folder:
        for key,raw in zip(NAMES,dumps,strict=True):
            (Path(folder)/(key+".bin")).write_bytes(raw)
        report, rows=bus.analyze(path,Path(folder),"receiver",0,**LIMITS)
    with path.open("rb") as f:
        assert report["raw_csv_sha256"] == file_digest(f,"sha256").hexdigest()
    assert len(rows)==nrf.WINDOWS and not report["one_way_delay_measured"] and not report["power_approved"]
    print("Synthetic full export",path.stat().st_size,len(rows),report["bus_high_us_max"])


if __name__=="__main__":
    if len(sys.argv)==3 and sys.argv[1]=="--full":
        exercise_full_export(Path(sys.argv[2]))
    else:
        unittest.main()
