"""The old NRF1 receiver is read-only input. A re-run must preserve every accepted byte."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools"))
import replay_nrf_capture as replay
import check_nrf_capture as nrf
from nrf_shadow_host import build, simulate
from test_nrf_shadow import tx, packet, burst


class PCReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.directory = Path(cls.temp.name)
        cls.host = build(cls.directory, False)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def dumps(self, packets):
        _, trace = simulate(self.host, packets)
        rows = list(nrf.ROW.iter_unpack(trace[nrf.TRACE.size:]))
        gap = max((b[0]-a[0]) & nrf.MASK for a,b in zip(rows,rows[1:]))
        end = rows[-1][0]
        rx = nrf.RX.pack(1,0,0,0,0,10100,len(rows),0,0,gap,end,(end+100)&nrf.MASK,*rows[-1][1:5])
        return [*tx(packets), rx, trace]

    def test_jitter_and_loss_of_light(self):
        stream = {}
        for i in range(1,2501):
            t = 4*i + [0,0,-1,1,0][i%5] if i > 60 else 4*i
            stream[t] = packet(i, quality=0 if 25 <= i <= 30 else 95)
        data = self.dumps(stream)
        result, rows, ticks = replay.replay(data, 0, self.host)
        self.assertEqual(result["link_lock_changes"], 3)
        self.assertEqual([r["sequence"] for r in result["first_link_changes"]], [3,25,33])
        self.assertEqual(result["request_edges"][-1]["elapsed_ms"], 210)
        self.assertEqual(result["request_edges"][1]["requested"], False)
        self.assertEqual(result["link"]["max_gap_ms"], 6)
        self.assertFalse(result["power_approved"] or result["one_way_delay_measured"])
        self.assertGreater(rows[0][0], rows[-1][0])
        out = self.directory/"case.csv"
        replay.write_table(out, result, rows, ticks)
        with out.open(encoding="utf-8-sig", newline="") as f:
            lines = list(csv.DictReader(f))
        self.assertEqual(len(lines),2542)
        self.assertTrue(all(None not in r and None not in r.values() for r in lines))
        self.assertTrue(all(bool(r["pc_mode"]) == (r["type"] == "tick") for r in lines))
        self.assertEqual(lines[0]["elapsed_ms"],"0")
        self.assertEqual(lines[-1]["elapsed_ms"],"9996")
        self.assertEqual(sum(r["source"] == "pc_replay_fixed" for r in lines),42)
        with self.assertRaises(FileExistsError):
            replay.write_table(out, result, rows, ticks)

    def test_late_light(self):
        data = self.dumps({4*i:packet(i, quality=0 if i<=75 else 96) for i in range(1,2501)})
        result,_,_ = replay.replay(data,0,self.host)
        self.assertFalse(result["responded_to_condition"])
        self.assertEqual(result["ram_requests"],0)
        self.assertEqual(result["link"]["first_lock"],78)

    def test_corrupt(self):
        data = self.dumps(burst())
        for i in range(len(data)):
            with self.assertRaises(ValueError):
                replay.replay([*data[:i],data[i][:-1],*data[i+1:]], 0,self.host)
        for wrong in [None,90,float("nan")]:
            with self.assertRaises(ValueError):
                replay.replay(data,wrong,self.host)
        for i,j in [(2,24),(4,16+4),(4,16+11),(4,16+6)]:
            corrupt = list(data)
            buf = bytearray(data[i])
            buf[j] ^= 1
            corrupt[i] = bytes(buf)
            with self.assertRaises(ValueError):
                replay.replay(corrupt,0,self.host)

    def test_cli_dark(self):
        data = self.dumps(burst(quality=0))
        for name,d in zip(replay.NAMES, data, strict=True):
            (self.directory/(name+".bin")).write_bytes(d)
        cmd=[sys.executable,"tools/replay_nrf_capture.py",self.directory,"--dark",
             "--csv",self.directory/"cli.csv"]
        obj=json.loads(subprocess.check_output(cmd,cwd=ROOT))
        self.assertTrue(obj["responded_to_condition"])
        self.assertEqual(obj["ram_requests"], 0)
        self.assertEqual(data,replay.load(self.directory))
        (self.directory/"nrf_trace.bin").write_bytes(data[-1]+b"\0")
        with self.assertRaises(ValueError):
            replay.load(self.directory)


if __name__ == "__main__":
    unittest.main()
