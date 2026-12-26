"""Regression tests for lock evidence from paired UART captures."""

import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from calibrate_head_link import inspect_outage
from replay_head_bench import frame


class HeadLinkTimingTest(unittest.TestCase):
    def inspect(self, arrivals, ages=None):
        ages = ages or {}
        with TemporaryDirectory() as temp:
            path = Path(temp) / "uart.csv"
            with path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(("name", "type", "start_time", "duration", "data"))
                for seq in range(56):
                    packet = frame(seq, age_ms=ages.get(seq, 0))
                    self.write_packet(writer, "Head TX", 4 * seq, packet)
                    if seq in arrivals:
                        self.write_packet(writer, "Body RX", arrivals[seq] - 1.6, packet)
            return inspect_outage(path, error_ms=0.05, transport_bound=5)

    @staticmethod
    def write_packet(writer, channel, start_ms, packet):
        for index, byte in enumerate(packet):
            writer.writerow((channel, "data", f"{(start_ms + index * 0.1) / 1000:.9f}",
                             "0.0001", f"0x{byte:02x}"))

    def test_delayed_observations_before_confirmed_outage(self):
        initial_lock = {seq: 4 * seq + 4 for seq in range(5)}
        delayed = {seq: 4 * seq + 32 for seq in range(5, 10)}
        normal = {seq: 4 * seq + 4 for seq in (*range(20, 26), *range(47, 56))}
        result = self.inspect(initial_lock | delayed | normal)

        self.assertEqual(result["timeout_gaps"], 1)
        self.assertEqual(result["outages"][0]["last_sequence_before_gap"], 25)
        self.assertEqual(result["outages"][0]["timely_relock_sequence"], 49)
        self.assertEqual(result["overdue_lock_candidates"], [])
        self.assertEqual([row["sequence"] for row in result["delayed_lock_candidates"]], list(delayed))
        self.assertEqual({row["phase"] for row in result["delayed_lock_candidates"]},
                         {"outside_confirmed_recovery"})

    def test_sub_three_ms_burst_can_cross_three_receiver_ticks(self):
        normal = {seq: 4 * seq + 4 for seq in (*range(5), *range(47, 56))}
        result = self.inspect(normal | {5: 128.45, 6: 131.05, 7: 134.25})
        candidate, = result["overdue_lock_candidates"]
        self.assertEqual(candidate["phase"], "outage_recovery")
        self.assertEqual(candidate["sequence"], 7)
        self.assertEqual([row["sequence"] for row in candidate["evidence"]], [5, 6, 7])
        self.assertEqual(result["outages"][0]["timely_relock_sequence"], 49)

        too_fast = self.inspect(normal | {5: 128.45, 6: 130.25, 7: 132.05})
        self.assertEqual(too_fast["overdue_lock_candidates"], [])
        self.assertEqual(too_fast["delayed_lock_candidates"], [])
        self.assertEqual(too_fast["outages"][0]["timely_relock_sequence"], 49)

    def test_borderline_gaps_do_not_prove_timely_recovery(self):
        normal = {seq: 4 * seq + 4 for seq in (*range(5), *range(41, 56))}
        result = self.inspect(normal | {38: 156, 39: 159.2, 40: 162.4}, {39: 3, 40: 6})

        self.assertEqual(result["outages"][0]["timely_relock_sequences"], [40, 41, 42])
        self.assertEqual(result["delayed_lock_candidates"], [])


if __name__ == "__main__":
    unittest.main()
