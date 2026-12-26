"""Exercise the head cutoff verifier with synthetic shared-clock captures."""

from binascii import crc_hqx
import csv
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from check_head_terminal_cutoff import analyze
from replay_head_bench import frame


class HeadTerminalCutoffTest(unittest.TestCase):
    def check_capture(self, mode, falls, *, alarm_rx=True, restart=False, age=4, alarm_tx=17, partial=False):
        with TemporaryDirectory() as temp:
            uart_path = Path(temp) / "uart.csv"
            logic_path = Path(temp) / "logic.csv"
            with uart_path.open("w", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("name", "type", "start_time", "duration", "data"))
                for seq in range(4):
                    self.write_observation(writer, 1 + 4 * seq, frame(seq, age_ms=age))
                if mode == "alarm":
                    if partial:
                        self.write_observation(writer, 17, frame(4)[:5])
                    payload = struct.pack("<BBIHHhH", 0x10, 0, 1, 8 if partial else 7, 0, 0, 0)
                    alarm = payload + struct.pack("<H", crc_hqx(payload, 0xFFFF))
                    self.write_observation(writer, alarm_tx, alarm, received=alarm_rx)
            with logic_path.open("w", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("time_s", "run_req", "drive_en_left", "drive_en_right"))
                for index in range(3401):
                    writer.writerow((f"{index / 20000:.7f}",
                                     *(int(index < fall * 20 or (restart and index >= 2400)) for fall in falls)))
            return analyze(uart_path, logic_path, mode, 5, 0.05, 1.0, 50, 0.05)

    @staticmethod
    def write_observation(writer, head_ms, packet, received=True):
        for channel, offset in (("Head TX", 0), ("Body RX", 2)):
            if offset and not received:
                continue
            for index, byte in enumerate(packet):
                writer.writerow((channel, "data", f"{(head_ms + offset + index * 0.1) / 1000:.8f}",
                                 "0.0001", f"0x{byte:02x}"))

    def test_terminal_alarm_stops_both_outputs_and_requires_delivery(self):
        good = self.check_capture("alarm", (23, 23.05, 23.1), alarm_tx=18, partial=True)
        self.assertTrue(good["passed"], good)
        self.assertEqual(good["last_healthy_sequence"], 3)
        self.assertAlmostEqual(good["terminal_body_rx_ms"], 21.6)
        with self.assertRaisesRegex(ValueError, "received terminal loss"):
            self.check_capture("alarm", (23, 23, 23), alarm_rx=False)
        late = self.check_capture("alarm", (23, 23, 28))
        self.assertEqual(late["issues"], ["drive_en_right missed cutoff timing"])
        early = self.check_capture("alarm", (18, 23, 23))
        self.assertIn("run_req could not be shown to fall after the event", early["issues"])

    def test_silence_uses_remaining_frame_age_and_rejects_reenable(self):
        good = self.check_capture("silence", (53, 53.05, 53.1), age=60)
        self.assertTrue(good["passed"], good)
        self.assertEqual(good["last_healthy_timeout_ms"], 35)
        self.assertIsNone(good["terminal_body_rx_ms"])
        self.assertFalse(self.check_capture("silence", (53, 53, 53), age=60, restart=True)["passed"])
        self.assertFalse(self.check_capture("silence", (53, 53, 98), age=60)["passed"])


if __name__ == "__main__":
    unittest.main()
