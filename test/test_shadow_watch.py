"""Full-burst fixed-axis task observations. No motor pins, triggers, real timing or optics."""
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools"))
import check_shadow_watch as view
from nrf_shadow_host import build, simulate_watch
from test_nrf_shadow import burst, packet, tx
from test_srf_capture import fixture_pair


class Watch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.exe = build(cls.tmp.name, False)
        cls.sweep = build(cls.tmp.name, False, sweep=True)
        cls.packets = burst()
        cls.report, cls.frames, cls.buf = simulate_watch(cls.exe, cls.packets)
        cls.pair = (cls.report, cls.frames, *tx(cls.packets))
        cls.rf, samples = fixture_pair(cls.sweep)
        cls.rf_buf = simulate_watch(cls.sweep, samples, sweep=True, until=1120)[-1]

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_case(self, packets, **options):
        report, frames, buf = simulate_watch(self.exe, packets, **options)
        return view.inspect(buf, (report, frames, *tx(packets)), sweep=False, physical=False,
                            diagnostic=True)

    def test_static_and_timeout(self):
        for sweep, buf, pair, n in ((True, self.rf_buf, self.rf, 223),
                                    (False, self.buf, self.pair, 2023)):
            summary, rows = view.inspect(buf, pair, physical=False, sweep=sweep, bearing=0)
            self.assertEqual(summary["watch_ticks"], n)
            self.assertEqual(summary["request_ticks"], n-19)
            self.assertEqual(summary["short_ram_requests"], 30)
            self.assertFalse(summary["power_approved"] or summary["imu_applied"])
            self.assertEqual(summary["first_request_ms"], 60)
            self.assertEqual(summary["stop_after_packet_ms"], 119)
            comparison = summary["c_link_comparison"]
            last = 9996 if not sweep else 996
            self.assertEqual(comparison["last_packet_ms"], last)
            self.assertEqual(comparison["first_latch_ms"], last+20)
            self.assertEqual(comparison["withheld_ticks"], 12)
            self.assertEqual(comparison["last_withheld_ms"], last+79)
            self.assertFalse(comparison["firmware_modified"])
            self.assertEqual(sum(row["comparison_request"] for row in rows),
                             summary["request_ticks"]-12)
            self.assertFalse(any(r["comparison_request"] for r in rows if r["comparison_latched"]))
            self.assertEqual(summary["reacquisitions"], 0)
            self.assertEqual(rows[-9]["mode_name"], "approach")
            self.assertEqual(rows[-8]["age_ms"], 84)
            self.assertEqual(rows[-8]["request"], 0)
            self.assertEqual(rows[-1]["mode_name"], "stopped")
            self.assertEqual(rows[-1]["flags"], view.STOP | view.DETECT)

    def test_dark_without_arming(self):
        summary, rows = self.run_case(burst(quality=0))
        self.assertIsNone(summary["c_link_comparison"]["first_latch_ms"])
        self.assertEqual(summary["c_link_comparison"]["withheld_ticks"], 0)
        self.assertFalse(any(r["comparison_latched"] for r in rows))

    def test_bearing_switch_weak_and_dark(self):
        packets = self.packets.copy()
        for i in range(700, 1601):
            q = 0 if i < 710 else 51 if 1000 <= i < 1040 else 91
            angle = 0 if q == 0 else -9000 if i < 1200 else 9000
            packets[4*i] = packet(i, angle=angle, quality=q)
        summary, rows = self.run_case(packets)
        self.assertTrue(summary["diagnostic_only"])
        self.assertEqual(summary["reacquisitions"], 4)
        self.assertEqual([k["cause"] for k in summary["interruptions"]],
                         ["no_light", "weak", "lock_restart", "lock_restart", "rx_timeout"])
        self.assertLess(rows[620]["yaw_rad_s"], -1.79)
        self.assertGreater(rows[1000]["yaw_rad_s"], 1.79)
        self.assertEqual(rows[800]["mode_name"], "hold")
        first = summary["interruptions"][3]["resume_ms"]//5 - 1
        self.assertEqual(rows[first]["relative_ms"], 6410)
        self.assertEqual(rows[first-1]["speed_mps"], 0.0)
        self.assertAlmostEqual(rows[first]["speed_mps"], .004, places=5)
        self.assertAlmostEqual(rows[first+1]["speed_mps"], .008, places=5)
        self.assertRaises(ValueError, view.inspect, self.buf, self.pair, sweep=False, physical=False,
                          diagnostic=True, bearing=0)
        data = simulate_watch(self.exe, packets)
        self.assertRaises(ValueError, view.short.inspect, *data[:2], *tx(packets), False, 0)

    def test_clock_jitter_wrap_and_alignment_hysteresis(self):
        packets = {}
        for i in range(1, 2501):
            angle = 4100 if i <= 600 else 3800 if i <= 1200 else 3200 if i <= 1800 else -18000
            packets[4*i + int(i % 8 == 0)] = packet(i, angle=angle, age=2+i%3)
        summary, rows = self.run_case(packets, until=10122, start=0xfffff912)
        self.assertEqual(rows[799]["mode_name"], "align")
        self.assertEqual(rows[1200]["mode_name"], "approach")
        self.assertEqual(rows[1600]["mode_name"], "align")
        self.assertEqual(summary["reacquisitions"], 1)
        self.assertEqual(rows[-1]["mode_name"], "stopped")

    def test_event_after_navigation_cutoff_and_gaps(self):
        for option in [dict(skip={5004}), dict(overrides={5004: (2, 1, 0, 0)}),
                       dict(overrides={6500: (1, 0, 0, 0)})]:
            with self.assertRaises(ValueError):
                self.run_case(self.packets, **option)
        early = {k: v for k, v in self.packets.items() if k < 3000 or k > 3080}
        with self.assertRaises(ValueError):
            self.run_case(early)
        final = {k: v for k, v in self.packets.items() if k < 3000 or k > 3115}
        report, _, buf = simulate_watch(self.exe, final)
        h, _ = view.unpack(buf, False)
        self.assertEqual(h["reason"], view.short.META.unpack_from(report)[3])
        self.assertEqual(h["reason"], 6)
        with self.assertRaises(ValueError):
            self.run_case(final)

    def test_tamper_and_cross_session(self):
        for offset in (0, 4, 8, 12, 20, 28, 32, 36, 40, 44, 48, 52, 56, 60, 12000, -1):
            bad = bytearray(self.buf)
            bad[offset] ^= 1
            with self.subTest(offset=offset):
                with self.assertRaises(ValueError):
                    view.inspect(bad, self.pair, physical=False, sweep=False, bearing=0)
        for buf, pair in ((self.buf[:-1], self.pair), (self.rf_buf, self.pair), (self.buf, self.rf)):
            with self.assertRaises(ValueError):
                view.inspect(buf, pair, physical=False, sweep=False, bearing=0)
        self.assertRaises(ValueError, view.inspect, self.buf, self.pair, physical=True, sweep=False, bearing=0)

    def test_semantic_damage_after_row_checksum(self):
        for col in (0, 4, 8, 12, 14, 16, 17, 18, 19):
            changed = bytearray(self.buf)
            idx = view.HEADER.size + 799*view.TICK.size
            if col in (4, 8):
                struct.pack_into("<f", changed, idx+col, 0.1)
            else:
                changed[idx+col] ^= 1
            struct.pack_into("<I", changed, 52, view.wire.fold(view.wire.SEED,
                             changed[view.HEADER.size:view.HEADER.size+2023*view.TICK.size]))
            with self.subTest(col=col):
                with self.assertRaisesRegex(ValueError, "BFO1 tick"):
                    view.inspect(changed, self.pair, physical=False, sweep=False, bearing=0)

    def test_safe_export(self):
        summary, rows = view.inspect(self.rf_buf, self.rf, sweep=True, physical=False, bearing=0)
        out = Path(self.tmp.name)/"audit"
        view.save(out, summary, rows)
        self.assertEqual(json.loads((out/"report.json").read_text("utf8")), summary)
        self.assertEqual(len((out/"ticks.csv").read_text("utf-8-sig").splitlines()), 224)
        self.assertRaises(FileExistsError, view.save, out, summary, rows)


if __name__ == "__main__":
    unittest.main()
