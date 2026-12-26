"""Check millisecond optical sampling against an independent UART clock."""
import csv
from bisect import bisect_right
from itertools import permutations, product
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))


def sweep(*options, invalid=False):
    cmd = [sys.executable, "tools/check_firmware.py", "--sweep-courses", "--sweep-orders", "12345", *options]
    result = subprocess.run(cmd, text=True, capture_output=True, cwd=ROOT)
    if result.returncode != (2 if invalid else 0):
        raise AssertionError(result.stderr)
    if invalid:
        if "error:" not in result.stderr:
            raise AssertionError(result.stderr)
        return []
    rows = list(csv.DictReader(result.stdout.splitlines()))
    if [r["layout"] for r in rows] != ["A", "B"]:
        raise AssertionError(result.stdout)
    return rows


class HeadSchedule(unittest.TestCase):
    def test_stream_rectangle_routes(self):
        from compare_head_trigger import run
        with (ROOT / "test" / "head-150k-rectangles.csv").open(encoding="ascii") as f:
            rows = list(csv.DictReader(f))
        orders = ["".join(p) for p in permutations("12345")]
        expected = set(product(("560", "700"), ("stream", "stream_rise4"), "EF", orders))
        for r in rows:
            key = r["scan_step_ns"], r["receiver"], r["layout"], r["order"]
            self.assertIn(key, expected)
            expected.remove(key)
            self.assertEqual((r["diameter_mm"], r["retention"], r["capture_phase_ms"], r["jitter_ms"]),
                             ("240", "0.025", "0", "1"))
            self.assertEqual(r["outcome"] == "complete", int(r["triggers"]) == 5)
            self.assertEqual(r["wheel_fault"], "0")
            self.assertGreater(float(r["min_clearance_m"]), .23)
            self.assertLess(int(r["drive_max_age_bound_ms"]), 100)
        self.assertFalse(expected)
        for step, mode in ((560, "stream"), (700, "stream_rise4")):
            select = [r for r in rows if r["receiver"] == mode and int(r["scan_step_ns"]) == step]
            sample = sorted({"12345", "34152", *(r["order"] for r in select if r["outcome"] != "complete")})
            rerun = run(("EF", 240, .025, mode, False, "jitter", 0),
                        selected_orders=",".join(sample), scan_step_ns=step)
            self.assertEqual([{k: str(v) for k, v in r.items()} for r in rerun],
                             [r for r in select if r["order"] in sample])

    def test_pooled_level_pose_grid(self):
        def load(name):
            with (ROOT / "test" / name).open(encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
            data = {(r["diameter_mm"], r["retention"], r["distance_mm"], r["bearing_deg"], r["mount"]): r
                    for r in rows}
            self.assertEqual(len(data), len(rows))
            return data
        previous = load("固定头4ms联合相位定点对照.csv")
        trial = load("单轴4ms联合相位定点对照.csv")
        self.assertEqual(len(trial), 3 * 2560)
        for key, r in previous.items():
            if key[-1] != "pool":
                continue
            self.assertEqual(trial[key], r)
            for mount in ("pool_rise4", "pool_rise4_level60"):
                row = trial[(*key[:-1], mount)]
                self.assertEqual(int(row["windows"]), 250)
                self.assertEqual(sum(int(row[k]) for k in ("missed", "wrong", "accurate")), 250)
                self.assertTrue(0 <= int(row["max_miss_ms"]) <= int(row["max_unusable_ms"]) <= 1000)

    def test_approach_trace(self):
        from compare_head_level import OPTIONS
        cmd = [sys.executable, "tools/check_firmware.py", *OPTIONS, "--sweep-orders", "14235",
               "--sweep-uart", "jitter", "--sweep-pitch-wave", "5", "2", "--sweep-shell-retention", "0.025",
               "--phase-pool", "--sweep-approach-trace", "--sweep-field-diagnostics"]
        result = subprocess.run(cmd, check=True, text=True, capture_output=True, cwd=ROOT)
        run = next(r for r in csv.DictReader(result.stdout.splitlines()) if r["layout"] == "D")
        rows = [r for r in csv.DictReader(result.stderr.splitlines())
                if r["width_m"] == "7.00" and r["active_index"] == run["triggers"]]
        nearest = min(float(r["distance_m"]) for r in rows)
        self.assertAlmostEqual(nearest, float(run["closest_target_distance_m"]), delta=.0000051)
        self.assertGreater(nearest, .050)
        self.assertEqual(run["outcome"], "timeout")
        self.assertTrue(all(float(r["distance_m"]) <= .300 and int(r["ms"]) % 5 == 0 for r in rows))
        self.assertTrue(any(r["drive"] == "1" for r in rows))
        self.assertTrue(all(r["detected"] == r["reference"] == "1" and r["overspeed"] == "0"
                            for r in rows if r["drive"] == "1"))
        self.assertEqual((rows[-1]["drive"], rows[-1]["speed_mps"]), ("0", "0.00000"))

    def test_pooled_pose_grid(self):
        def load(name):
            with (ROOT / "test" / name).open(encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 5120)
            data = {(r["diameter_mm"], r["retention"], r["distance_mm"], r["bearing_deg"], r["mount"]): r
                    for r in rows}
            self.assertEqual(len(data), len(rows))
            return data
        baseline = load("固定头4ms弱光定点对照.csv")
        pooled = load("固定头4ms联合相位定点对照.csv")
        for key, r in baseline.items():
            if key[-1] != "weak":
                continue
            self.assertEqual(r, pooled[key])
            trial = pooled[(*key[:-1], "pool")]
            self.assertEqual(int(trial["windows"]), 250)
            self.assertEqual(sum(int(trial[k]) for k in ("missed", "wrong", "accurate")), 250)
            for col in ("no_direct", "below_threshold"):
                self.assertEqual(r[col], trial[col])
            self.assertTrue(0 <= int(trial["max_miss_ms"]) <= int(trial["max_unusable_ms"]) <= 1000)

    def test_weak_route_error_trace(self):
        from compare_head_level import OPTIONS
        cmd = [sys.executable, "tools/check_firmware.py", *OPTIONS, "--sweep-orders", "32451",
               "--sweep-uart", "jitter", "--sweep-pitch-wave", "5", "2", "--sweep-shell-retention", "0.025",
               "--weak-carrier", "--sweep-bearing-errors", "--sweep-field-diagnostics"]
        result = subprocess.run(cmd, check=True, text=True, capture_output=True, cwd=ROOT)
        runs = list(csv.DictReader(result.stdout.splitlines()))
        errors = list(csv.DictReader(result.stderr.splitlines()))
        self.assertEqual([r["layout"] for r in runs], ["C", "D"])
        self.assertEqual(len(errors), sum(int(r["shell_bad_bearing"]) for r in runs))
        self.assertTrue(errors)
        for row in errors:
            self.assertEqual((row["width_m"], row["active_index"], row["lit"], row["transition"],
                              row["previous_drive_enabled"]), ("7.00", "3", "1", "0", "0"))
            self.assertTrue(.087 <= float(row["distance_m"]) <= .089)
            self.assertLess(float(row["speed_mps"]), .002)
            # Angles in the trace are independently rounded to a hundredth of a degree.
            self.assertGreaterEqual(abs(float(row["true_deg"]) - float(row["observed_deg"])), 22.49)

    def test_weak_pose_grid(self):
        pairs = {}
        with (ROOT / "test" / "固定头4ms弱光定点对照.csv").open(encoding="utf-8-sig") as stream:
            for r in csv.DictReader(stream):
                key = tuple(r[k] for k in ("diameter_mm", "retention", "distance_mm", "bearing_deg"))
                group = pairs.setdefault(key, {})
                self.assertNotIn(r["mount"], group)
                self.assertEqual(int(r["windows"]), 250)
                self.assertEqual(sum(int(r[k]) for k in ("missed", "wrong", "accurate")), 250)
                group[r["mount"]] = r
        self.assertEqual(len(pairs), 2560)
        for group in pairs.values():
            self.assertEqual(set(group), {"reject", "weak"})
            a, b = group["reject"], group["weak"]
            for key in ("no_direct", "below_threshold"):
                self.assertEqual(a[key], b[key])
            for key in ("missed", "max_miss_ms", "max_unusable_ms"):
                self.assertGreaterEqual(int(a[key]), int(b[key]))
            for key in ("accurate", "wrong"):
                self.assertLessEqual(int(a[key]), int(b[key]))

    def test_level_pose_grid(self):
        distances = [*range(50, 401, 25), 450, 500, 600, 800, 1000]
        expected = set(product((240, 250), ("fixed", "level60"), ("0.025", "0.1"),
                               distances, (11.25 * i for i in range(32))))
        geometry = {}
        with (ROOT / "test" / "单轴调平4ms定点对照.csv").open(encoding="utf-8-sig") as stream:
            for r in csv.DictReader(stream):
                shell, mode, retention = int(r["diameter_mm"]), r["mount"], r["retention"]
                distance, angle = int(r["distance_mm"]), float(r["bearing_deg"])
                expected.remove((shell, mode, retention, distance, angle))
                key = shell, mode, distance, angle
                direct_loss = int(r["no_direct"])
                self.assertEqual(geometry.setdefault(key, direct_loss), direct_loss)
                self.assertTrue(0 <= direct_loss <= 250)
                if retention == "0.025":
                    # Even a perfectly aligned channel cannot reach 12 counts through the shell.
                    self.assertGreaterEqual(int(r["below_threshold"]), direct_loss)
                self.assertEqual(int(r["windows"]), 250)
                self.assertEqual(sum(int(r[k]) for k in ("missed", "wrong", "accurate")), 250)
                dark, lost = int(r["max_miss_ms"]), int(r["max_unusable_ms"])
                self.assertTrue(0 <= dark <= lost <= 1000)
                self.assertEqual((dark % 4, lost % 4), (0, 0))
                self.assertLessEqual(dark, 4 * int(r["missed"]))
                self.assertLessEqual(lost, 4 * (250 - int(r["accurate"])))
        self.assertFalse(expected)

    def test_pose_level_has_no_effect_without_motion(self):
        args = [sys.executable, "tools/check_firmware.py", "--sweep-courses", "--sweep-uart", "jitter",
                "--sweep-fixed-poses", "--sweep-shell-retention", "0.025", "--sweep-half-angle-deg", "75",
                "--reject-10k", "--sweep-head-rise-mm", "4"]
        fixed = subprocess.check_output(args, cwd=ROOT)
        self.assertEqual(len(fixed.splitlines()), 641)
        self.assertEqual(fixed, subprocess.check_output(args + ["--sweep-level-ms", "60"], cwd=ROOT))

    def test_paired_sweep_records(self):
        # Count final-byte deliveries independently, including the pending
        # window at the end. The controller runs only through 124995 on timeout.
        from compare_head_level import ORDERS
        keys = {}
        full = ["".join(p) for p in permutations("12345")]
        short = ORDERS.split(",")
        challenge = "34152,34521,35241,53142,14235,14253,42153,34512,51342,51432,31524,12435,25431,32415,53214,45231".split(",")
        stream_modes = ("stream", "stream_rise4", "stream_rise4_level60")
        for suffix, orders, phases, modes in (
            ("全灯序", full, range(1), ("stock", "reject")),
            ("相位对照", short, range(4), ("stock", "reject")),
            ("升高全灯序", full, range(1), ("reject", "reject_rise4")),
            ("升高相位对照", short, range(4), ("reject", "reject_rise4")),
            ("调平全灯序", full, range(1), ("reject_rise4", "reject_rise4_level60")),
            ("调平相位对照", short, range(4), ("reject_rise4", "reject_rise4_level60")),
            ("弱光全灯序", full, range(1), ("reject", "weak")),
            ("弱光相位对照", short, range(4), ("reject", "weak")),
            ("联合相位全灯序", full, range(1), ("weak", "pool")),
            ("联合相位起点对照", short, range(4), ("weak", "pool")),
            ("单轴4ms联合相位全灯序", full, range(1), ("pool", "pool_rise4", "pool_rise4_level60")),
            ("单轴4ms联合相位起点对照", short, range(4), ("pool", "pool_rise4", "pool_rise4_level60")),
            ("head-150k-routes", full, range(1), stream_modes),
            ("head-150k-stress", challenge, range(4), stream_modes),
            ("head-150k-560ns", full, range(1), stream_modes),
            ("head-150k-700ns", challenge, range(4), stream_modes),
        ):
            expected = set(product(("0.025", "0.1"), modes, "CD", orders, phases))
            count = len(expected)
            name = "单轴调平4ms串口" + suffix[2:] if suffix.startswith("调平") else "固定头4ms串口" + suffix
            if suffix.startswith(("单轴", "head-")):
                name = suffix
            with (ROOT / "test" / f"{name}.csv").open(encoding="utf-8-sig") as stream:
                rows = list(csv.DictReader(stream))
            for phase in phases:
                arrivals = [ms + (1, 2, 3, 2)[i % 4] for i, ms in enumerate(range(124 + phase, 145001, 4))]
                received = [ms for ms in arrivals if not 5000 <= ms < 5250]
                gaps = max(b - a for a, b in zip(received, received[1:]))
                double_at = [b for a, b in zip(received, received[1:]) if (a + 4) // 5 == (b + 4) // 5]
                for row in rows:
                    if int(row["capture_phase_ms"]) != phase:
                        continue
                    key = row["retention"], row["receiver"], row["layout"], row["order"], phase
                    self.assertIn(key, expected)
                    expected.remove(key)
                    step = row.get("scan_step_ns")
                    self.assertEqual(step, {"head-150k-560ns": "560", "head-150k-700ns": "700"}.get(name))
                    self.assertEqual(keys.setdefault((*key, step), row), row)
                    self.assertEqual((row["diameter_mm"], row["frame_ms"], row["jitter_ms"]), ("240", "4", "1"))
                    self.assertIn(row["outcome"], ("complete", "timeout", "field_hold"))
                    self.assertEqual(row["outcome"] == "complete", int(row["triggers"]) == 5)
                    self.assertEqual(row["wheel_fault"], "0")
                    self.assertGreater(float(row["min_clearance_m"]), 0.23)
                    end = int(row["time_ms"]) + int(row["finish_settle_ms"]) if row["outcome"] == "complete" else 124995
                    self.assertEqual(int(row["windows"]), (end - 120 - phase) // 4)
                    self.assertEqual(int(row["delivered"]), bisect_right(received, end))
                    self.assertEqual(int(row["dropped"]), bisect_right(arrivals, end) - bisect_right(received, end))
                    self.assertEqual(int(row["two_rx_ticks"]), bisect_right(double_at, end))
                    self.assertEqual(int(row["max_rx_gap_ms"]), gaps)
                    self.assertLess(int(row["drive_max_age_bound_ms"]), 100)
            self.assertFalse(expected)
            self.assertEqual(len(rows), count)

    def test_stream_route_regression(self):
        from compare_head_trigger import run
        selected = "34152,34521,35241,53142,14235"
        with (ROOT / "test" / "head-150k-routes.csv").open(encoding="ascii") as f:
            rows = list(csv.DictReader(f))
        for mode in ("stream", "stream_rise4"):
            rerun = run(("CD", 240, .025, mode, False, "jitter", 0), selected_orders=selected)
            expected = {(r["layout"], r["order"]): r for r in rows
                        if r["receiver"] == mode and r["retention"] == "0.025" and r["order"] in selected.split(",")}
            self.assertEqual(len(rerun), 10)
            for row in rerun:
                self.assertEqual({k: str(v) for k, v in row.items()}, expected[row["layout"], row["order"]])
            self.assertEqual(sum(r["outcome"] == "complete" for r in rerun), 6 if mode == "stream" else 10)
        sweep("--stream-150k", invalid=True)
        sweep("--stream-150k", "--sweep-uart", "fixed", "--phase-pool", invalid=True)
        sweep("--stream-150k", "--sweep-uart", "fixed", "--reject-10k", invalid=True)
        sweep("--stream-150k", "--sweep-uart", "fixed", "--scan-step-ns", "834", invalid=True)
        sweep("--sweep-uart", "fixed", "--scan-step-ns", "560", invalid=True)

    def test_stream_scan_step(self):
        from compare_head_trigger import run
        for step, phase in ((560, 0), (700, 2)):
            with (ROOT / "test" / f"head-150k-{step}ns.csv").open(encoding="ascii") as f:
                rows = list(csv.DictReader(f))
            rerun = run(("CD", 240, .025, "stream_rise4", False, "jitter", phase),
                        selected_orders="34152", scan_step_ns=step)
            expected = [r for r in rows if r["order"] == "34152" and r["retention"] == "0.025"
                        and r["receiver"] == "stream_rise4" and int(r["capture_phase_ms"]) == phase]
            self.assertEqual(len(expected), 2)
            self.assertEqual([{k: str(v) for k, v in r.items()} for r in rerun], expected)

    def test_stream_stop_outside_model_trigger(self):
        from compare_head_level import OPTIONS
        cmd = [sys.executable, "tools/check_firmware.py", *OPTIONS, "--sweep-orders", "34152",
               "--sweep-uart", "jitter", "--sweep-uart-phase", "2", "--sweep-pitch-wave", "5", "2",
               "--sweep-shell-retention", "0.025", "--stream-150k", "--sweep-head-rise-mm", "4",
               "--sweep-approach-trace", "--sweep-field-diagnostics"]
        result = subprocess.run(cmd, check=True, text=True, capture_output=True, cwd=ROOT)
        runs = list(csv.DictReader(result.stdout.splitlines()))
        self.assertEqual([(r["layout"], r["outcome"]) for r in runs], [("C", "complete"), ("D", "timeout")])
        rows = [r for r in csv.DictReader(result.stderr.splitlines())
                if r["width_m"] == "7.00" and r["active_index"] == "4"]
        self.assertAlmostEqual(min(float(r["distance_m"]) for r in rows), .0510891, places=6)
        self.assertTrue(any(r["drive"] == "1" for r in rows))
        self.assertTrue(all(r["detected"] == r["reference"] == "1" and r["overspeed"] == "0"
                            for r in rows if r["drive"] == "1"))
        self.assertEqual({r["detected"] for r in rows[-200:]}, {"0", "1"})
        self.assertEqual((rows[-1]["drive"], rows[-1]["speed_mps"]), ("0", "0.00000"))

    def check_row(self, row, phase, delays, outage_start, duration=250):
        self.assertEqual((row["outcome"], row["triggers"]), ("complete", "5"))
        self.assertEqual(int(row["frame_ms"]), 4)
        self.assertEqual(int(row["capture_phase_ms"]), phase)
        self.assertEqual(int(row["jitter_ms"]), int(len(delays) > 1))
        end = int(row["time_ms"]) + 60
        windows = list(range(124 + phase, end + 1, 4))
        arrivals = [t + delays[i % len(delays)] for i, t in enumerate(windows)]
        received = [t for t in arrivals if t <= end and not outage_start <= t < outage_start + duration]
        self.assertEqual(int(row["windows"]), len(windows))
        self.assertEqual(int(row["dropped"]), sum(outage_start <= t < outage_start + duration for t in arrivals))
        self.assertEqual(int(row["delivered"]), len(received))
        self.assertEqual(int(row["max_rx_gap_ms"]), max(b - a for a, b in zip(received, received[1:])))
        ticks = [(t + 4) // 5 for t in received]
        self.assertEqual(int(row["two_rx_ticks"]), len(ticks) - len(set(ticks)))
        self.assertGreater(int(row["two_rx_ticks"]), 0)
        self.assertLess(int(row["drive_max_age_bound_ms"]), 100)
        self.assertGreaterEqual(int(row["first_drive_ms"]), 1010)
        self.assertLessEqual(int(row["first_drive_ms"]), 1025)
        self.assertLessEqual(int(row["transition_bad_bearings"]), int(row["transition_windows"]))

    def test_fixed(self):
        for row in sweep("--sweep-uart", "fixed"):
            self.check_row(row, 0, [2], 5000)
            self.assertEqual(int(row["first_drive_ms"]), 1015)
            self.assertLessEqual(int(row["transition_windows"]), 5)

    def test_non_aligned_gap(self):
        for row in sweep("--sweep-uart", "jitter", "--sweep-uart-phase", "3", "--sweep-lamp-gap-ms", "17"):
            self.check_row(row, 3, [1, 2, 3, 2], 5000)
            self.assertGreaterEqual(int(row["transition_windows"]), 5)

    def test_handover_outage(self):
        for row in sweep("--sweep-uart", "jitter", "--sweep-uart-phase", "2", "--sweep-lamp-gap-ms", "50",
                         "--sweep-handover-outage", "1,250"):
            self.check_row(row, 2, [1, 2, 3, 2], int(row["handover_blackout_start_ms"]))
            self.assertLessEqual(int(row["handover_gate_off_delay_ms"]), 80)
            self.assertGreaterEqual(int(row["handover_resume_delay_ms"]), 6)

    def test_invalid(self):
        sweep("--sweep-approach-trace", invalid=True)
        sweep("--sweep-uart", "jitter", "--sweep-approach-trace", "--sweep-bearing-errors", invalid=True)
        sweep("--weak-carrier", invalid=True)
        sweep("--weak-carrier", "--sweep-uart", "fixed", "--sweep-head-min-amplitude", "1", invalid=True)
        sweep("--sweep-bearing-errors", invalid=True)
        sweep("--sweep-uart-phase", "3", invalid=True)
        sweep("--sweep-uart", "fixed", "--sweep-uart-phase", "4", invalid=True)
        sweep("--sweep-uart", "jitter", "--sweep-switch-splice", invalid=True)
