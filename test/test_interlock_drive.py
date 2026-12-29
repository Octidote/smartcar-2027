"""Synthetic 8-channel direction captures. These never constitute physical evidence."""
from collections import defaultdict
from contextlib import contextmanager
import csv
import pathlib
import tempfile
import unittest

from check_interlock_drive import HEADER, TEMPLATE, assess


def waveform(mode="ab", rate=10, first=6500, second=40000, count=5):
    # Times below are in microseconds. One 5 ms control tick for selection,
    # a sustained zero state before reversal, then a second selection.
    trace = defaultdict(dict)
    def pulse(field, start, end):
        trace[round(start*rate)][field] = 1
        trace[round(end*rate)][field] = 0

    pulse("run_req", 1200, 46000)
    pulse("sleep", 1200.2, 46000.5)
    pulse("echo", 1200.3, 46000.7)
    for i, key in enumerate(mode):
        pulse(key, 1400 if not i else second-4900, 10000 if not i else 45000)
        leg = "in1" if key == "a" else "in2"
        for j in range(count):
            t = (first if not i else second) + 50*j
            pulse("pwm", t, t+7.5)
            pulse(leg, t+.1, t+7.6)
    rows = []
    state = {key: 0 for key in HEADER[1:]}
    for k in sorted({0, 48000*rate, *trace}):
        state.update(trace[k])
        rows.append([f"{k/(rate*1e6):.9f}", *state.values()])
    return rows


@contextmanager
def file(rows, header=HEADER):
    with tempfile.TemporaryDirectory() as directory:
        path = pathlib.Path(directory)/"synthetic.csv"
        with path.open("w", newline="", encoding="utf-8-sig") as out:
            writer = csv.writer(out)
            writer.writerow(header)
            writer.writerows(rows)
        yield path


class DirectionTest(unittest.TestCase):
    def test_template_and_all_modes(self):
        self.assertEqual(TEMPLATE.read_text("utf-8-sig").splitlines(), [",".join(HEADER)])
        for mode in ("a", "b", "ab", "ba"):
            for side in ("left", "right"):
                for n in (3, 18):
                    with file(waveform(mode, count=n)) as f:
                        r = assess(f, side, mode, 10, .05)
                        self.assertTrue(r["observed_sequence"])
                        self.assertFalse(r["motor_release"])
                        self.assertEqual([v["pulses"] for v in r["trains"]], [n]*len(mode))
                        self.assertAlmostEqual(r["trains"][0]["delay_upper_us"], .25)
                        if len(mode) > 1:
                            self.assertGreater(r["reversal_low_min_ms"], 30)

    def test_corrupted_single_samples(self):
        # Flipping one of these bits inserts an impossible transient.
        for field in HEADER[1:]:
            rows = waveform()
            i = next(i for i, row in enumerate(rows) if row[7] == 1)
            rows[i][HEADER.index(field)] ^= 1
            with self.subTest(field=field), file(rows) as f, self.assertRaises(ValueError):
                assess(f, "left", "ab", 10, .05)
        for key in ("sleep", "echo", "a", "b", "in1", "in2", "pwm"):
            rows = waveform()
            for row in rows:
                row[HEADER.index(key)] = 0
            with file(rows) as f, self.assertRaises(ValueError):
                assess(f, "right", "ab", 10, .05)

    def test_short_windows_and_reversed_plug(self):
        for rows in (waveform("ba"), waveform("a"), waveform(first=4100),
                     waveform(second=33500), waveform(count=2), waveform()[:-1]):
            with file(rows) as f, self.assertRaises(ValueError):
                assess(f, "right", "ab", 10, .05)
        swapped = waveform()
        for row in swapped:
            row[-1], row[-2] = row[-2], row[-1]
        with file(swapped) as f, self.assertRaises(ValueError):
            assess(f, "right", "ab", 10, .05)

    def test_missing_pulse_glitch_timing_and_log_errors(self):
        for begin, finish, dt in ((6500, 6508, 22), (6500.1, 6500.1, 1.1),
                                  (6507.5, 6507.6, 11), (6500.1, 6500.1, -.1)):
            rows = waveform()
            for row in rows:
                if begin-1e-5 <= float(row[0])*1e6 <= finish+1e-5:
                    row[0] = f"{float(row[0])+dt/1e6:.9f}"
            with file(rows) as f, self.assertRaises(ValueError):
                assess(f, "left", "ab", 10, .05)
        with file(waveform()) as f:
            for rate, skew in ((float("nan"),0), (5,0), (0,0), (10,-.1), (10,.251)):
                with self.assertRaises(ValueError):
                    assess(f, "left", "ab", rate, skew)
        for value in ("", "inf", "1.2", "NaN", "1.45e-8"):
            rows = waveform()
            rows[1][0] = value
            with file(rows) as f, self.assertRaises(ValueError):
                assess(f, "left", "ab", 10, .05)
        with file(waveform(), HEADER[::-1]) as f, self.assertRaises(ValueError):
            assess(f, "left", "ab", 10, .05)
