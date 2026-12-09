"""Generate or play the mode-3 UART head-link fault sequence."""

import argparse
from binascii import crc_hqx
import csv
from pathlib import Path
import struct
from time import monotonic, sleep


def frame(sequence, *, session=1, age_ms=4):
    data = struct.pack("<BBIHHhH", 0x11, 83, session, sequence, age_ms, 0, 0)
    return data + struct.pack("<H", crc_hqx(data, 0xffff))


def timeline(queued=False):
    events = [(t, "valid", frame(t // 20 + 1)) for t in range(0, 221, 20)]
    if queued:
        events.append((340, "queued_burst", b"".join(frame(seq) for seq in (13, 14, 15))))
        events.extend((t, "recovery", frame(16 + (t - 460) // 20)) for t in range(460, 761, 20))
        return events
    damaged = bytearray(frame(13))
    damaged[-1] ^= 0x80
    events.extend([
        (240, "bad_crc", bytes(damaged)),
        (260, "duplicate", frame(12)),
        (280, "wrong_session", frame(13, session=2)),
        (300, "expired_sample", frame(13, age_ms=100)),
    ])
    events.extend((t, "recovery", frame(13 + (t - 460) // 20)) for t in range(460, 761, 20))
    return events


def play(port, events):
    try:
        import serial
    except ImportError as error:
        raise ValueError("Install pyserial to play through a bench UART") from error
    try:
        with serial.Serial(port, baudrate=115200, bytesize=8, parity="N", stopbits=1, write_timeout=0.1) as uart:
            start = monotonic()
            for t, label, payload in events:
                target = start + t / 1000
                delay = target - monotonic()
                if delay > 0:
                    sleep(delay)
                if monotonic() - target > 0.010:
                    raise ValueError(f"Host fell behind the trial at {label} ({t} ms)")
                if uart.write(payload) != len(payload):
                    raise ValueError(f"Incomplete UART write at {label} ({t} ms)")
                yield t, label, payload.hex(), round((monotonic() - start) * 1000, 3)
    except serial.SerialException as error:
        raise ValueError(f"Bench UART: {error}") from error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New CSV with intended inputs and host write times")
    parser.add_argument("--port", help="3.3 V test UART port; omit to write a plan without accessing hardware")
    parser.add_argument("--queued", action="store_true", help="Replay queued frames after the receive timeout")
    args = parser.parse_args()
    events = timeline(args.queued)
    try:
        with args.output.open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("planned_ms", "event", "frame_hex", "host_write_return_ms"))
            if args.port:
                writer.writerows(play(args.port, events))
            else:
                writer.writerows((t, label, payload.hex(), "") for t, label, payload in events)
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
