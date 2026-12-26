"""Decode live or recorded J202 frames into CSV."""

import argparse
import binascii
import csv
from math import isfinite
from pathlib import Path
import struct
import sys
from time import monotonic


FRAME = struct.Struct("<BBIHHhHH")
DIAGNOSTICS_V1 = struct.Struct("<2sI33H")
DIAGNOSTICS_V2 = struct.Struct("<2sI34H")
CHANNEL_COLUMNS = ("window", "channel", "mean_counts", "carrier_peak_counts", "tone_permille", "rail_samples", "battery_mv")
OBSERVATION_COLUMNS = ("sequence", "detected", "bearing_deg", "quality", "sample_age_ms")


COHERENT_SESSION = int.from_bytes(b"WCH1", "little")


def observation_rows(packet, *, coherent=False):
    status, quality, session, sequence, age, bearing, distance, _ = FRAME.unpack(packet)
    valid_observation = (status == 0x10 and quality == bearing == 0) or (
        status == 0x11 and 1 <= quality <= 100 and -18000 <= bearing <= 18000
    )
    if valid_observation and session == (COHERENT_SESSION if coherent else 1) and distance == 0:
        return [(sequence, int(status == 0x11), bearing / 100, quality, age)]
    return []


def diagnostic_rows(packet):
    if packet[:2] == b"\xd2\xa6":
        _, window, *values, battery_mv, _ = DIAGNOSTICS_V2.unpack(packet)
    elif packet[:2] == b"\xd1\xa6":
        _, window, *values, _ = DIAGNOSTICS_V1.unpack(packet)
        battery_mv = None
    else:
        return []
    rows = []
    for channel in range(8):
        offset = channel * 4
        mean, peak, tone, rails = values[offset:offset + 4]
        if mean > 4095 or peak > 4095 or tone > 1000 or rails > 640:
            return []
        rows.append((window, f"D{channel + 1}", mean, peak, tone, rails, battery_mv or None))
    return rows


def indexed_frames(chunks, channels=False, *, coherent=False):
    """Yield the byte offset, checked packet, and decoded rows for each frame."""
    minimum_size, unpack = (DIAGNOSTICS_V1.size, diagnostic_rows) if channels else (FRAME.size, observation_rows)
    if coherent:
        if channels:
            raise ValueError("Coherent observations are not diagnostic frames")
        def unpack(packet):
            return observation_rows(packet, coherent=True)
    pending = bytearray()
    offset = 0
    for chunk in chunks:
        pending.extend(chunk)
        consumed = 0
        while len(pending) - consumed >= minimum_size:
            size = minimum_size
            if channels and pending[consumed:consumed + 2] == b"\xd2\xa6":
                size = DIAGNOSTICS_V2.size
                if len(pending) - consumed < size:
                    break
            packet = pending[consumed:consumed + size]
            rows = unpack(packet)
            if rows and int.from_bytes(packet[-2:], "little") == binascii.crc_hqx(packet[:-2], 0xFFFF):
                yield offset + consumed, bytes(packet), rows
                consumed += size
            else:
                consumed += 1
        del pending[:consumed]
        offset += consumed


def frames(chunks, channels=False, *, coherent=False):
    for _, _, rows in indexed_frames(chunks, channels, coherent=coherent):
        yield from rows


def record_bytes(chunks, output):
    for chunk in chunks:
        output.write(chunk)
        yield chunk


def serial_chunks(stream, seconds=None):
    end = None if seconds is None else monotonic() + seconds
    while end is None or monotonic() < end:
        if chunk := stream.read(64):
            yield chunk


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--input", type=Path, help="Raw UART capture")
    source.add_argument("--port", help="Serial port, for example COM7 (requires pyserial)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--coherent-150k", action="store_true", help="Accept only isolated WCH1 UART frames")
    mode.add_argument("--channels", action="store_true", help="Decode the eight-channel calibration image's UART format")
    parser.add_argument("--save-raw", type=Path, help="Also save exact UART bytes to a new file (live port only)")
    parser.add_argument("--seconds", type=float, help="Stop live capture after this many seconds")
    args = parser.parse_args()
    if args.save_raw and not args.port:
        parser.error("--save-raw requires a live port")
    if args.seconds is not None and (not args.port or not isfinite(args.seconds) or args.seconds <= 0):
        parser.error("--seconds requires a live port and a finite positive duration")

    if args.port:
        try:
            import serial
        except ImportError:
            parser.error("Live serial capture requires pyserial. Use --input for a saved byte stream.")
        stream = serial.Serial(args.port, 115200, timeout=0.05)
    else:
        stream = args.input.open("rb")

    writer = csv.writer(sys.stdout, lineterminator="\n")
    if args.channels:
        writer.writerow(CHANNEL_COLUMNS)
    else:
        writer.writerow(OBSERVATION_COLUMNS)
    try:
        with stream:
            chunks = serial_chunks(stream, args.seconds) if args.port else iter(lambda: stream.read(64), b"")
            if args.save_raw:
                with args.save_raw.open("xb") as output:
                    writer.writerows(frames(record_bytes(chunks, output), args.channels, coherent=args.coherent_150k))
            else:
                writer.writerows(frames(chunks, args.channels, coherent=args.coherent_150k))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
