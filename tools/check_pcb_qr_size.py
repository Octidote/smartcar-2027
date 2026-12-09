"""Screen a manufacturing URL or an existing QR version against PCB space."""

import argparse
from decimal import Decimal, InvalidOperation
import json
from urllib.parse import urlsplit


# DENSO WAVE Model 2 byte-mode capacities, versions 1–6.
# A longer URL needs at least version 7, already too large for these boards
# at the default module pitch. Supply the version from the factory artwork.
BYTE_CAPACITY = {
    "L": (17, 32, 53, 78, 106, 134),
    "M": (14, 26, 42, 62, 84, 106),
    "Q": (11, 20, 32, 46, 60, 74),
    "H": (7, 14, 24, 34, 44, 58),
}


def positive_mm(raw):
    try:
        value = Decimal(raw)
    except InvalidOperation as error:
        raise argparse.ArgumentTypeError("Use a finite positive size in mm") from error
    if not value.is_finite() or value <= 0:
        raise argparse.ArgumentTypeError("Use a finite positive size in mm")
    return value


def url_version(url, correction):
    if not url.isascii() or any(ord(char) <= 32 or ord(char) == 127 for char in url):
        raise ValueError("Supply the exact ASCII URL as encoded, including any percent escapes")
    parsed = urlsplit(url)
    if parsed.scheme not in ("http", "https") or not parsed.hostname:
        raise ValueError("Supply an absolute HTTP or HTTPS URL")
    size = len(url)
    for version, capacity in enumerate(BYTE_CAPACITY[correction], 1):
        if size <= capacity:
            return version, size
    raise ValueError("The URL exceeds version 6 in a single byte segment. Use --version from the generated artwork")


def check_size(version, pitch, sides):
    modules = 17 + 4 * version
    total_modules = modules + 8
    needed = pitch * total_modules
    return {
        "version": version,
        "symbol_modules": modules,
        "modules_with_quiet_zone": total_modules,
        "screen_module_mm": str(pitch),
        "required_side_mm": str(needed),
        "positions": [
            {"side_mm": str(side), "actual_module_mm": str(round(side / total_modules, 4)),
             "margin_mm": str(side - needed), "fits": side >= needed}
            for side in sides
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--url", help="Exact ASCII manufacturing URL (calculated locally)")
    inputs.add_argument("--version", type=int, choices=range(1, 41), metavar="1..40",
                        help="Actual Model 2 QR version from the encoder or manufacturer")
    parser.add_argument("--correction", choices=BYTE_CAPACITY, default="M", help="Byte-mode correction level for URL sizing")
    parser.add_argument("--module-mm", type=positive_mm, default=Decimal("0.254"))
    parser.add_argument("--side-mm", type=positive_mm, nargs="+",
                        default=[Decimal("5"), Decimal("8"), Decimal("10")])
    args = parser.parse_args()
    try:
        version, size = url_version(args.url, args.correction) if args.url is not None else (args.version, None)
    except ValueError as error:
        parser.error(str(error))
    report = check_size(version, args.module_mm, args.side_mm)
    if size is not None:
        report.update(url_bytes=size, correction=args.correction, encoding="single byte segment")
    print(json.dumps(report, indent=2))
    return int(not any(position["fits"] for position in report["positions"]))


if __name__ == "__main__":
    raise SystemExit(main())
