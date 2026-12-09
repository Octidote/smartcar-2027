"""Encode a manufacturing URL for the four-board EasyEDA silk-mark script."""

import argparse
from decimal import Decimal
import json
from pathlib import Path

from check_pcb_qr_size import check_size, url_version


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", choices=("PCB1", "PCB2", "PCB3", "PCB4"), required=True)
    parser.add_argument("--url", required=True, help="Exact manufacturing URL")
    parser.add_argument("--output", type=Path, required=True, help="New file for the EasyEDA command arguments")
    args = parser.parse_args()
    try:
        version, _ = url_version(args.url, "M")
        size = check_size(version, Decimal("0.254"), [Decimal("10")])
        if not size["positions"][0]["fits"]:
            parser.error(f"QR version {version} requires {size['required_side_mm']} mm including quiet zone")
    except ValueError as error:
        parser.error(str(error))
    try:
        import segno
    except ImportError:
        parser.error("Install Segno into the Python environment used to run this script")
    qr = segno.make(args.url, version=version, error="m", mode="byte", micro=False, boost_error=False)
    rows = ["".join(map(str, row)) for row in qr.matrix_iter(border=4)]
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump({"board": args.board, "rows": rows}, stream, separators=(",", ":"))
        stream.write("\n")


if __name__ == "__main__":
    main()
