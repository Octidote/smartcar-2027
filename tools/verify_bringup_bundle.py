"""Check the team bring-up ZIP or its extracted files against its SHA-256 list."""

import argparse
from hashlib import file_digest
import json
from pathlib import Path, PurePosixPath
import re
from zipfile import BadZipFile, ZipFile


MANIFEST = "文件校验.json"


def load_manifest(data):
    records = json.loads(data)["files"]
    if not isinstance(records, dict) or not records or MANIFEST in records:
        raise ValueError("Expected a nonempty file checksum list")
    for name, digest in records.items():
        path = PurePosixPath(name)
        if (not name or path.is_absolute() or path.as_posix() != name or
                ".." in path.parts or any(c in name for c in "\\:") or
                not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest)):
            raise ValueError(f"Invalid checksum entry: {name}")
    return records


def verify_archive(archive):
    names = [entry.filename for entry in archive.infolist() if not entry.is_dir()]
    if len(names) != len(set(names)) or len(names) != len({name.casefold() for name in names}):
        raise ValueError("Archive has duplicate paths on Windows")
    expected = load_manifest(archive.read(MANIFEST))
    extras = sorted(set(names) - expected.keys() - {MANIFEST})
    return verify_payloads(expected, set(names), archive.open, extras)


def verify_directory(root):
    expected = load_manifest((root / MANIFEST).read_bytes())
    present = {name for name in expected if (root / name).is_file()}
    # Local measurement output can live in the extracted directory.
    return verify_payloads(expected, present, lambda name: (root / name).open("rb"), [])


def verify_payloads(expected, present, open_file, extras):
    missing = sorted(expected.keys() - present)
    changed = []
    for name, checksum in expected.items():
        if name in present:
            try:
                with open_file(name) as stream:
                    actual = file_digest(stream, "sha256").hexdigest()
            except BadZipFile:
                actual = None
            if actual != checksum:
                changed.append(name)
    return {"expected_files": len(expected), "matching_files": len(expected) - len(missing) - len(changed),
            "missing": missing, "changed": sorted(changed), "unlisted_archive_files": extras}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="Bring-up ZIP or extracted folder containing the checksum list")
    args = parser.parse_args()
    try:
        if args.path.is_dir():
            report = verify_directory(args.path)
        else:
            with ZipFile(args.path) as archive:
                report = verify_archive(archive)
    except (BadZipFile, KeyError, OSError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return int(bool(report["missing"] or report["changed"] or report["unlisted_archive_files"]))


if __name__ == "__main__":
    raise SystemExit(main())
