"""Rebuild six archived FRDM fixtures, the NRF1 receiver, and four shadow images.

Only stage audited artifacts. Explicit --install copies them from the fresh staging
directory to the local build folders. The untested C motion builds stay out.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from elftools.elf.elffile import ELFFile

import build_nrf_shadow as shadow
import verify_body_images as body
import verify_nrf_images as nrf

ROOT = body.ROOT
JOBS = {
    "rt1186-bench.elf": [],
    "interior-arc/rt1186-bench.elf": ["--shadow-interior-arc"],
    "rt1186-imu-capture.elf": ["--imu-capture"],
    "wheel/rt1186-wheel-bench.elf": ["--powered-wheel"],
    "rt1186-radio-rx-ch42.elf": ["--radio-channel", "42"],
    "interior-arc10/rt1186-bench.elf": ["--shadow-interior-arc", "--shadow-arc-percent", "10"],
}


def source_hashes():
    base = ROOT / "firmware/body"
    names = [f"firmware/common/{name}.{ext}" for name in ("head_link", "si24_bench_bus", "si24_link")
             for ext in ("c", "h")]
    names += [p.relative_to(ROOT).as_posix() for p in base.glob("*.[ch]") if "nrf_shadow" not in p.name]
    names.append("tools/build_body_bench.py")
    return {s: sha256((ROOT/s).read_bytes()).hexdigest() for s in sorted(names)}


def check_stack(path):
    with path.open("rb") as f:
        symbols = {s.name: s["st_value"] for s in ELFFile(f).get_section_by_name(".symtab").iter_symbols()}
        if (symbols["__StackTop"] - symbols["__StackLimit"] < 8192
                or symbols["__StackStart"] > symbols["__StackLimit"]
                or "rt1186_bench_interlock_ready" in symbols):
            raise ValueError(f"Unexpected stack or bench mode: {path.name}")


def rebuild(deps, output):
    table = shadow.SDK
    args = [sys.executable, str(ROOT/"tools/build_body_bench.py"), "--toolchain-bin", str(deps/"arm/bin")]
    versions = {}
    for flag, part in (("core","core"), ("device","chip"), ("examples","boards"),
                       ("components","component"), ("cmsis","cmsis")):
        args.extend(("--"+flag, str(deps/"sdk"/table[part])))
        name, version = table[part].rsplit("-", 1)
        versions[name] = version
    compiler = subprocess.check_output([deps/"arm/bin/arm-none-eabi-gcc", "--version"], text=True).splitlines()[0]
    before = source_hashes()
    images = {}
    artifacts = []
    for name, options in {**JOBS, nrf.RX_ELF.name: ["--radio-channel", "42", "--nrf24l01"]}.items():
        file = output/body.BUILD/name
        subprocess.run([*args, "--out", str(file.parent), *options], cwd=ROOT, check=True)
        check_stack(file)
        if name in JOBS:
            images[body.BUILD+name] = dict(options=options, **body.describe(file.read_bytes()))
        artifacts.append(file)

    for sweep, directory, names, manifest in (
            (False, shadow.OUT, shadow.IMAGES, "nrf-shadow.json"),
            (True, shadow.RF_OUT, shadow.RF_IMAGES, "srf-shadow.json")):
        out = output/directory.relative_to(ROOT)
        subprocess.run([sys.executable, str(ROOT/"tools/build_nrf_shadow.py"), "--deps", str(deps),
                        "--out", str(out), *(["--sweep"] if sweep else [])], cwd=ROOT, check=True)
        artifacts.append(out/manifest)
        for name in names:
            elf = out/(name+".elf")
            check_stack(elf)
            artifacts.append(elf)
    if before != source_hashes():
        raise ValueError("Source changed during rebuild")
    record = dict(compiler=compiler, sdk=versions, sources=before, images=images)
    if body.compare_images((output/body.ARC).read_bytes(), (output/body.REDUCED).read_bytes()) <= 0:
        raise ValueError("Unexpected steering comparison")
    original = nrf.RX_ELF
    try:
        nrf.RX_ELF = output/body.BUILD/original.name
        radios = nrf.inspect()
    finally:
        nrf.RX_ELF = original
    existing = json.loads(nrf.MANIFEST.read_bytes())
    if (radios["transmitter"] != existing["transmitter"] or
            radios["receiver"]["swd"] != existing["receiver"]["swd"]):
        raise ValueError("Radio head or memory map changed, review before using old decoder")
    for dest, content in ((output/body.MANIFEST, record), (output/nrf.MANIFEST.relative_to(ROOT), radios)):
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(json.dumps(content, indent=2)+"\n", "utf8", newline="\n")
        artifacts.append(dest)
    return artifacts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--deps", type=Path, default=shadow.BASE)
    parser.add_argument("--install", action="store_true", help="Replace local generated artifacts after verification")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp)
        files = rebuild(args.deps.absolute(), base)
        if args.install:
            for staged in files:
                dest = ROOT / staged.relative_to(base)
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(staged, dest)
            print(body.verify())
            if nrf.inspect() != json.loads(nrf.MANIFEST.read_bytes()):
                raise ValueError("NRF1 install verification")
        print(f"Validated {len(files)} images and manifests. Installed: {args.install}")


if __name__ == "__main__":
    main()
