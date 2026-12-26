"""Compare shipped WCH1 binary, loadable ARM segments, SWD layout and source fingerprints."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile

ROOT = Path(__file__).resolve().parents[1]
NAME = "head-coherent-150k-direct-3v3"
DEFAULT = ROOT / "firmware/head/build"
SOURCES = ["firmware/head/mcxa153_clock.h", "firmware/head/mcxa153_adc_setup.h",
           "tools/build_head_bench.py", "firmware/head/beacon_150k.c", "firmware/head/beacon.h",
           "firmware/common/head_link.c", "firmware/common/head_link.h",
           *(f"firmware/head/{name}.{ext}" for name in ("mcxa153_bench", "mcxa153_capture",
             "head_battery", "observation_link") for ext in ("c", "h") if (name, ext) != ("mcxa153_bench", "h"))]


def check(valid, message):
    if not valid:
        raise ValueError(message)


def inspect(directory):
    binary = (directory / (NAME+".bin")).read_bytes()
    elf = directory / (NAME+".elf")
    with elf.open("rb") as f:
        obj = ELFFile(f)
        check(obj["e_machine"] == "EM_ARM" and obj.little_endian and obj.elfclass == 32, "Wrong architecture")
        image = bytearray()
        for seg in sorted(obj.iter_segments(), key=lambda s: s["p_paddr"]):
            if seg["p_type"] != "PT_LOAD" or not seg["p_filesz"]:
                continue
            address = seg["p_paddr"]
            check(len(image) <= address and address+seg["p_filesz"] <= 65536, "Load segment outside flash")
            image.extend(bytes(address-len(image)))
            image.extend(seg.data())
        check(image == binary and b"WCH1" in binary, "Binary differs from WCH1 flash contents")
        table = {s.name: s for s in obj.get_section_by_name(".symtab").iter_symbols()}
        stack, reset = struct.unpack_from("<II", binary)
        check(stack == table["__StackTop"]["st_value"] == 0x20006000 and
              reset == obj["e_entry"] == (table["Reset_Handler"]["st_value"] | 1), "Unexpected vectors")
        check(not any(s.startswith("si24_") for s in table) and
              all(s in table for s in ("coherent_packet", "coherent_drain", "pending")), "Wrong bench mode")
        stats = {}
        for name, size in [("bench_stats", 44), ("queue_stats", 28), ("coherent_stats", 32)]:
            addr = table[name]["st_value"]
            check(table[name]["st_size"] == size and 0x20000000 <= addr <= table["__StackLimit"]["st_value"]-size,
                  name)
            stats[name] = dict(address=hex(addr), size=size)
    return dict(target="MCXA153VLH WCH1 J201 UART 150k", bytes=len(binary), swd=stats,
                bin_sha256=sha256(binary).hexdigest(), elf_sha256=sha256(elf.read_bytes()).hexdigest(),
                source_lf_sha256={s: sha256((ROOT/s).read_bytes().replace(b"\r\n", b"\n")).hexdigest()
                                  for s in SOURCES})


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--directory", type=Path, default=DEFAULT)
    p.add_argument("--new-record", action="store_true", help="Record a new build without replacing an existing record")
    args = p.parse_args()
    data = inspect(args.directory)
    path = args.directory/(NAME+".json")
    if args.new_record:
        with path.open("x", encoding="utf-8", newline="\n") as f:
            json.dump(data, f, indent=2)
            f.write("\n")
    check(json.loads(path.read_text(encoding="utf-8")) == data, "Build, SWD or source hashes changed")
    print(data["target"], data["bin_sha256"], data["swd"])
