"""Verify a SWP1 image's linked data, stack reservation, table, SWD record and source files."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile
from check_sweep_capture import ROOT, SIZE, coefficients, check, OK, FAILED

NAME = "head-sweep-snapshot-direct-3v3"
DEFAULT = ROOT/"firmware/head/build"
SOURCES = ["tools/build_head_bench.py", *(f"firmware/head/{name}" for name in (
    "beacon.h","beacon_150k.c","mcxa153_clock.h","mcxa153_adc_setup.h",
    "sweep_snapshot.c","sweep_weights.h"))]


def inspect(directory):
    binary = (directory/(NAME+".bin")).read_bytes()
    elf = directory/(NAME+".elf")
    with elf.open("rb") as f:
        obj = ELFFile(f)
        check(obj["e_machine"]=="EM_ARM" and obj.little_endian and obj.elfclass==32,"Architecture")
        image = bytearray()
        for s in sorted(obj.iter_segments(),key=lambda s:s["p_paddr"]):
            if s["p_type"]!="PT_LOAD" or not s["p_filesz"]:
                continue
            address=s["p_paddr"]
            check(len(image)<=address and address+s["p_filesz"]<=65536,"Flash range")
            image.extend(bytes(address-len(image)))
            image.extend(s.data())
        check(image==binary,"Flash mismatch")
        table = {s.name:s for s in obj.get_section_by_name(".symtab").iter_symbols()}
        def address_of(k):
            return table[k]["st_value"]
        stack,reset = struct.unpack_from("<II",binary)
        check(stack==address_of("__StackTop")==0x20006000 and
              reset==obj["e_entry"]==address_of("Reset_Handler")|1,"Vectors")
        check(not any(k.startswith(("si24_","LPUART_Init","observation_encode","head_frame_encode",
                                   "wheel_","body_mission_","head_battery_")) for k in table),"Output enabled")
        check(all(("sweep_"+k) in table for k in ("arm","capture","finish","validate","decode")),"Bench")
        top=address_of("__StackLimit")
        heap=address_of("__HeapLimit")
        check(top>=heap and stack-top>=2048,"Stack reservation")
        check(all(struct.pack("<I",value) in image for value in (OK,FAILED)),"Missing commit markers")
        base=address_of("sweep_weights")
        weights=coefficients()
        check(table["sweep_weights"]["st_size"]==len(weights) and
              binary[base:base+len(weights)]==weights,"Projection weights")
        spans=[]
        for name,length in (("sweep_dump",SIZE),("periods",300),("stop_word",4)):
            a=address_of(name)
            check(a%4==0 and 0x20000000<=a<=heap-length and table[name]["st_size"]==length,name)
            check(all(a+length<=start or a>=end for start,end in spans),"Buffers overlap")
            spans.append((a,a+length))
        raw,end=spans[0]
    return dict(target="MCXA153VLH SWP1 direct 3V3 J201 SWD only",bytes=len(binary),
                swd=dict(address=hex(raw),end_exclusive=hex(end),size=SIZE),
                stack_bytes=stack-top,unused_before_stack=top-heap,
                bin_sha256=sha256(binary).hexdigest(),elf_sha256=sha256(elf.read_bytes()).hexdigest(),
                source_lf_sha256={p:sha256((ROOT/p).read_bytes().replace(b"\r\n",b"\n")).hexdigest()
                                  for p in SOURCES})


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--directory",type=Path,default=DEFAULT)
    p.add_argument("--new-record",action="store_true")
    args=p.parse_args()
    record=inspect(args.directory)
    path=args.directory/(NAME+".json")
    if args.new_record:
        with path.open("x",encoding="utf8",newline="\n") as f:
            f.write(json.dumps(record,indent=2)+"\n")
    check(json.loads(path.read_bytes())==record,"SWP1 build or source changed")
    print("SWP1 verified",record["swd"],record["bin_sha256"])
