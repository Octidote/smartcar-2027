"""Check the NRF1 fixed-channel artifacts and their SWD export layout."""
from pathlib import Path
import argparse
import json
from hashlib import sha256
import struct
from elftools.elf.elffile import ELFFile

from verify_body_images import describe
from check_nrf_capture import BENCH, QUEUE, HEAD, RX, TRACE, ROW, WINDOWS, check

ROOT = Path(__file__).resolve().parents[1]
TX = ROOT/"firmware/head/build/head-nrf24l01-ch42-direct-3v3.elf"
RX_ELF = ROOT/"firmware/body/build/rt1186-nrf24l01-rx-ch42.elf"
MANIFEST = TX.with_suffix(".json")
SOURCES = ["firmware/head/mcxa153_clock.h", "firmware/head/mcxa153_adc_setup.h",
           "tools/build_head_bench.py","tools/build_body_bench.py",
           "firmware/head/mcxa153_bench.c","firmware/body/rt1186_radio_bench.c","firmware/body/params.h",
           *(f"firmware/{name}.{ext}" for ext in ("c","h") for name in (
               "common/head_link","common/si24_bench_bus","common/si24_link","head/beacon",
               "head/head_battery","head/observation_link","head/mcxa153_capture","body/mission",
               "body/si24_observation"))]


def inspect():
    info = {"source_lf_sha256": {s:sha256((ROOT/s).read_bytes().replace(b"\r\n",b"\n")).hexdigest()
                                 for s in SOURCES}, "receiver":describe(RX_ELF.read_bytes())}
    for file in (TX,RX_ELF):
        head = file == TX
        with file.open("rb") as stream:
            elf = ELFFile(stream)
            check(elf["e_machine"] == "EM_ARM" and elf.little_endian and elf.elfclass == 32,"Wrong target")
            syms = {s.name:s for s in elf.get_section_by_name(".symtab").iter_symbols()}
            check(not any(k.startswith(("LPUART_Init","wheel_drive","body_mission_tick","drive_control",
                                        "coherent_packet","setup_uart")) for k in syms),"Unexpected output")
            check("si24_init" in syms and "si24_bench_open" in syms, "Radio unavailable")
            if head:
                layout = {"nrf_stats":HEAD.size,"bench_stats":BENCH.size,"queue_stats":QUEUE.size}
                check({"nrf_submitted","nrf_packet","si24_begin_send","si24_finish_send","pending"} <= syms.keys()
                      and "si24_poll" not in syms,"Wrong transmitter")
                content = bytearray()
                for seg in sorted(elf.iter_segments(),key=lambda s:s["p_paddr"]):
                    if seg["p_type"]!="PT_LOAD" or not seg["p_filesz"]:
                        continue
                    address = seg["p_paddr"]
                    check(len(content)<=address and address+seg["p_filesz"]<=65536,"Invalid load addresses")
                    content.extend(bytes(address-len(content)))
                    content.extend(seg.data())
                check(content == file.with_suffix(".bin").read_bytes(),"Unexpected binary")
                sp,reset=struct.unpack_from("<II",content)
                check(sp == 0x20006000 and reset == elf["e_entry"] == (syms["Reset_Handler"]["st_value"]|1),
                      "Invalid head vectors")
                target = info["transmitter"] = dict(sha256=sha256(file.read_bytes()).hexdigest(),
                       bin_sha256=sha256(content).hexdigest(),bytes=len(content))
            else:
                layout = {"radio_rx":RX.size,"nrf_trace":TRACE.size+WINDOWS*ROW.size}
                check({"si24_poll","si24_observation_step","nrf_record"} <= syms.keys() and
                      "si24_begin_send" not in syms,"Wrong receiver")
                target = info["receiver"]
            target["swd"] = {}
            for name,size in layout.items():
                addr=syms[name]["st_value"]
                check(0x20000000<=addr<=syms["__StackLimit"]["st_value"]-size and
                      syms[name]["st_size"]==size,"SWD layout "+name)
                target["swd"][name]=dict(address=hex(addr),bytes=size)
    return info


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--new-record",action="store_true",help="Create only when the manifest is absent")
    args=parser.parse_args()
    info=inspect()
    if args.new_record:
        with MANIFEST.open("x",encoding="utf8",newline="\n") as f:
            json.dump(info,f,indent=2)
            f.write("\n")
    check(info==json.loads(MANIFEST.read_bytes()),"NRF1 build, SWD layout or source mismatch")
    for name in ("transmitter","receiver"):
        print(name,info[name]["swd"])
