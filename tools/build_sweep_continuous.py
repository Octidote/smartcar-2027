"""Isolated SWC1 continuous receiver bench for MCXA153VLH, direct J201 power."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import struct
import subprocess
import sys

from build_head_bench import DEVICE, DRIVERS, ROOT, TARGET
from check_sweep_capture import check, coefficients

DEFAULT = ROOT/"firmware/head/build/continuous"
CLK_OUT = ROOT/"firmware/head/build/clock-probe"
CLK_STEM = "head-clk1-j202-7-direct-3v3"
FIT_STEM = "head-swf1-measured-direct-3v3"
RF_OUT = ROOT/"firmware/head/build/sweep-radio"
RF_STEM = "head-srf1-ch42-direct-3v3"
STEM = "head-swc1-direct-3v3"
BASE = ROOT/"tmp/rt1186-rebuild-deps"
SDK = "legacy-mcux-sdk-8a289764d763ad06e0c3a05c885644ed98b970af"
CMSIS = "CMSIS_5-5.9.0"
SOURCES = ["tools/build_head_bench.py", "tools/build_sweep_continuous.py", *[
    "firmware/head/"+name for name in ("sweep_continuous.c","mcxa153_clock.h","mcxa153_adc_setup.h",
                                       "sweep_weights.h","beacon.h","beacon_150k.c")]]


RF_SOURCES=["firmware/head/sweep_radio.h","firmware/common/sweep_session.h"]+[
    "firmware/"+name+ext for name in ["head/observation_link","common/head_link","common/si24_link",
                                      "common/si24_bench_bus"] for ext in (".c",".h")]


FIT_SOURCES=["tools/fit_sweep_board.py","tools/check_clk_probe.py","tools/check_swc_capture.py",
             "tools/check_sweep_capture.py","test/sweep_oracle.c","test/sweep_clock.c","test/stagger_150k.h"]


def hashes(radio=False, *, fitted=False):
    files = SOURCES + (RF_SOURCES if radio else []) + (FIT_SOURCES if fitted else [])
    return {p: sha256((ROOT/p).read_bytes().replace(b"\r\n",b"\n")).hexdigest() for p in files}


def select_stem(radio, probe, profile):
    check(sum((bool(radio),bool(probe),profile is not None))<=1, "Do not combine test images")
    if profile is not None:
        return FIT_STEM
    return CLK_STEM if probe else RF_STEM if radio else STEM


def inspect(directory=DEFAULT, radio=False, *, probe=False, profile=None):
    stem=select_stem(radio,probe,profile)
    from elftools.elf.elffile import ELFFile
    binary = (directory/(stem+".bin")).read_bytes()
    file = directory/(stem+".elf")
    with file.open("rb") as stream:
        obj=ELFFile(stream)
        check(obj.elfclass == 32 and obj.little_endian and obj["e_machine"]=="EM_ARM","Architecture")
        image=bytearray()
        for segment in sorted(obj.iter_segments(),key=lambda s:s["p_paddr"]):
            if segment["p_type"]!="PT_LOAD" or not segment["p_filesz"]:
                continue
            a=segment["p_paddr"]
            check(len(image)<=a and a+segment["p_filesz"]<=65536,"Flash layout")
            image.extend(bytes(a-len(image)))
            image.extend(segment.data())
        check(binary==image,"Binary mismatch")
        table={s.name:s for s in obj.get_section_by_name(".symtab").iter_symbols()}
        def address(k):
            return table[k]["st_value"]
        stack,reset=struct.unpack_from("<II",image)
        check(stack==address("__StackTop")==0x20006000 and reset==(address("Reset_Handler")|1),"Vector")
        check(struct.unpack_from("<I",image,4*(16+2))[0]==(address("DMA_CH0_IRQHandler")|1),"DMA vector")
        banned=("LPUART_Init","wheel_","body_mission_","head_battery_","sweep_dump","si24_poll")
        check(("clock_probe_route" in table)==probe,"Unintended probe pin function")
        if radio:
            check(all(name in table for name in ["sweep_tx","sweep_tx_offer","sweep_tx_commit","sweep_tx_drain",
                  "sweep_tx_service","si24_bench_open","si24_begin_send","si24_finish_send","observation_encode",
                  "head_frame_encode"]),"Incomplete SRF1")
        else:
            banned+=("si24_","observation_encode","head_frame_encode","sweep_tx","sweep_radio")
        check(not any(s.startswith(banned) for s in table),"Unexpected output or snapshot")
        check(all("stream_"+name in table for name in ("arm","begin","poll","finish")),"Missing symbol")
        limit,heap=address("__StackLimit"),address("__HeapLimit")
        check(stack-limit>=3072 and limit>=heap,"Stack/heap overlap")
        check(("sweep_rotation" in table)==(profile is not None),"Wrong clock profile")
        if profile is not None:
            weights,rotation=profile["weights"],profile["rotation"]
            pos=address("sweep_rotation")
            check(image[pos:pos+len(rotation)]==rotation and table["sweep_rotation"]["st_size"]==len(rotation),
                  "Wrong Q16 table")
            check((directory/"sweep_measured.h").read_text("ascii")==profile["header"],"Wrong profile source")
        else:
            weights=coefficients()
        matrix=list(struct.iter_unpack("<8h",weights))
        # This variant multiplies unsigned 12-bit values and cancels DC by column.
        check(all(sum(col)==0 and sum(map(abs,col))*4095+1200 < 2**31
                  for col in zip(*matrix,strict=True)),"Unsafe continuous projection")
        a=address("sweep_weights")
        check(image[a:a+len(weights)]==weights and table["sweep_weights"]["st_size"]==len(weights),"Weights")
        spans={}
        buffers=[("raw",4800),("stamps",600),("periods",300),("pending",8124),("stream_stop",4),("stream_dump",5096)]
        if radio:
            buffers.append(("sweep_tx",64))
        for name,size in buffers:
            base=address(name)
            check(base%4==0 and table[name]["st_size"]==size and 0x20000000<=base<=heap-size,name)
            check(all(base+size<=lo or base>=hi for lo,hi in spans.values()),"Aliased buffers")
            spans[name]=(base,base+size)
        base,end=spans["stream_dump"]
    title="MCXA153VLH SRF1 ch42 direct 3V3 J201" if radio else "MCXA153VLH SWC1 direct 3V3 J201 SWD only"
    if profile is not None:
        title="MCXA153VLH SWF1 measured clock direct 3V3 J201 SWD only"
    if probe:
        title="MCXA153VLH CLK1 direct 3V3 J201 CT0_MAT1 to J202-7, probe only"
    result={"target":title,"sdk":SDK,"cmsis":CMSIS,
            "flash_bytes":len(binary),"stack_bytes":stack-limit,"unused_before_stack":limit-heap,
            "image_sha256":sha256(binary).hexdigest(),"elf_sha256":sha256(file.read_bytes()).hexdigest(),
            "swd":{"address":hex(base),"end_exclusive":hex(end),"bytes":end-base,
                   "manual_stop":hex(spans["stream_stop"][0])},"sources_lf":hashes(radio,fitted=profile is not None)}
    if profile is not None:
        result["calibration"]=profile["metadata"]
    if radio:
        result["swd"].update(tx_address=hex(spans["sweep_tx"][0]),tx_bytes=64)
    return result


def build(deps, out, radio=False, *, probe=False, profile=None):
    stem=select_stem(radio,probe,profile)
    root=deps/"arm/bin"
    sdk=deps/"sdk"/SDK
    device=sdk/DEVICE
    gcc_base=deps/"arm"
    def relative(path):
        return os.path.relpath(path,ROOT) if isinstance(path,Path) and path.drive==ROOT.drive else str(path)
    def run(tool,*args,output=False):
        cmd=[root/("arm-none-eabi-"+tool),*map(relative,args)]
        return subprocess.run(cmd,cwd=ROOT,check=True,stdout=subprocess.PIPE if output else None,text=True).stdout
    version=run("gcc","-dumpfullversion",output=True).strip()
    multi=run("gcc",*TARGET,"-print-multi-directory",output=True).strip()
    sources=[ROOT/"firmware/head/sweep_continuous.c",device/"gcc/startup_MCXA153.S",device/"system_MCXA153.c",
             *(device/"drivers"/k for k in ("fsl_clock.c","fsl_edma_soc.c","fsl_reset.c")),
             *(sdk/"drivers"/k/v for k,v in DRIVERS.items() if k!="lpuart")]
    flags=[*TARGET,"-O2","-fstack-usage","-fdata-sections","-ffunction-sections","-DNDEBUG",
           "-DCPU_MCXA153VLH","-D__START=main","-D__STARTUP_CLEAR_BSS","-DHEAD_SWEEP_CONTINUITY",
           "-DHEAD_BENCH_DIRECT_3V3","-DHEAD_BENCH_150K","-DTEST_STREAM_COHERENT","-DHEAD_BENCH_QUEUED"]
    if probe:
        flags.append("-DSWEEP_CLOCK_PROBE")
    if radio:
        sources.extend(ROOT/p for p in RF_SOURCES if p.endswith(".c"))
        flags.extend(("-DSWEEP_RADIO_FIXTURE","-DSI24_BENCH_CHANNEL=42","-DRADIO_NRF24L01",
                      "-I",ROOT/"firmware/common"))
    for p in (device,device/"drivers",deps/"sdk"/CMSIS/"CMSIS/Core/Include",*(sdk/"drivers"/k for k in (*DRIVERS,"port"))):
        flags.extend(("-isystem",p))
    out.mkdir(parents=True,exist_ok=True)
    if profile is not None:
        with (out/"sweep_measured.h").open("x",encoding="ascii",newline="\n") as f:
            f.write(profile["header"])
        flags.extend(("-DSWEEP_MEASURED_CLOCK","-I",out))
    obj=out/"objects"
    obj.mkdir(exist_ok=True)
    before=hashes(radio,fitted=profile is not None)
    objects=[]
    for i,path in enumerate(sources):
        dest=obj/(path.name+".o")
        extra=["-std=c11","-Wall","-Wextra","-Werror","-Wframe-larger-than=768","-Wconversion","-Wshadow"] if i==0 or path.is_relative_to(ROOT/"firmware") else []
        run("gcc",*flags,*extra,"-c",path,"-o",dest)
        objects.append(dest)
    elf=out/(stem+".elf")
    run("gcc",*TARGET,"-L",gcc_base/"arm-none-eabi/lib"/multi,
        "-L",gcc_base/"lib/gcc/arm-none-eabi"/version/multi,
        "-nostartfiles","--specs=nano.specs","--specs=nosys.specs","-Wl,--gc-sections",
        "-Wl,--defsym=__heap_size__=0","-Wl,--defsym=__stack_size__=0xc00",
        "-Xlinker","-Map","-Xlinker",out/(stem+".map"),"-T",device/"gcc/MCXA153_flash.ld",
        *objects,"-lm","-o",elf)
    run("objcopy","--strip-debug",elf)
    run("objcopy","-O","binary",elf,out/(stem+".bin"))
    run("size",elf)
    result=inspect(out, radio, probe=probe, profile=profile)
    check(before==result["sources_lf"],"Source changed during build")
    (out/(stem+".json")).write_text(json.dumps(result,indent=2)+"\n","utf8",newline="\n")
    print("GNU",version)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--verify",action="store_true")
    ap.add_argument("--deps",type=Path,default=BASE)
    ap.add_argument("--out",type=Path)
    fixture=ap.add_mutually_exclusive_group()
    fixture.add_argument("--radio",action="store_true",help="Separate SRF1 matched bench only")
    fixture.add_argument("--probe",action="store_true",help="CLK1 probe only. Disconnect UART and radio")
    args=ap.parse_args()
    stem=CLK_STEM if args.probe else RF_STEM if args.radio else STEM
    out=args.out or (CLK_OUT if args.probe else RF_OUT if args.radio else DEFAULT)
    try:
        if not args.verify:
            build(args.deps.absolute(),out.absolute(),args.radio,probe=args.probe)
        result=inspect(out,args.radio,probe=args.probe)
        check(result==json.loads((out/(stem+".json")).read_bytes()), "Head image mismatch")
        print(json.dumps({k:v for k,v in result.items() if k!="sources_lf"},indent=2))
    except (ValueError,OSError,KeyError,subprocess.CalledProcessError) as exc:
        sys.exit(str(exc))


if __name__=="__main__":
    main()
