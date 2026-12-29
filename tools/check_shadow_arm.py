"""Replay linked ARM NRF1 -> NSH1 images. Only synthetic stimuli, no RF or physical timing claims."""
import json
from pathlib import Path
import struct
import sys
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M33, UC_ARM_REG_R0, UC_ARM_REG_R1,
                               UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_LR, UC_ARM_REG_SP, UC_ARM_REG_PC)
from build_nrf_shadow import hashes, IMAGES, OUT, ROOT, SDK, RF_OUT, RF_IMAGES
from check_head_queue_arm import Bench, chunks, record, require, SYSTICK, STOP
from check_nrf_arm import Radio, HEAD
import check_nrf_shadow as decoder
import check_shadow_watch as watch
from check_shadow_watch import watch_size
from nrf_shadow_host import simulate_watch
from verify_body_images import regions, describe
from verify_nrf_images import inspect as inspect_old, MANIFEST as OLD_MANIFEST
sys.path.insert(0, str(ROOT/"test"))
from test_nrf_shadow import build, burst, tx, START, packet, FRAME, IDLE, GAP, FAULT


STACK_PAINT = 0xa5


def verify(sweep=False):
    path = RF_OUT/"srf-shadow.json" if sweep else OUT/"nrf-shadow.json"
    images = RF_IMAGES if sweep else IMAGES
    data = json.loads(path.read_bytes())
    require(data["sources_lf"] == hashes(sweep) and data["motor_outputs"] is False and
            data["sdk"] == SDK and data["channel"] == 42 and data["session"] == ("SRF1" if sweep else "NRF1"), "Wrong build or sources")
    summary = {}
    for i, name in enumerate(images):
        path = (RF_OUT if sweep else OUT)/(name+".elf")
        info = data["images"][path.name]
        require(info["physical_inputs"] == bool(i) and info == {"gcc":info["gcc"],
                "physical_inputs":bool(i), **describe(path.read_bytes())}, "ELF mismatch")
        with path.open("rb") as stream:
            elf = ELFFile(stream)
            syms = {s.name:s for s in elf.get_section_by_name(".symtab").iter_symbols()}
            require(all(not s.startswith(("PWM_", "rt1186_wheel_bench_", "si24_send","si24_begin_send",
                       "si24_finish_send","rt1186_bench","rt1186_head_bench")) for s in syms), "Unexpected hardware output")
            for s in ("imu_configure","imu_read_sample","rt1186_encoders_sample","shadow_input"):
                require((s in syms) == bool(i), s)
            require(syms["__StackTop"]["st_value"] - syms["__StackLimit"]["st_value"] >= 8192,
                    "Insufficient stack reservation")
            row = summary[name] = {}
            for key, size in (("shadow_report",decoder.SIZE),("shadow_frames",4016 if sweep else decoder.FRAMES_SIZE),("shadow_stop",4),
                              ("shadow_watch",watch_size(sweep))):
                address = syms[key]["st_value"]
                require(0x20000000 <= address <= syms["__StackLimit"]["st_value"]-size
                        and syms[key]["st_size"] == size, key)
                row[key] = [hex(address), size]
    return summary


class Receiver(Bench):
    high_water = [0, 0]

    def __init__(self, physical, *, sweep=False):
        self.physical = physical
        self.frame_size = 4016 if sweep else decoder.FRAMES_SIZE
        path = RF_OUT/(RF_IMAGES[int(physical)]+".elf") if sweep else OUT/(IMAGES[int(physical)]+".elf")
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M33)
        for address,size in ((0xf000,4096),(0xffe0000,0x20000),(0x20000000,0x20000)):
            self.cpu.mem_map(address,size)
        for address,(_,_,_,data) in regions(path.read_bytes()).items():
            self.cpu.mem_write(address,data)
        with path.open("rb") as stream:
            elf = ELFFile(stream)
            self.sym = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        self.top, self.limit = self.sym["__StackTop"], self.sym["__StackLimit"]
        self.sp = self.top - 256  # Leave space for main and the ABI argument area.
        self.cpu.mem_write(self.limit - 128, bytes([STACK_PAINT]) * (self.top - self.limit + 128))
        self.off_limit_writes = []
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, lambda _,t,a,s,v,u: self.off_limit_writes.append(a),
                          begin=self.limit-8192, end=self.limit-1)
        self.link = self.sym["radio"]
        self.io = Radio(self,True)
        require(self.io.now == START,"clock setup")
        self.call("shadow_begin",START)
        self.watch_bytes = watch_size(sweep)
        self.sample = self.limit - 8192 - 256
        require(self.sym["__bss_end__"] <= self.sample and self.sample >= 0x20000000, "No emulator scratch area")
        self.counters = self.sample+64
        self.writes = []
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, lambda _,t,a,s,v,u: self.writes.append(a),
                          begin=0x40000000, end=0x5fffffff)

    def call(self, name, *args):
        for reg,val in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3),args):
            self.cpu.reg_write(reg,val)
        self.cpu.reg_write(UC_ARM_REG_LR, STOP|1)
        self.cpu.reg_write(UC_ARM_REG_SP,self.sp)
        self.cpu.emu_start(self.sym[name]|1,STOP,count=500000)
        require(self.cpu.reg_read(UC_ARM_REG_PC) == STOP and self.cpu.reg_read(UC_ARM_REG_SP) == self.sp, name)
        return self.cpu.reg_read(UC_ARM_REG_R0)

    def step(self, frame=None, *, jump=1, fail=False, stop=False, stale=False, invalid=False, saturated=False):
        self.io.advance(jump)
        at=self.io.now
        if self.physical and not stale:
            self.cpu.mem_write(self.sample,struct.pack("<6fB3xI",0,0,9.80665,0,0,0,int(saturated),at))
            self.call("shadow_input",self.sample)
        if stop:
            self.word(self.sym["shadow_stop"],1)
        if frame:
            self.io.queue.append(frame)
        if fail:
            self.io.fail=True
        self.call("shadow_poll",self.link,at)
        if self.physical:
            self.cpu.mem_write(self.counters,struct.pack("<IIIB3x",at,0,0,int(not invalid)))
        self.call("shadow_clock",at,self.counters if self.physical else 0)

    def read_watch(self):
        return bytes(self.cpu.mem_read(self.sym["shadow_watch"], self.watch_bytes))

    def read(self):
        require(not self.writes, "Unexpected peripheral in observed navigation path")
        require(not self.off_limit_writes, "Write below the reserved CM33 stack")
        paint = bytes(self.cpu.mem_read(self.limit,self.top-self.limit))
        used = len(paint.lstrip(bytes([STACK_PAINT])))
        require(used+1024 <= len(paint), "No margin for nested interrupt and setup")
        self.high_water[int(self.physical)] = max(self.high_water[int(self.physical)], used)
        return tuple(bytes(self.cpu.mem_read(self.sym[s],size)) for s,size in
                     (("shadow_report",decoder.SIZE),("shadow_frames",self.frame_size)))


def compare(physical, exe, packets, duration, options=None, strict=None):
    rx=Receiver(physical)
    overrides={}
    options=options or {}
    for t in range(1,duration+1):
        f=packets.get(t)
        kwargs=options.get(t,{})
        if kwargs.get("skip"):
            continue
        if kwargs.get("backlog"):
            rx.io.queue.append(f)
            kwargs={}
            overrides[t]=(GAP,0,0,0)
        if kwargs:
            overrides[t]=(FAULT if kwargs.get("fail") else FRAME if f else IDLE, int(kwargs.get("stop",False)),
                          int(kwargs.get("invalid",False)),2 if kwargs.get("saturated") else int(kwargs.get("stale",False)))
        rx.step(f,**kwargs)
    current=rx.read()
    *original, extra = simulate_watch(exe, packets, until=duration, overrides=overrides,
                                      skip=[k for k,v in options.items() if v.get("skip")])
    seen = rx.read_watch()
    a, left = watch.unpack(seen, False)
    b, right = watch.unpack(extra, False)
    require({k:v for k,v in a.items() if k != "tick_check"} ==
            {k:v for k,v in b.items() if k != "tick_check"}, "BFO1 header")
    for i, (ac, ref) in enumerate(zip(left, right, strict=True)):
        for k, v in ac.items():
            require(v == ref[k] if isinstance(v,int) else abs(v-ref[k]) < 2e-6, ("BFO1 ARM vs host",i,k))
    h,ticks,frames,overflow=decoder.unpack(*current)
    reference,other,rows,excess=decoder.unpack(*original)
    require(h==reference,("headers",h,reference))
    require(frames==rows and overflow==excess,"raw frame disagreement")
    require(len(ticks)==len(other),"tick count")
    for i,(actual,expected) in enumerate(zip(ticks,other)):
        for k,v in actual.items():
            require(v==expected[k] if isinstance(v,int) else abs(v-expected[k])<2e-6,
                    ("ARM vs host",i,k,v,expected[k]))
    if strict is not None:
        audit, timeline = watch.inspect(seen, (*current, *tx(packets)), sweep=False, physical=physical,
                                        dark=strict=="dark", bearing=strict if strict not in ("dark","change") else None,
                                        diagnostic=strict=="change")
        require(len(timeline)==2023 and timeline[-1]["mode"]==5, "BFO1 end")
        if strict=="change":
            require(audit["reacquisitions"] >= 4 and audit["after_short_ticks"] > 1000, "late BFO1 segments")
            return audit
        require(audit["request_ticks"]==(0 if strict=="dark" else 2004), "BFO1 count")
        summary,_=decoder.inspect(*current,*tx(packets),physical,strict if strict!="dark" else None)
        return summary["ram_requests"]
    return h,ticks


def linked():
    h=Bench(HEAD,False)
    h.link=h.sym["radio"]
    radio=Radio(h,False)
    rx=Receiver(False)
    radio.peer=rx.io
    h.word(h.sym["nrf_stats"]+24,decoder.old.SEED)
    out=h.sp+16
    for i in range(1,56):
        peak=0 if 25<=i<=30 else 80
        for j,item in enumerate(chunks(record(peak,0)),1):
            stamp=h.irq(item)
            status,obs,end=h.poll()
            require(status==int(j==20),"head DMA window")
        require(stamp==end and bool(obs[12])==bool(peak),"head detection")
        h.word(SYSTICK,(end-400)&0xffffff)
        require(h.call("nrf_packet",h.sp,i,end,out),"head encode")
        for _ in range(3):
            rx.step()
        radio.advance(4)
        require(h.call("si24_begin_send",h.link,out),"head submission")
        h.call("nrf_submitted",out)
        require(h.call("si24_finish_send",h.link)==FRAME,"head transmission")
        rx.step()
    for _ in range(120):
        rx.step()
    meta,ticks,frames,overflow=decoder.unpack(*rx.read())
    require(meta["reason"]==1 and len(frames)==55 and not overflow,"linked head capture")
    require([decoder.elapsed(t["time_ms"],START) for t in ticks if t["mode"]==4]==[104,109,114,119,124,129],
            "hold interval")
    require(ticks[25]["mode"]==3 and ticks[-1]["mode"]==5 and not ticks[-1]["flags"]&decoder.REQUEST,
            "relock or terminal stop")
    return {"windows":len(frames),"ticks":len(ticks),"hold_ticks":6,"cutoff_ms":210}


def main():
    result=verify()
    require(inspect_old()==json.loads(OLD_MANIFEST.read_bytes()),"Existing NRF1 pair mismatch")
    print("RAM layout",json.dumps(result))
    with tempfile.TemporaryDirectory() as tmp:
        for physical in (False,True):
            exe=build(tmp,physical)
            for a in (0,4500,-9000,None):
                q=93 if a is not None else 0
                expected=30 if q else 0
                total=compare(physical,exe,burst(a or 0,q,60),365)
                require(sum(bool(t["flags"]&decoder.REQUEST) for t in total[1])==expected,"request count")
            pkts=burst(count=60)
            for opts,reason in [({104:{"stop":True}},7),({104:{"fail":True}},2),
                                ({104:{"backlog":True}},1),({104:{"skip":True},105:{"jump":2}},4)]:
                h,t=compare(physical,exe,pkts,365,opts)
                require(h["reason"]==reason,"exit reason")
                if reason==1:
                    require(h["gaps"]==1 and t[19]["mode"]==4,"backlog retained old command")
            if physical:
                for opts in [{104:{"invalid":True}},{101:{"saturated":True}},{i:{"stale":True} for i in range(96,106)}]:
                    require(compare(physical,exe,pkts,365,opts)[0]["reason"]==3,"sensor fallback")
            for bad in [pkts[100],packet(26,age=94),packet(26,age=0)]:
                h,t=compare(physical,exe,{**pkts,104:bad},365)
                require(h["rejected"]==1 and t[19]["mode"]==4,"malformed frame")
            h,t=compare(physical,exe,burst(count=25),235)
            require(next(tick for tick in t if tick["mode"]==4)["rx_age_ms"]==84,"80 ms timeout")
            for a in (0,None):
                pkts=burst(0,93 if a is not None else 0)
                count=compare(physical,exe,pkts,10120,strict=0 if a==0 else "dark")
                require(count==(30 if a==0 else 0),"full capture")
            moving = {4*i: packet(i, 0 if 500<=i<540 or 1750<=i<1780 else
                                   (0, -9000, 13500, 0, 3800)[(i-1)//500],
                                   0 if 500<=i<540 or 1750<=i<1780 else 93) for i in range(1, 2501)}
            audit = compare(physical, exe, moving, 10120, strict="change")
            print(IMAGES[int(physical)],"three complete 2500-frame bursts, wrap, timeout and fault cases OK",
                  "BFO1 dynamic", audit["modes"], audit["reacquisitions"], "recoveries")
    print("Linked head -> body",linked())
    print("Stack paint high-water, fixed/sensors (not a worst-case bound)", Receiver.high_water)


if __name__ == "__main__":
    main()
