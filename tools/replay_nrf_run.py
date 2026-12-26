"""Run both shipped NRF1 application loops over a finite synthetic capture.

The entry points skip peripheral setup. The actual compiled DMA handler, optical
decoder, TX and RX service, mission receipt, final drain and SWD writes run.
Timer-register values and SPI callbacks are injected. No cycle timing is inferred.
"""
import argparse
import struct

from unicorn import UC_HOOK_MEM_READ, UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_SP, UC_ARM_REG_R0, UC_ARM_REG_R4, UC_ARM_REG_R5, UC_ARM_REG_PC, UC_ARM_REG_LR)
from check_head_queue_arm import TIMER, DMA
from check_nrf_arm import Bench, Receiver, Radio, HEAD, SYSTICK, require, record, chunks
from check_nrf_capture import inspect, WINDOWS


def execute(b, start, end, count=30000):
    cpu = b.cpu
    b.until = end
    cpu.emu_start(start | 1,end,count=count)
    require(cpu.reg_read(UC_ARM_REG_PC) == end, ("loop endpoint",hex(cpu.reg_read(UC_ARM_REG_PC)),hex(end)))


def replay(light, drop=None):
    h, b = Bench(HEAD,False), Receiver()
    # These sites describe the distributed GCC 14.3 images only. Verify their
    # symbols and opcodes before using the application-level harness.
    for m, address, expected in [(h,0x1562,"2a23"), (h,0x159c,"4ff0e022"),
            (h,0x15d2,"3b46"), (h,0x1718,"30bf"), (b,0xffe10aa,"334c"), (b,0xffe10be,"049b")]:
        require(m.cpu.mem_read(address,len(expected)//2) == bytes.fromhex(expected), ("Unexpected NRF1 build",hex(address)))
    require(h.sym["main"] & ~1 == 0x14c0 and b.sym["main"] & ~1 == 0xffe1028,"main changed")
    # Explicit hooks also stop blocks already translated by a previous
    # iteration with a different endpoint.
    def boundary(cpu, address, size, bench):
        if address == bench.until:
            cpu.emu_stop()
    for m, sites in ((b, (0xffe10be,0xffe10ca)), (h, (0x159c,0x15d2,0x1718))):
        for site in sites:
            m.cpu.hook_add(UC_HOOK_CODE,boundary,m,begin=site,end=site)
    h.link = h.sym["radio"]
    tx,rx = Radio(h,False),Radio(b,True)
    tx.peer = rx
    # Populate the local receiver stack as initialized before bench_open.
    bsp = b.sym["__StackTop"]-144
    b.cpu.mem_write(bsp,bytes(b.cpu.mem_read(b.link,36)))
    b.cpu.mem_write(bsp+36,bytes(b.cpu.mem_read(b.mission,92)))
    b.cpu.reg_write(UC_ARM_REG_SP,bsp)
    b.cpu.reg_write(UC_ARM_REG_R5,1)
    b.cpu.reg_write(UC_ARM_REG_R0,1)
    execute(b,0xffe10aa,0xffe10be)

    def body_tick():
        rx.advance()
        execute(b,0xffe10be,0xffe10ca)
        execute(b,0xffe10ca,0xffe10be)

    hsp = h.sym["__StackTop"]-112
    h.cpu.reg_write(UC_ARM_REG_SP,hsp)
    h.cpu.reg_write(UC_ARM_REG_R4,0xe000e000)
    h.word(SYSTICK,0x30000)
    execute(h,0x1562,h.sym["mcxa153_capture_start"] & ~1)
    h.cpu.reg_write(UC_ARM_REG_R0,1)
    execute(h,0x157e,0x159c)

    # Keep interrupt cadence exactly 2400 timer ticks. Later reads within
    # the same interrupt and foreground iteration observe a later instant.
    tick = [0]
    def timer_read(cpu, access, address, size, value, context):
        h.word(TIMER, tick[0])
        tick[0] += 120
    h.cpu.hook_add(UC_HOOK_MEM_READ,timer_read,begin=TIMER,end=TIMER+3)
    light_data = list(chunks(record(80 if light else 0,45)))
    for i in range(1, WINDOWS*20+1):
        slot = (i-1) & 1
        h.cpu.mem_write(h.sym["ring"]+slot*1024,light_data[(i-1)%20])
        h.word(DMA+0x30,h.sym["ring"]+(slot^1)*1024)
        h.word(DMA+8,1)
        stamp = (0x30000 - i*19200) & 0xffffff
        h.word(SYSTICK,stamp)
        tick[0] = 0xffffe000 + i*2400
        saved = h.cpu.context_save()
        h.cpu.reg_write(UC_ARM_REG_SP,hsp-32)
        h.cpu.reg_write(UC_ARM_REG_LR,0xff01)
        execute(h,h.sym["DMA_CH0_IRQHandler"],0xff00)
        h.cpu.context_restore(saved)
        h.word(SYSTICK,(stamp-12000)&0xffffff)
        execute(h,0x159c,0x1718 if i==WINDOWS*20 else 0x15d2,100000)
        if i != WINDOWS*20:
            execute(h,0x15d2,0x159c)
        if i%5 == 0:
            tx.advance()
            if drop and i==20*drop:
                rx.queue.clear()
            body_tick()
    for _ in range(85):
        body_tick()
    require(h.cpu.mem_read(h.sym["running"],1)==b"\0","capture still active")
    def dump(m,name,size):
        return bytes(m.cpu.mem_read(m.sym[name],size))
    dumps=[dump(h,"bench_stats",44),dump(h,"queue_stats",28),dump(h,"nrf_stats",32),
           dump(b,"radio_rx",44),dump(b,"nrf_trace",40016)]
    if drop:
        require(struct.unpack_from("<I",dumps[-1],8)[0]==WINDOWS-1,"wrong lost count")
        try:
            inspect(*dumps,bearing=45 if light else None)
        except ValueError as exc:
            require("Receiver incomplete" in str(exc),exc)
            return {"rejected_lost_packet":drop}
        raise ValueError("Missing observation accepted")
    return inspect(*dumps,bearing=45 if light else None)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode",choices=("dark","light","loss","all"),default="all",nargs="?")
    args=parser.parse_args()
    for mode in (("dark","light","loss") if args.mode=="all" else (args.mode,)):
        print(mode,replay(mode!="dark",1579 if mode=="loss" else None),flush=True)
