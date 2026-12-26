"""Replay the linked NRF1 ARM transmitter and receiver. Mock the radio bus and time only."""
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
                               UC_CPU_ARM_CORTEX_M33)
from check_head_queue_arm import Bench, chunks, record, faults, require, SYSTICK
from check_nrf_capture import ROW, SESSION, SEED, fold, encode
from verify_body_images import regions

ROOT = Path(__file__).resolve().parents[1]
HEAD = ROOT / "firmware/head/build/head-nrf24l01-ch42-direct-3v3.elf"
BODY = ROOT / "firmware/body/build/rt1186-nrf24l01-rx-ch42.elf"
STUB = 0xf000
FAULT, GAP, IDLE, FRAME = range(4)


class Receiver(Bench):
    def __init__(self):
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M33)
        for address, size in ((0xf000, 4096), (0xffe0000, 0x20000), (0x20000000, 0x20000)):
            self.cpu.mem_map(address, size)
        for addr, (_, _, _, data) in regions(BODY.read_bytes()).items():
            self.cpu.mem_write(addr, data)
        with BODY.open("rb") as f:
            elf = ELFFile(f)
            self.sym = {s.name:s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        self.sp = self.sym["__StackTop"] - 32
        self.link = 0x20010000
        self.mission = 0x20010200
        self.call("body_mission_init", self.mission, SESSION, 0)
        require(self.call("body_mission_set_head_transport", self.mission, 6), "mission init")

    def step(self, expected):
        result = self.call("si24_observation_step", self.link, self.mission)
        require(result == expected, ("unexpected receiver result", result, expected))
        if result == FRAME:
            self.call("nrf_record", self.mission)
            addr = self.sym["nrf_trace"]
            index, = struct.unpack("<I", self.cpu.mem_read(addr+8,4))
            return ROW.unpack(self.cpu.mem_read(addr + index * ROW.size, ROW.size))


class Radio:
    """Simulate only the SPI/CE callbacks. No startup, pin mux or RF propagation."""
    def __init__(self, bench, rx):
        self.b = bench
        self.active = False
        self.payload = None
        self.rx = rx
        self.queue = []
        self.reg = {k:b"\x00" for k in range(32)}
        self.now = 0xfffffff8
        self.elapsed = 0
        self.fail = False
        self.peer = None
        self.tx_done = False
        self.sp = self.b.sp
        # Four Thumb callbacks with a one-instruction BX LR return.
        self.b.cpu.mem_write(STUB, b"\x70\x47"*4)
        self.b.cpu.hook_add(UC_HOOK_CODE, self.callback, begin=STUB, end=STUB+7)
        addr, = (v for k,v in bench.sym.items() if k.startswith("address."))
        require(bench.cpu.mem_read(addr,5) == bytes.fromhex("d3974cb62e"), "NRF1 address")
        # AAPCS: link, context, SPI, CE, then wait_us, millis, role, channel and address.
        bench.cpu.mem_write(self.sp, struct.pack("<5I",STUB+5, STUB+7, int(rx), 42, addr))
        require(bench.call("si24_init", bench.link, 0, STUB+1, STUB+3), "init")
        require(self.active == rx and self.elapsed >= (3150 if rx else 3000), "power-up wait")
        for k,v in ((0,14+int(rx)),(1,0),(2,1),(3,3),(4,0),(5,42),(6,1),(17,16),(28,0),(29,0)):
            require(self.reg[k] == bytes([v]), ("configuration",k))
        require(self.reg[10 if rx else 16] == bytes.fromhex("d3974cb62e"), "address order")

    def callback(self, cpu, addr, size, context):
        if addr == STUB+6:
            cpu.reg_write(UC_ARM_REG_R0,self.now)
            return
        arg = cpu.reg_read(UC_ARM_REG_R1)
        if addr == STUB+4:
            self.elapsed += arg
        elif addr == STUB+2:
            if arg:
                self.start = self.elapsed
            elif self.active and not self.rx:
                require(self.elapsed-self.start >= 10 and self.payload, "CE width or empty TX")
                if self.peer and self.peer.active:
                    self.peer.queue.append(self.payload)
                self.payload = None
                self.tx_done = True
            self.active = bool(arg)
        else:
            require(addr == STUB, "bus callback")
            if self.fail:
                cpu.reg_write(UC_ARM_REG_R0,0)
                return
            tx = bytes(cpu.mem_read(arg,cpu.reg_read(UC_ARM_REG_R3)))
            data = self.exchange(tx[0],tx[1:])
            require(len(data) == len(tx)-1, ("transaction length",tx))
            cpu.mem_write(cpu.reg_read(UC_ARM_REG_R2),bytes([self.status()])+data)
            cpu.reg_write(UC_ARM_REG_R0,1)

    def status(self):
        return (0x20 if self.tx_done else 0) | (0x40 if self.queue else 14)

    def exchange(self, cmd, value):
        if cmd == 0xe1:
            self.payload = None
        elif cmd == 0xe2:
            self.queue.clear()
        elif cmd == 0xa0:
            require(not self.active and len(value) == 16 and not self.rx, "payload command")
            self.payload = value
        elif cmd == 0x61:
            require(self.active and self.rx and self.queue, "empty RX")
            return self.queue.pop(0)
        elif cmd == 0x17:
            return bytes([(0 if self.payload else 16) | int(not self.queue) | (2 if len(self.queue)==3 else 0)])
        elif cmd == 7:
            return bytes([self.status()])
        elif cmd == 0x27:
            if value[0] & 0x20:
                self.tx_done = False
        elif cmd < 32:
            return self.reg[cmd]
        elif cmd < 64:
            require(cmd < 60 or value == b"\0", "extension unsupported")
            self.reg[cmd-32] = value
        else:
            raise ValueError(f"Unexpected RF command {cmd:#x}")
        return bytes(len(value))

    def advance(self, ms=1):
        self.now = (self.now + ms) & 0xffffffff


def run():
    faults(HEAD)
    h, b = Bench(HEAD,False), Receiver()
    h.link = h.sym["radio"]
    tx, rx = Radio(h,False), Radio(b,True)
    tx.peer = rx
    stats = h.sym["nrf_stats"]
    h.word(stats+24,SEED)
    rolling = SEED
    out = h.sp+16
    # Real DMA interrupts, decoder, packet handling, both radio drivers,
    # body mission receiver and SWD trace. Synthetic clocks start near wrap.
    for i,(peak,delay) in enumerate(((80,1),(80,96000),(80,96001),(0,8),(80,153600),
                                     (80,153599),(80,2),(80,1)),1):
        for j,item in enumerate(chunks(record(peak,45)),1):
            stamp = h.irq(item)
            status,obs,end = h.poll()
            require(status == int(j==20),"incomplete window")
        require(stamp == end and bool(obs[12]) == bool(peak), "decoded window")
        h.word(SYSTICK,(stamp-delay)&0xffffff)
        require(h.call("nrf_packet",h.sp,i,end,out),"packet encoder")
        packet = bytes(h.cpu.mem_read(out,16))
        tx.advance(4)
        require(h.call("si24_begin_send",h.link,out),"start TX")
        h.call("nrf_submitted",out)
        rolling = fold(rolling,packet)
        require(h.call("si24_finish_send",h.link)==FRAME,"end TX")
        require(rx.queue == [packet],"simulated delivery")
        # Deliver directly on the next polling instant.
        rx.advance()
        row = b.step(FRAME)
        t,seq,age,angle,quality,lock,distance,seen,reserved = row
        require(t == rx.now and seq == i and packet == encode(i,seen,age,angle,quality),"record contents")
        require(lock == (1,2,3,0,0,1,2,3)[i-1] and not distance and not reserved, ("lock",row))
        require(age == (3,3,4,3,0,4,3,3)[i-1] and seen == int(bool(peak) and delay<153600),"age")
        require(abs(angle-4500) < 500 if seen else not angle and not quality, "bearing")
        for _ in range(3):
            rx.advance()
            b.step(IDLE)
    require(struct.unpack("<8I",h.cpu.mem_read(stats,32)) == (8,1,153600,8,0,0,rolling,0),"TX trace")
    require(b.call("body_mission_head_current",b.mission,(t+79)&0xffffffff)==1 and
            not b.call("body_mission_head_current",b.mission,(t+80)&0xffffffff),"timeout boundary")
    rx.queue.extend([packet]*2)
    rx.advance()
    b.step(GAP)
    require(not rx.queue and not b.call("body_mission_head_current",b.mission,rx.now),"backlog kept lock")
    for data in (packet,packet[:-1]+bytes([packet[-1]^1]),encode(9,1,94,0,90)):
        rx.queue.append(data)
        rx.advance()
        b.step(GAP)
    rx.queue.append(encode(10,1,3,0,85))
    rx.advance(3)
    b.step(GAP)
    rx.fail = True
    b.step(FAULT)
    require(not rx.active,"CE still high")
    tx.fail = True
    require(not h.call("si24_begin_send",h.link,out) and not tx.active, "TX bus fault")
    print("NRF1 ARM: DMA faults, 8 linked windows, age, lock, payloads, wrap, timeout, backlog and bus faults OK")


if __name__ == "__main__":
    run()
