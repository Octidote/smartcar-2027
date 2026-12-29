"""Exercise the linked SWC1 half-buffer IRQ, polling and checksum on the M33 emulator.

Digital stimuli and timer deltas are injected. This does not time a physical ADC.
"""
import argparse
import json
import math
import struct
import tempfile

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from build_sweep_continuous import inspect as inspect_binary, DEFAULT, STEM
from check_head_queue_arm import Bench, load_arm, ADC, DMA, TIMER, SYSTICK
from check_sweep_arm import TCR, CHANNELS, CAPTURE, SHADOW, START, cases, synth, tagged
from check_sweep_capture import check, build, decode
from check_swc_capture import SIZE, META, ROW, MASK, REASONS, inspect

BLOCK = struct.Struct("<600I")
EDGES = struct.Struct("<75I")


class Stream(Bench):
    def __init__(self, image):
        self.cpu, self.sym = load_arm(image)
        self.top, self.limit = self.sym["__StackTop"], self.sym["__StackLimit"]
        self.sp = self.top-192
        self.addr = self.sym["stream_dump"]
        self.cpu.mem_write(self.limit-256,b"\xa5"*(self.top-self.limit+256))
        self.bad_writes = []
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, lambda c,t,a,s,v,u:self.bad_writes.append(a),
                          begin=self.sym["__HeapLimit"],end=self.limit-1)
        for base,size in ((0x40000000,0x10000),(0x40080000,0x5000),(ADC,4096),(SYSTICK&~4095,4096)):
            self.cpu.mem_map(base,size)
        if "clock_probe_route" in self.sym:
            for addr in [0x40091000,0x400bc000]:
                self.cpu.mem_map(addr,4096)
        check(self.call("stream_arm")==1,"Failed to arm")
        if "clock_probe_route" in self.sym:
            check(self.read(0x400bc08c)&0x1f00==0x400 and self.read(0x40091044)==1<<29,
                  "CLK1 must expose CT0_MAT1 on P0_3")
        check(self.read(TCR)==0 and self.read(TCR+16)==0x08000400 and
              self.read(TCR+0x70)==3 and self.read(TIMER+32)==1,"Missing timer setup")
        check(self.read(TCR+20)==40 and self.read(TCR+24)==12 and
              self.read(TCR+32)==self.read(SHADOW)==81,"Timer match")
        self.raw,self.stamps=self.sym["raw"],self.sym["stamps"]
        self.plan=[]
        for i,b in enumerate(CHANNELS[:3]):
            check(self.read(b)&1 and self.read(b+0x14)==(51,32,31)[i],"Request mux")
            src,so,attr,nbytes,slast,dst,do,count,dlast,flags,initial=struct.unpack(
                "<IhHIiIhHiHH",self.cpu.mem_read(b+32,32))
            check((src,dst)==((ADC+0x300,self.raw),(self.sym["periods"],SHADOW),(CAPTURE,self.stamps))[i],
                  "DMA endpoints")
            check((so,do,slast,dlast)==((0,4,0,-4800),(4,0,-300,0),(0,4,0,-600))[i],"DMA rewind")
            check(nbytes==4 and attr==0x202 and count==initial==(1200,75,150)[i] and
                  flags==(6,0,0)[i],f"DMA descriptor {i}, flags={flags}")
            self.plan.append((src,so,slast,dst,do,dlast,count))
            self.word(b,1)
            self.word(b+4,0)
            self.word(b+8,0)
        for a in [ADC+0x14,ADC+0x38,ADC+0x10]:
            self.word(a,0)
        self.word(TIMER,START)
        self.call("stream_begin")
        check(self.read(TCR)==1,"Trigger not started")
        self.periods=[v+1 for v in EDGES.unpack(self.cpu.mem_read(self.sym["periods"],EDGES.size))]
        self.periods=[82]+self.periods[:-1]
        self.step_times=[sum(self.periods[:i]) for i in range(75)]
        check(self.step_times==[80*i+2*min(i,75-i) for i in range(75)] and
              sum(self.periods)==6000 and self.read(self.sym["periods"]+74*4)==81,"Wrong sweep clock")
        self.index = self.used = 0
        self.times = []
        self.cpu.hook_add(UC_HOOK_MEM_READ,self.timer,begin=TIMER,end=TIMER)

    def timer(self,cpu,kind,addr,size,val,user):
        if self.times:
            self.word(TIMER,self.times.pop(0))

    def read(self,a):
        return struct.unpack("<I",self.cpu.mem_read(a,4))[0]

    def irq(self, data, *, interval=None, tag=None, late=0, wrong=None, dma=None, adc=False,
            copy=500, no_irq=False):
        n=self.index
        slot=n%2
        t=START+18+n*6000
        edges=[(t+x)&MASK for x in self.step_times]
        if interval is not None:
            edges[interval]=(edges[interval]+1)&MASK
        if tag is not None:
            data=bytearray(data)
            data[tag*4+3]^=1
            data=bytes(data)
        self.cpu.mem_write(self.raw+slot*BLOCK.size,data)
        self.cpu.mem_write(self.stamps+slot*EDGES.size,EDGES.pack(*edges))
        for i,base,size in [(0,self.raw,BLOCK.size),(2,self.stamps,EDGES.size)]:
            self.word(CHANNELS[i]+0x30,base+(slot if wrong==i else slot^1)*size)
        self.word(DMA+8,int(not no_irq))
        if dma is not None:
            self.word(CHANNELS[dma]+4,0x80000000)
        if adc:
            self.word(ADC+0x14,2)
        self.now=t+6000-78+60+late
        self.times=[self.now,self.now+copy]
        self.call("DMA_CH0_IRQHandler")
        self.times=[]
        self.index+=1

    def poll(self, extra=0, work=3200, decision=6400):
        start=self.now+600+extra
        self.times=[start,start+decision,start+decision+5] if self.used%8==7 else [start,start+work]
        result=self.call("stream_poll")
        self.times=[]
        if not result:
            self.used+=1
        return result

    def finish(self, error=0):
        self.times=[]
        self.word(TIMER,self.now+8000)
        self.call("stream_finish",error)
        check(not self.bad_writes,"Stack lower boundary crossed")
        area=bytes(self.cpu.mem_read(self.limit,self.top-self.limit))
        self.peak=len(area.lstrip(b"\xa5"))
        check(self.peak+512<self.top-self.limit,"Insufficient stack for interrupt")
        return bytes(self.cpu.mem_read(self.addr,SIZE))

    def push(self,chunks):
        for block in chunks:
            self.irq(block)
            error=self.poll()
            check(error==0,(self.index,REASONS[error]))


def blocks(samples):
    words=tagged(samples)
    return [BLOCK.pack(*words[i:i+600]) for i in range(0,4800,600)]


def interrupt_order(b, parts):
    """Observe the linked handler, including the acknowledgement write itself."""
    order=[]
    def ack(cpu,kind,addr,size,value,user):
        order.append("ack" if size==4 and value==1 else "bad")
    def read(cpu,kind,addr,size,value,user):
        if not order or order[-1]!="copy":
            order.append("copy")
    b.cpu.hook_add(UC_HOOK_MEM_WRITE,ack,begin=DMA+8,end=DMA+11)
    for addr,stride in ((b.stamps,EDGES.size),(b.raw,BLOCK.size)):
        b.cpu.hook_add(UC_HOOK_MEM_READ,read,begin=addr,end=addr+2*stride-1)
    for part in parts[:2]:
        order.clear()
        b.irq(part)
        check(order==["ack","copy"],("Late or repeated interrupt clear",order))
        check(not b.poll(),"IRQ order probe")


def faults(image, parts, profile_crc=None):
    tests=0
    for options, expected in [({"wrong":0},5),({"wrong":2},5),({"late":200},7),({"late":-190},7),
                    ({"interval":5},9),({"interval":74},9),({"tag":0},10),({"tag":599},10),
                    ({"dma":0},3),({"dma":1},3),({"dma":2},3),({"adc":True},4),
                    ({"copy":5900},5),({"no_irq":True},3)]:
        b=Stream(image)
        b.irq(parts[0],**options)
        error=b.poll()
        check(error==expected,(options,error))
        try:
            inspect(b.finish(error),probe="clock_probe_route" in b.sym,profile_crc=profile_crc)
        except ValueError as exc:
            check(REASONS[expected] in str(exc),str(exc))
        else:
            raise ValueError("Accepted failed batch")
        tests+=1
    for mode,expected in [("queue",6),("delayed",8),("abort",13),("gap",9),("process",11),
                          ("incomplete",12),("final",11),("no_data",8),("edge_lag",11),
                          ("first_early",9),("first_late",9)]:
        b=Stream(image)
        if mode=="queue":
            for block in parts[:4]:
                b.irq(block)
            err=b.poll()
        elif mode=="no_data":
            b.now=START+13000
            b.word(TIMER,b.now)
            b.times=[b.now,b.now]
            err=b.call("stream_poll")
        elif mode=="incomplete":
            b.push(parts[:3])
            err=META.unpack_from(b.finish())[2]
        elif mode=="process":
            # A long half-block without a decision exercises max_process.
            b.irq(parts[0])
            err=b.poll(work=18000)
        elif mode in ("first_early","first_late"):
            # Shift the activation time. Leave all captured intervals intact.
            b.word(b.addr+16,START+18-(11 if mode=="first_early" else 78))
            b.irq(parts[0])
            err=b.poll()
        else:
            b.push(parts[:7])
            b.irq(parts[-1],interval=0 if mode=="gap" else None)
            if mode=="abort":
                b.word(b.sym["stream_stop"],1)
            err=b.poll(extra=18000 if mode=="delayed" else 0,decision=19000 if mode=="final" else
                       17340 if mode=="edge_lag" else 6100)
        check(err==expected,(mode,err))
        tests+=1
    # Clipping can end optical work early but must never bypass ADC-tag checks.
    for rail in (0,4095):
        b=Stream(image)
        frame=list(parts)
        chunk=bytearray(frame[0])
        struct.pack_into("<I",chunk,0,0x81000000|(rail<<3))
        b.push([bytes(chunk),*frame[1:7]])
        b.irq(frame[-1],tag=599)
        check(b.poll()==10,"Clipped window suppressed invalid ADC tag")
        tests+=1
    return tests


def backlog(image, results):
    """Preserve three distinct queued halves across a decision and a DMA wrap."""
    b=Stream(image)
    a,c=results
    b.push(a[1][:6])
    for data in [*a[1][6:], c[1][0]]:
        b.irq(data)
    # Use distinct arrival and consumer times, keeping both deadlines feasible.
    for delta in (0,1100,2700):
        check(not b.poll(extra=delta,work=900,decision=1400),"Three-block catch-up")
    b.push(c[1][1:])
    check(b.read(b.addr+56)==3,"Maximum backlog was not recorded")
    for i,(_,_,flags,floats,_) in enumerate(results):
        row=ROW.unpack(b.cpu.mem_read(b.addr+META.size+i*ROW.size,ROW.size))
        check(row[3]==i+2 and row[2]==sum(f<<j for j,f in enumerate(flags)) and
              all(math.isclose(x,y,rel_tol=2e-5,abs_tol=2e-5) for x,y in zip(row[4:],floats,strict=True)),
              ("Backlog changed decision",i,row))
    check(b.used==b.index==16,"Unconsumed half")
    b.finish()


def count_window(image, amp):
    b=Stream(image)
    b.cpu.hook_add(UC_HOOK_CODE,b.count)
    irq,poll=[],[]
    for part in blocks(list(synth(40,amp))):
        b.irq(part)
        irq.append(b.instructions)
        check(not b.poll(),"Instruction probe")
        poll.append(b.instructions)
    check(min(irq+poll)>0,"Missing instruction counts")
    return dict(irq_max=max(irq),poll_max=max(poll),total=sum(irq+poll))


def run(image, *, profile=None):
    b=Stream(image)
    fit=profile["metadata"] if profile is not None else {}
    ppm=fit.get("estimate_ppm")
    profile_crc=fit.get("profile_crc")
    tests=list(cases())
    if ppm is not None:
        # Keep unadjusted adversarial inputs too. Ensure a positive test even
        # when the board clock under test deviates by several percent.
        for angle in range(0,360,45):
            tests.append((f"offset-{angle}",list(synth(angle,freq=40000/(1+ppm/1e6),noise=.5))))
    # Stress unsigned 12-bit projection near both rails without clipping.
    for j in (1,4094):
        tests.append((f"dc-{j}",[j]*4800))
    tests.append(("wide-no-rail",[1 if (k*23)%61<41 else 4094 for k in range(4800)]))
    results=[]
    with tempfile.TemporaryDirectory() as tmp:
        exe=build("gcc",tmp,ppm)
        for name,raw in tests:
            fields,ref=decode(raw,exe,tmp)
            results.append((name,blocks(raw),[int(x) for x in fields[:3]],list(map(float,fields[3:])),ref))
    for index in range(250):
        name,parts,flags,floats,reference=results[index%len(tests)]
        b.push(parts)
        actual=ROW.unpack(b.cpu.mem_read(b.addr+META.size+index*ROW.size,ROW.size))
        check(actual[2]==sum(v<<i for i,v in enumerate(flags)),(index,name,actual,flags))
        for n,(x,y) in enumerate(zip(actual[4:],floats)):
            diff=abs(math.remainder(x-y,math.tau)) if n==0 else abs(x-y)
            check(diff<=2e-5*max(1,abs(y)),(index,name,x,y))
        if not flags[0]:
            # BeaconAcquisition: bins[8][15], iq[8][4][2], harmonics[8][6].
            q=struct.unpack("<112i",b.cpu.mem_read(b.sym["window"]+480,448))
            ordered=[x for i in range(8) for x in q[8*i:8*i+8]+q[64+i*6:70+i*6]]
            check(ordered==reference,(index,name,"projection mismatch"))
    check(b.read(TCR)==0 and not any(b.read(a)&1 for a in CHANNELS[:3]),"Requests not stopped")
    report,_=inspect(b.finish(),probe="clock_probe_route" in b.sym,profile_crc=profile_crc)
    check(report["windows"]==250,"Batch size")
    backlog(image,[next(r for r in results if r[2][2]), next(r for r in results if not r[2][2])])
    interrupt_order(Stream(image),results[1][1])
    failures=faults(image,results[1][1],profile_crc)
    print(report["format"],"ARM: 250 windows,",len(tests),"distinct stimuli,",report["hits"],"detections,",
          failures,"fault cases rejected, stack paint",b.peak,"bytes. Timer reads injected.")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--instructions",action="store_true",help="Count instructions, not time or board cycles")
    parser.add_argument("--probe",action="store_true",help="Exercise CLK1 with P0_3 pin mux readback")
    args=parser.parse_args()
    from build_sweep_continuous import CLK_STEM, CLK_OUT
    folder,stem=(CLK_OUT,CLK_STEM) if args.probe else (DEFAULT,STEM)
    check(inspect_binary(folder,probe=args.probe)==json.loads((folder/(stem+".json")).read_bytes()),"Head artifact mismatch")
    run(folder/(stem+".elf"))
    if args.instructions:
        print("Emulated ARM instructions (non-nested IRQ + polling):",
              {amp:count_window(folder/(stem+".elf"),amp) for amp in (0,3,80)})
