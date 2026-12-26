"""Run the actual SWP1 ARM functions against a model of the four DMA descriptors.
No physical analog, timer routing, bus arbitration, or real-time claims."""
import argparse
import math
from pathlib import Path
import random
import struct
import tempfile

from unicorn import UC_HOOK_MEM_READ, UC_HOOK_CODE
from check_head_queue_arm import Bench, load_arm, DMA, ADC, TIMER, SYSTICK
from check_sweep_capture import ROOT, HEADER, MAX, RAW, STAMPS, FAILED, SIZE, check, validate, build, replay
from verify_sweep_image import NAME, DEFAULT, inspect

TCR = 0x40004004
CHANNELS = [DMA+4096*j for j in range(4)]
CAPTURE = 0x4000602c
SHADOW = 0x40004084
START = 0xffffc000


def synth(angle, amp=40, freq=40000, step_ns=560, image=0, noise=0, switch=None):
    rng = random.Random(123)
    for j in range(600):
        # Independent analytic scan clock. No dependence on the linked schedule.
        phase = j%75
        t = (80*j+2*min(phase,75-phase))/12000000
        for c in range(8):
            t0 = t+step_ns*c*1e-9
            yaw = math.radians(45*c-angle)
            a = amp*max(0,math.cos(yaw))**1.3
            gain = 0 if switch is not None and j>=switch else 1
            v = 2048+gain*a*math.sin(2*math.pi*freq*t0+.125*c)
            v += 18*math.sin(2*math.pi*10000*t0+.5)
            v += image*max(0,math.sin(yaw))*math.cos(2*math.pi*110083*t0)
            yield round(v+rng.uniform(-noise,noise))


def cases():
    yield "dark", list(synth(0,0))
    for angle in range(0,360,45):
        for ns in (560,700):
            yield f"lit-{angle}-{ns}", list(synth(angle,step_ns=ns,noise=.5))
    for hz in (39750,39800,40000,40200,40250,110000,190000,260000,340000,640000):
        yield f"freq-{hz}", list(synth(-30,8,hz,700,noise=.35))
    for p in (2,3,5,7,30):
        yield f"mixed-{p}", list(synth(115,p,image=30,noise=.8))
    for s in (1,149,300,555,599):
        yield f"off-{s}", list(synth(95,switch=s))
    for i in (0,1599,2400,4799):
        samples=list(synth(45))
        samples[i]=4095 if i%2 else 0
        yield f"clip-{i}",samples


def tagged(values):
    return [(0x82000000 if i%8==7 else 0x81000000 | ((i%8)<<20)) | (x<<3)
            for i,x in enumerate(values)]


class Sweep(Bench):
    def __init__(self, image):
        self.cpu,self.sym=load_arm(image)
        self.top=self.sym["__StackTop"]
        self.limit=self.sym["__StackLimit"]
        # Reserve main's compiler-reported stack, even though startup is skipped.
        self.sp=self.top-96
        self.cpu.mem_write(self.limit-32,b"\xa5"*(self.top-self.limit+32))
        self.addr=self.sym["sweep_dump"]
        for base,size in ((0x40000000,0x10000),(0x40080000,0x5000),(ADC,4096),(SYSTICK&~4095,4096)):
            self.cpu.mem_map(base,size)
        check(self.call("sweep_arm")==1,"Failed to arm")
        check(self.read(TCR)==0 and self.read(TCR+16)==0x08000400 and
              self.read(TCR+0x70)==3 and self.read(TIMER+32)==1,"Match, PWM or capture configuration")
        check(self.read(TCR+20)==40 and self.read(TCR+24)==12 and
              self.read(TCR+32)==self.read(SHADOW)==81,"Trigger registers")
        self.stamp=self.addr+HEADER.size
        self.raw=self.stamp+STAMPS.size
        self.periods=self.sym["periods"]
        self.stop_word=self.sym["stop_word"]
        self.plan=[]
        for ch,b in enumerate(CHANNELS):
            check(self.read(b)&1==int(ch!=3),"Request enabled on wrong channel")
            check(self.read(b+0x14)==(51,32,31,0)[ch],"Mux")
            src,so,attr,nbytes,slast,dst,do,count,dlast,flags,initial=struct.unpack(
                "<IhHIiIhHiHH",self.cpu.mem_read(b+32,32))
            check((src,dst)==((ADC+0x300,self.raw),(self.periods,SHADOW),(CAPTURE,self.stamp),
                              (self.stop_word,TCR))[ch],"Transfer endpoint")
            check((so,do,slast,dlast)==((0,4,0,0),(4,0,-300,0),(0,4,0,0),(4,0,0,0))[ch],"DMA offsets")
            check(count==initial==(4800,75,600,1)[ch] and nbytes==4 and attr==0x202,"DMA size")
            check(flags==(8,0,0x328,8)[ch],"Major link or auto-stop")
            self.plan.append([src,so,slast,dst,do,dlast,initial,flags,initial])
            # Clear writes to W1C bits from reset/arming in this memory model.
            self.word(b,int(ch!=3))
            self.word(b+4,0)
            self.word(b+8,0)
        self.word(ADC+0x14,0)
        self.word(ADC+0x38,0)
        self.word(ADC+0x10,0)
        self.word(TIMER,START)
        self.word(SYSTICK,200)
        self.badclock=False
        self.decoding=False
        self.capturing=False
        self.cpu.hook_add(UC_HOOK_MEM_READ,self.on_read,begin=TIMER,end=TIMER)
        self.cpu.hook_add(UC_HOOK_MEM_READ,self.on_read,begin=SYSTICK,end=SYSTICK)
        self.cpu.hook_add(UC_HOOK_MEM_READ,self.on_read,begin=DMA,end=DMA)

    def read(self,address):
        return struct.unpack("<I",self.cpu.mem_read(address,4))[0]

    def transfer(self,ch):
        src,so,slast,dst,do,dlast,initial,flags,n=self.plan[ch]
        check(n>0,"DMA after auto-stop")
        self.word(dst,self.read(src))
        src+=so
        dst+=do
        n-=1
        if not n:
            src+=slast
            dst+=dlast
            self.word(CHANNELS[ch],0x40000000 if flags&8 else 0x40000001)
            if flags&0x20:
                self.transfer((flags>>8)&3)
            if not flags&8:
                n=initial
        self.plan[ch]=[src,so,slast,dst,do,dlast,initial,flags,n]

    def events(self):
        # M1 at tick 12 latches CR0 and starts the ADC chain. M0 at tick
        # 40 copies the latch. CH3 must stop the timer after 600 latches.
        t=START+18
        period=self.read(TCR+32)+1
        for j in range(600):
            check(self.read(TCR)==1,"Early stop")
            self.word(CAPTURE,t)
            self.transfer(1)
            self.transfer(2)
            for c in range(8):
                self.word(ADC+0x300,self.words[8*j+c])
                self.transfer(0)
            if j!=599:
                t+=period
                period=self.read(SHADOW)+1
        check(self.read(TCR)==0,"Timer did not stop")
        self.word(TIMER,t+112)
        self.word(SYSTICK,(200-8*(t+112-START))&0xffffff)
        for b,descriptor in zip(CHANNELS,self.plan):
            self.word(b+32,descriptor[0])
            self.word(b+48,descriptor[3])

    def on_read(self,cpu,access,address,size,value,ctx):
        if self.capturing and address==DMA:
            self.capturing=False
            if self.fault=="timeout":
                self.word(TIMER,START+60000)
                return
            if self.fault=="systick":
                self.word(SYSTICK,(200-480000)&0xffffff)
                return
            self.events()
            offsets={"ratio":(SYSTICK,200),"early":(TCR,1),"short":(DMA+48,self.raw+4800*4-4),
                     "edge":(CHANNELS[2]+48,self.stamp+600*4-4),
                     "rewind":(CHANNELS[1]+32,self.periods+4),"stop":(CHANNELS[3]+32,self.stop_word),
                     "overrun":(ADC+0x14,2),"active":(ADC+0x14,0x800),
                     "left":(ADC+0xe0,1),"exception":(ADC+0x38,1),
                     "extra":(CAPTURE,self.read(CAPTURE)+78),
                     "first":(self.stamp,START+2),
                     "tick":(self.stamp+4*275,self.read(self.stamp+4*275)+1),
                     "tag":(self.raw+4*4799,0x81000000)}
            if self.fault in offsets:
                self.word(*offsets[self.fault])
            if self.fault.startswith("dma"):
                self.word(CHANNELS[int(self.fault[-1])]+4,1<<31)
        if self.decoding and address in (SYSTICK,TIMER):
            # Values deliberately cross the 24-bit and 32-bit rollover.
            index=self.reads[address]
            self.reads[address]+=1
            if address==SYSTICK:
                self.word(address,(88-index*(0 if self.badclock else self.elapsed))&0xffffff)
            else:
                self.word(address,0xffffffe0+index*(self.elapsed//8))

    def capture(self,samples,fault=""):
        self.fault=fault
        self.words=tagged(samples)
        self.capturing=True
        return self.call("sweep_capture")

    def finish(self,err=0,cycles=276800):
        self.decoding=True
        self.elapsed=cycles
        self.reads={TIMER:0,SYSTICK:0}
        self.call("sweep_finish",err)
        self.decoding=False
        data=bytes(self.cpu.mem_read(self.addr,SIZE))
        check(self.cpu.mem_read(self.limit-32,32)==b"\xa5"*32,"Stack guard overwritten")
        return data

    def stack(self):
        data=self.cpu.mem_read(self.limit,self.top-self.limit)
        return len(data.lstrip(b"\xa5"))


def instructions(image,amplitude):
    """Count emulated ARM instructions between reads, never estimate physical cycles."""
    bench=Sweep(image)
    check(bench.capture(list(synth(40,amplitude)))==0,"Instruction probe capture")
    bench.decoding=True
    bench.reads={TIMER:0,SYSTICK:0}
    bench.elapsed=400000
    reads=[]
    def mark(cpu,access,addr,size,value,context):
        reads.append(bench.instructions)
    bench.cpu.hook_add(UC_HOOK_CODE,bench.count)
    bench.cpu.hook_add(UC_HOOK_MEM_READ,mark,begin=SYSTICK,end=SYSTICK)
    bench.call("sweep_decode")
    check(len(reads)==2 and reads[1]>reads[0], "Missing decode markers")
    return reads[1]-reads[0]


def run(image,cc):
    examples=list(cases())
    bench=Sweep(image)
    check(bench.capture(examples[0][1])==0,"Initial capture")
    initial=bytes(bench.cpu.mem_read(bench.addr,SIZE))
    check(RAW.unpack_from(initial,HEADER.size+STAMPS.size)==tuple(tagged(examples[0][1])),"ADC order")
    accepted=[]
    with tempfile.TemporaryDirectory() as folder:
        exe=build(cc,folder)
        for name,samples in examples:
            bench.cpu.mem_write(bench.addr,initial[:HEADER.size+STAMPS.size]+RAW.pack(*tagged(samples)))
            data=bench.finish(cycles=400000 if name=="dark" else 276800)
            result=replay(data,exe,folder)
            if name=="dark":
                check(not result["detected"] and not result["decode_only_under_frame"],name)
            if name.startswith("clip"):
                check(result["clipped"] and not result["detected"],name)
            if name.startswith("lit"):
                check(result["detected"] and abs(math.remainder(
                    result["bearing_deg"]-float(name.split("-")[1]),360))<3,name)
            if result["detected"]:
                accepted.append(name)
    failures={"ratio":3,"timeout":3,"systick":3,"early":5,"short":6,"edge":6,"rewind":6,"stop":6,"overrun":7,
              "active":7,"left":7,"exception":7,"tick":8,"tag":9,"decode":10,"first":11,"extra":12,
              **{f"dma{i}":4 for i in range(4)}}
    for name,expected in failures.items():
        other=Sweep(image)
        other.badclock=name=="decode"
        data=other.finish(other.capture(examples[1][1],name))
        tag,error,index=struct.unpack_from("<3I",data)
        check((tag,error)==(FAILED,expected),(name,hex(tag),error))
        check(index=={"tick":275,"tag":4799}.get(name,MAX),f"{name} failure index")
        try:
            validate(data)
        except ValueError:
            pass
        else:
            raise ValueError(f"{name} was committed")
    print("SWP1 ARM",len(examples),"host matches,",len(accepted),"detections,",
          len(failures),"faults rejected, stack paint used",bench.stack(),
          "bytes in replay, timer values synthetic")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--directory",type=Path,default=DEFAULT)
    p.add_argument("--cc",default="gcc")
    p.add_argument("--instructions",action="store_true",help="Count instructions on three paths, not board cycles")
    args=p.parse_args()
    inspect(args.directory)
    image=args.directory/(NAME+".elf")
    run(image,args.cc)
    if args.instructions:
        print("Decode instruction counts (emulated, no clock estimate):",
              {amp:instructions(image,amp) for amp in (0,3,80)})
