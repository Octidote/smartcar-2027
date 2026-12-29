"""Exercise both SRF1 ARM cores with synthetic DMA, timer, sensor and radio callbacks."""
import argparse
from collections import Counter
import json
from pathlib import Path
import struct

from build_sweep_continuous import RF_OUT, RF_STEM, inspect as verify_head
from check_swc_arm import Stream, blocks, synth, TIMER, check, interrupt_order
from check_nrf_arm import Radio, encode as old_packet
from check_shadow_arm import Receiver, verify as verify_body
import check_nrf_shadow as shadow
import check_shadow_watch as watch
import check_srf_capture as pair

IMAGE = RF_OUT/(RF_STEM+".elf")


class Linked(Stream):
    def __init__(self):
        super().__init__(IMAGE)
        self.link=self.sym["sweep_radio"]
        self.call("sweep_tx_start")
        self.radio=Radio(self,False)

    def poll(self, *, late=False, slow=False, long_work=False):
        start=self.now+600
        tx=start+(17340 if late else 3700)
        self.times=[start,tx-50,tx,tx+(15000 if slow else 1350),start+(18000 if long_work else 5130)]
        if self.used%8!=7:
            self.times=[start,start+3100]
        status=self.call("stream_poll")
        self.times=[]
        if not status:
            self.used+=1
        return status

    def finish_pair(self, failure=0):
        self.times=[]
        self.word(TIMER,self.now+7600)
        if not failure:
            failure=self.call("sweep_tx_drain")
        result=self.finish(failure)
        self.call("sweep_tx_commit")
        tx=bytes(self.cpu.mem_read(self.sym["sweep_tx"],pair.TX.size))
        check(not self.bad_writes,"Head stack guard")
        return result,tx


def link(physical, mode, out=None):
    head=Linked()
    rx=Receiver(physical,sweep=True)
    head.radio.peer=rx.io
    angles=[0,-90,135,0]
    samples={a:blocks(list(synth(a or 0,80 if a is not None else 0))) for a in [*angles,None]}
    for i in range(1,251):
        target=None if mode=="dark" else 0
        if mode=="change":
            target=None if 25<=i<=30 or 168<=i<=187 else angles[(i-1)//65]
        for item in samples[target][:-1]:
            head.irq(item)
            check(head.poll()==0 and head.call("sweep_tx_service")==0,"processing")
        for _ in range(3):
            rx.step()
        head.radio.advance(4)
        head.irq(samples[target][-1])
        check(head.poll()==0,"submit error")
        check(len(rx.io.queue)==1,"missing payload")
        if i%2==0:
            head.radio.tx_done=False
            head.word(TIMER,head.now+5900)
            check(head.call("sweep_tx_service")==0,"TX busy")
            head.radio.tx_done=True
        head.word(TIMER,head.now+7100)
        check(head.call("sweep_tx_service")==0,"TX not done")
        rx.step()
    optics,tx=head.finish_pair()
    for _ in range(120):
        rx.step()
    data=(*rx.read(),optics,tx)
    report,rows,ticks=pair.inspect(*data,physical,dark=mode=="dark",bearing=0 if mode=="lit" else None,
                                  diagnostic=mode=="change")
    check(not report["issues"],report)
    audit, timeline = watch.inspect(rx.read_watch(), data, sweep=True, physical=physical, dark=mode=="dark",
                                    bearing=0 if mode=="lit" else None, diagnostic=mode=="change")
    check(not audit["issues"] and len(timeline) == 223 and timeline[-1]["mode"] == 5, "BFO1 end")
    if mode == "change":
        check(any(650 <= e["at_ms"] < 690 and e["cause"] == "no_light" and
                  e["resume_ms"] and e["resume_ms"] > 740 for e in audit["interruptions"]), "late blackout")
        check(all(any(r["mode"] == 2 and r["yaw_rad_s"] * sign > 0 and r["relative_ms"] > 230
                      for r in timeline) for sign in (-1, 1)), "late steering")
    else:
        check(audit["request_ticks"] == (0 if mode=="dark" else 204), "BFO1 light")
    check(report["packets"]==250 and report["navigation_ticks"]==42 and ticks[-1]["mode"]==5,"burst")
    check([r["detected"] for r in rows]==[
        int(mode!="dark" and not (mode=="change" and (25<=i<=30 or 168<=i<=187))) for i in range(1,251)],
        "Unexpected optical decision")
    if mode=="change":
        check(report["modes"].get("hold")==6 and ticks[25]["mode"]==3,"hold/relock")
        for i,r in enumerate(rows):
            if r["detected"]:
                check(abs(r["bearing_deg"]-angles[i//65])<2,"Unexpected change angle")
    else:
        check(report["ram_requests"]==(0 if mode=="dark" else 30),"unexpected request count")
    if out is not None:
        name=out/(report["source"]+"-"+mode+"-synthetic")
        name.mkdir(parents=True,exist_ok=False)
        (name/"shadow_watch.bin").write_bytes(rx.read_watch())
        for key,buf in zip(pair.FILES,data,strict=True):
            (name/(key+".bin")).write_bytes(buf)
    print(report["source"],mode,len(rows),"packets",report["modes"],"RAM requests",report["ram_requests"],
          "BFO1",len(timeline),audit["modes"],"head stack paint",head.peak,flush=True)
    return data


def faults():
    data=blocks(list(synth(0,80)))
    interrupt_order(Linked(),data)
    rejected=Counter()
    for mode,reason in (("submit",17),("pre",18),("post",18),("busy",15),("status",19),("tail",20),
                        ("manual",13),("manual_on_air",13),("count",21),("bad_irq",10),("processor",11)):
        h=Linked()
        h.push(data[:7])
        h.irq(data[-1],tag=37 if mode=="bad_irq" else None)
        if mode=="submit":
            h.radio.fail=True
        if mode=="manual":
            h.word(h.sym["stream_stop"],1)
        if mode=="count":
            h.word(h.sym["sweep_tx"]+16,5)
        error=h.poll(late=mode=="pre",slow=mode=="post",long_work=mode=="processor")
        if mode=="busy":
            check(not error,"first submit")
            h.push(data[:7])
            h.irq(data[-1])
            error=h.poll()
        elif mode in ("status","tail","manual_on_air"):
            check(not error,"submit before fault")
            if mode=="status":
                h.radio.fail=True
            if mode=="tail":
                h.radio.tx_done=False
                h.word(TIMER,h.now+24001)
            if mode=="manual_on_air":
                h.word(h.sym["stream_stop"],1)
            error=h.call("sweep_tx_service")
        check(error==reason,(mode,error,reason))
        cap,tx=h.finish_pair(error)
        if mode in ("pre","post"):
            check(pair.TX.unpack(tx)[4]==int(mode=="post"),"Deadline should straddle the SPI call")
        check(pair.TX.unpack(tx)[6]==error and pair.META.unpack_from(cap)[2]==error and
              pair.TX.unpack(tx)[0]!=pair.SESSION,"Failure committed as success")
        rejected[mode]+=1
    for sweep,packet in ((True,old_packet(1,1,4,0,95)),(False,pair.encode(1,1,4,0,95)),
                         (True,pair.encode(1,1,3,0,95)),(True,pair.encode(251,1,4,0,95))):
        receiver=Receiver(False,sweep=sweep)
        receiver.step(packet)
        h,t,p,ov=shadow.unpack(*receiver.read(),sweep=sweep)
        check(not t and not p and not ov and h["rejected"]==1 and h["gaps"]==1,"foreign session/age accepted")
        rejected["filter"]+=1
    print("Fault/session tests",sum(rejected.values()),"rejected",flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--fixtures",type=Path,help="Optional new folder for labelled synthetic fixtures")
    args=ap.parse_args()
    check(verify_head(RF_OUT,True)==json.loads(IMAGE.with_suffix(".json").read_bytes()),"Head mismatch")
    print(verify_body(True),flush=True)
    if args.fixtures is not None:
        args.fixtures.mkdir(parents=True,exist_ok=False)
    faults()
    for physical in (False,True):
        for mode in ("lit","dark","change"):
            link(physical,mode,args.fixtures)
    print("Receiver stack paint",Receiver.high_water,"bytes. Synthetic external time, no physical delivery.")


if __name__=="__main__":
    main()
