"""Screen a hypothetical PCB2 pivot. No actuator, no production approval."""
import argparse
import csv
from math import cos, exp, isfinite, pi, radians, sin, tan
from pathlib import Path

from build_pitch_washers import (CELL_X, HEAD_CELL_SIZE, HEAD_STANDOFF_HEIGHT, LINER,
                                 PCB_THICKNESS, RADIUS, SHANK, hardware, under)


def relative_bounds(bias, wedge, tau, wave=5, frequency=2):
    """Bound steady 5 ms samples conservatively by sinusoidal amplitude.
    Include startup at wedge. Positive pitch points D1 upward. No limit stops modeled.
    """
    if not all(isfinite(x) for x in (bias,wedge,wave,frequency)):
        raise ValueError("Invalid sweep")
    if tau is None:
        return (wedge,wedge)
    if not isfinite(tau) or not 0<=tau<=1000 or wave<0 or not 0<frequency<100:
        raise ValueError("Invalid sweep")
    a=exp(-5/tau) if tau else 0
    w=2*pi*frequency*.005
    gain=(1-a)/abs(1-a*complex(cos(w),-sin(w)))
    amp=wave*gain
    # Initial condition for the same recurrence as level_step at t=0.
    # A finite transient can exceed a steady-state envelope when bias is small.
    first=wedge
    values=[first,wedge-bias-amp,wedge-bias+amp]
    steps=max(1,int(tau*6)+1)  # 30 time constants, error <2e-12 deg for these cases.
    for j in range(1,steps+1):
        first+=(1-a)*(wedge-bias-wave*sin(w*j)-first)
        values.append(first)
    return min(values),max(values)


def screen(mounts,rise,lo,hi):
    if not all(isfinite(x) for x in (rise,lo,hi)) or not (0<=rise<=10 and -20<=lo<=hi<=20):
        raise ValueError("Unexpected range")
    # Plane height is concave over this interval. Check endpoints at both footprint limits.
    limits=(radians(-lo),radians(-hi))
    left,right=(CELL_X+i*HEAD_CELL_SIZE[0]/2 for i in (-1,1))
    cell=min(HEAD_STANDOFF_HEIGHT+under(x,a,rise)-LINER-HEAD_CELL_SIZE[2]
             for a in limits for x in (left,right))
    post=min(under(x+i*RADIUS,a,rise) for x,_ in mounts.values() for i in (-1,1) for a in limits)
    # Same coaxial vertical shank bound as the fixed washer jig. Negative means that the
    # given shank centered on its post cannot pass through both board surfaces at this pitch.
    screw=min(1.499995-abs(x)*(1/cos(a)-1)-PCB_THICKNESS*.5*abs(tan(a))-SHANK/cos(a)
              for x,_ in mounts.values() for a in limits)
    return dict(post_mm=post,vertical_shank_mm=screw,blank_mm=cell)


def rows():
    mounts,_=hardware()
    yield from cases(mounts)


def cases(mounts):
    for name,rise,wedge in (("original",0,0),("current",2,-2),("spaced",4,-2),
                            ("fixed3",4,-3),("fixed6",4,-6),("up3",4,3),("up6",4,6)):
        yield dict(test=name,rise_mm=rise,wedge_deg=wedge,bias_deg=0,tau_ms="",min_deg=wedge,max_deg=wedge,
                   **screen(mounts,rise,wedge,wedge))
    for bias in (0,6,-6):
        for rise,wedge in ((2,-2),(4,-2),(4,0)):
            for tau in (60,0):
                lo,hi=relative_bounds(bias,wedge,tau)
                yield dict(test="servo60" if tau else "ideal",rise_mm=rise,wedge_deg=wedge,
                           bias_deg=bias,tau_ms=tau,min_deg=lo,max_deg=hi,**screen(mounts,rise,lo,hi))


def emit(f):
    data=list(rows())
    writer=csv.DictWriter(f,list(data[0]),lineterminator="\n")
    writer.writeheader()
    for r in data:
        writer.writerow({k:round(v,6) if isinstance(v,float) else v for k,v in r.items()})


if __name__=="__main__":
    import sys
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path)
    args=parser.parse_args()
    if args.output:
        with args.output.open("x",encoding="ascii",newline="") as f:
            emit(f)
    else:
        emit(sys.stdout)
