"""Check exact condition coverage before comparing pairs. No extrapolation to hardware."""
import csv
from statistics import median
from compare_fixed_pitch import ROOT, plan, screen_orders
from report_terminal_steering import key, describe, records, completed
from report_edge_level import paired


def cases(kind):
    expected=set()
    for angle,rise,layouts,step,radius,orders,phase,*extra in plan(kind):
        mode=extra[0] if len(extra)==1 else "fixed"
        env=tuple(extra) if len(extra)==4 else (0,5,2,.025)
        for layout in layouts:
            for order in orders.split(","):
                expected.add((angle,rise,layouts,step,layout,order,phase,radius,mode,env))
    groups={}
    with (ROOT/"test"/f"fixed-pitch-{kind}.csv").open(encoding="ascii") as f:
        for r in csv.DictReader(f):
            env=(int(r["bias_deg"]),int(r.get("wave_deg",5)),int(r.get("wave_hz",2)),float(r.get("shell_retention",.025)))
            angle=int(r["pitch_deg"])
            token=(angle,int(r["rise_mm"]),r["layouts"],int(r["scan_step_ns"]),*key(r),r["mode"],env)
            if token not in expected:
                raise ValueError(f"Duplicate or unexpected case {token}")
            expected.remove(token)
            expected_fields=dict(profile="arc-10",edge="wide-cut",shadow_retained="0",mount_deg="0",
                                 configured_deg="0",emitter_mm="15",dwell_ms="35",frame_ms="4",jitter_ms="1")
            if any(r[k]!=v for k,v in expected_fields.items()) or completed(r)!=(r["triggers"]=="5"):
                raise ValueError(f"Settings or completion mismatch {token}")
            groups.setdefault((env,int(r["radius_mm"])),{}).setdefault(
                r["mode"] if kind=="level" else angle,{})[key(r)]=r
    if expected:
        raise ValueError(f"Missing {len(expected)} cases")
    return groups


def original(radius):
    return {key(r):r for kind in ("confirm","phase","unseen") for r in records(kind)
            if r["profile"]=="arc-10" and int(r["radius_mm"])==radius}


def compare(a,b):
    d=paired(a,b)
    d["time_ms"]=median(int(b[k]["time_ms"])-int(a[k]["time_ms"]) for k in a
                        if completed(a[k]) and completed(b[k]))
    return d


if __name__=="__main__":
    for kind in ("screen","full","normal","stress","level"):
        for (env,radius),g in cases(kind).items():
            print(kind,env,radius)
            if kind in ("full","normal"):
                g["original"]=original(radius)
            for tag,data in g.items():
                print(tag,describe(data))
            if kind=="screen":
                continue
            a,b=(g["fixed"],g["level"]) if kind=="level" else (g[0],g[-2])
            print("matched",compare(a,b))
            if "original" in g:
                print("original",compare(g["original"],b))
            if kind=="full":
                screened=screen_orders().split(",")
                def outside(data):
                    return {k:v for k,v in data.items() if k[1] not in screened}
                print("other orders",compare(outside(a),outside(b)),compare(outside(g["original"]),outside(b)))
