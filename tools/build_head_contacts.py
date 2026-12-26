"""Removable underside test contacts on the unpopulated J201, PCB2 wide trial."""
import argparse
import csv
import json
from math import hypot,isfinite
from pathlib import Path
import re
from zipfile import ZipFile

from build_mechanical_model import (Vec,Z,cylinder,solid_boxes,check_meshes,export_stl,export_glb,
                                    head_interface,drilled_head_pcb,PCB_THICKNESS)
from build_pitch_washers import ROOT,REVIEW,hardware
from export_first_article_bom import d1_analog_rows,save_csv,DETAIL_COLUMNS

FOLDER=ROOT/"hardware/结构/PCB2台架供电夹具"
BOM=ROOT/"hardware/BOM"
NETS={"J201_1":"V3V3_D","J201_2":"GND","J202_1":"V3V3_D","J202_3":"GND",
      "R201_1":"V3V3_D","R201_2":"V3V3_A","J1_1":"V3V3_A","J1_2":"GND",
      "J301_1":"NET_11","J301_2":"GND","Q301_3":"NET_11","Q301_2":"BAT_1S",
      "U301_5":"BAT_1S","U301_1":"NET_1","U301_10":"NET_1","R301_1":"NET_1","R301_2":"V3V3_D"}
CENTRES={"J201_1":(5.25,10.60),"J201_2":(2.75,10.60)}
PAD=.85
HOLE=.50
TIP=.65
BARREL=.51
GUIDE=.55


def check_nets(probe,drill):
    if probe["lengthUnit"]!="mil" or "METRIC,LZ,0000.00000" not in drill:
        raise ValueError("Wrong units")
    fields=probe["pins"]["fields"]
    if fields[1:7]!=["PIN_NAME","PIN_X","PIN_Y","LAYER","PIN_TYPE","NET_NAME"]:
        raise ValueError("Pin format changed")
    tool,=re.findall(r"^(T[0-9]+)C1[.]00000$",drill,re.M)
    block=drill.split("\n"+tool+"\n")[1].split("\nT")[0]
    holes=[(float(x)-101.6,float(y)-101.6) for x,y in re.findall(r"^X([.0-9]+)Y([.0-9]+)",block,re.M)]
    found={}
    for row in probe["pins"]["rows"]:
        name=row[1]
        if name not in NETS:
            continue
        if row[6]!=NETS[name] or row[1:]!=found.setdefault(name,row[1:]):
            raise ValueError("Net or duplicate mismatch "+name)
        if name in CENTRES:
            x,y=CENTRES[name]
            if (row[4:6]!=["T","DIP"] or row[8]!="C"
                or hypot((row[2]-4000)*.0254-x,(row[3]-4000)*.0254-y)>.002
                or any(abs(a*.0127-b)>.002 for a,b in zip(row[9:13],(PAD,PAD,HOLE,HOLE)))
                or sum(hypot(px-x,py-y)<.002 for px,py in holes)!=1):
                raise ValueError("Pad or drill mismatch "+name)
    if set(found)!=set(NETS):
        raise ValueError("Power pin missing")


def verify_board():
    with ZipFile(REVIEW) as z:
        check_nets(json.loads(z.read("FlyingProbeTesting.json")),z.read("Drill_PTH_Through.DRL").decode("ascii"))
    mounts,pins=hardware()
    other={k:v for k,v in pins.items() if v[3]=="B" or v[4]=="DIP"}
    pads=min((hypot(x-a,y-b)-r-TIP,k) for x,y in CENTRES.values()
             for k,(a,b,r,*_) in other.items() if k not in CENTRES)
    posts=min((hypot(x-a,y-b)-r-2.5*2**.5,k) for x,y in mounts.values() for k,(a,b,r,*_) in other.items())
    if pads[0]<3 or posts[0]<1:
        raise ValueError("Recheck fixture keepouts")
    return {"net_checks":NETS,"probe_xy_mm":CENTRES,"tip_edge_margin_mm":round(min(TIP-HOLE,PAD-TIP),3),
            "guide_clearance_per_side_mm":round(GUIDE-BARREL,3),"other_pad_margin_mm":pads,
            "post_pad_margin_mm":posts,"underside_mm":2.6}


def alignment(dx,dy,error,tip_diameter,pad_diameter,hole_diameter):
    """Measured radial budget using a circular contact ring, in millimetres."""
    if not all(map(isfinite,(dx,dy,error,tip_diameter,pad_diameter,hole_diameter))) or not (
            error>0 and 0<hole_diameter<pad_diameter and tip_diameter>0):
        raise ValueError("Use finite measured diameters and positive uncertainty")
    offset=hypot(dx,dy)+error
    inner=(tip_diameter-hole_diameter)/2-offset
    outer=(pad_diameter-tip_diameter)/2-offset
    return dict(inner_mm=round(inner,6),outer_mm=round(outer,6),within_ring=min(inner,outer)>1e-6)


def check_contacts(path):
    fields=["pin","dx_mm","dy_mm","error_mm","contact_diameter_mm","exposed_pad_mm","hole_mm"]
    results={}
    with path.open(encoding="utf-8-sig",newline="") as f:
        rows=csv.reader(f)
        if next(rows,None)!=fields:
            raise ValueError("Use the supplied measurement template")
        for line in rows:
            if len(line)!=len(fields) or line[0] not in CENTRES or line[0] in results:
                raise ValueError("Expected one record per pin")
            results[line[0]]=alignment(*map(float,line[1:]))
    if results.keys()!=CENTRES.keys():
        raise ValueError("Measure both pins")
    return results


def fixture():
    # PCB underside is z=0. The four corner bosses are the only contact surfaces.
    deck=(-8.6,-2.6)
    blank=[((-26,26),(7,17),deck),((-26,-18),(-17,12),deck),((18,26),(-17,12),deck)]
    cuts=[((24,27),(7.5,9.5),(-9,1))]  # marker toward +X, on the J201-1 side
    view=[]
    for ref,x,y,d,_ in head_interface()["mounts"]:
        blank.append(((x-2.5,x+2.5),(y-2.5,y+2.5),(-2.6,0)))
        h=1.5
        cuts.append(((x-h,x+h),(y-h,y+h),(-9,1)))
    for name,(x,y) in CENTRES.items():
        cuts.append(((x-GUIDE,x+GUIDE),(y-GUIDE,y+GUIDE),(-9,1)))
        mat="magnets" if name=="J201_1" else "rubber"
        view.extend([cylinder(name+" pad","PCB2","pulley",Vec(x,y,-.015),Z,PAD,.03,bore=HOLE),
                     cylinder(name+" tip envelope","Bench",mat,Vec(x,y,-.78),Z,TIP,1.5),
                     cylinder(name+" stem envelope","Bench","metal",Vec(x,y,-2.065),Z,.37,1.07),
                     cylinder(name+" barrel","Bench",mat,Vec(x,y,-8.85),Z,BARREL,12.5)])
    body,_=solid_boxes("J201 guide","Bench",blank,cuts)
    pcb=drilled_head_pcb(PCB_THICKNESS/2,head_interface())
    check_meshes([body,pcb,*view])
    return body,[body,pcb,*view]


def shopping():
    with (BOM/"四板按位号装配.csv").open(encoding="utf-8-sig",newline="") as f:
        reader=csv.reader(f)
        if tuple(next(reader))!=DETAIL_COLUMNS:
            raise ValueError("Unexpected BOM format")
        lines=list(d1_analog_rows(list(reader)))
    if [(s,n) for s,_,_,n,refs,_ in lines if "J201" in refs.split("、")]!=[("C158012",1)]:
        raise ValueError("Review connector substitution")
    selected=[row for row in lines if row[4]!="J201"]
    if sum(row[3] for row in selected)!=21:
        raise ValueError("Recheck analog population")
    return selected


def generate(folder):
    spec=verify_board()
    body,view=fixture()
    rows=shopping()
    folder.mkdir(parents=True,exist_ok=True)
    export_stl(body,folder/"J201-guide.stl")
    export_glb(view,folder/"J201-fit.glb")
    (folder/"contact.json").write_text(json.dumps(spec,indent=2)+"\n",encoding="ascii",newline="\n")
    save_csv(folder/"PCB2单路免焊座.csv",("立创料号","厂商型号","值","数量","位号","料号查询"),rows)
    save_csv(folder/"定位实测模板.csv",("pin","dx_mm","dy_mm","error_mm","contact_diameter_mm","exposed_pad_mm","hole_mm"),
             [(pin,"","","","","","") for pin in CENTRES])
    return spec


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("out",type=Path,nargs="?")
    cli.add_argument("--check",type=Path)
    args=cli.parse_args()
    if args.check:
        if args.out:
            cli.error("Choose generation or measurement mode")
        try:
            result=check_contacts(args.check)
        except (ValueError,OSError) as exc:
            cli.error(str(exc))
        print(json.dumps(result,indent=2))
        raise SystemExit(int(not all(r["within_ring"] for r in result.values())))
    if not args.out or args.out.exists():
        cli.error("Choose an unused output directory")
    print(generate(args.out))
