"""Generate insulating lower and upper M2.5 shims for PCB2 optical bench trials."""
import argparse
from dataclasses import replace
from math import cos, radians, tan, hypot, sin
from pathlib import Path
import json
import re
from zipfile import ZipFile

from build_mechanical_model import (Vec, Z, cylinder, export_stl, head_interface, check_meshes,
                                    HEAD_CELL_SIZE, HEAD_STANDOFF_HEIGHT, PCB_THICKNESS)

ROOT=Path(__file__).resolve().parents[1]
REVIEW=ROOT/"hardware/PCB/光窗对照试样/wide-review.zip"
FOLDER=ROOT/"hardware/结构/PCB2倾角试样"
RADIUS=2.5
BORE=1.4
SHANK=1.25
RISE=2.0
CELL_X=-1.0
CELL_Y=-1.0
LINER=.8
ANGLE=radians(2)
# Total added stack under one bolt. A constant stack allows a single screw length.
STACK=4.0


def hardware():
    board=head_interface()
    with ZipFile(REVIEW) as z:
        holes=z.read("Drill_NPTH_Through.DRL").decode("ascii")
        probe=json.loads(z.read("FlyingProbeTesting.json"))
    if probe["lengthUnit"]!="mil" or "METRIC,LZ,0000.00000" not in holes:
        raise ValueError("Unexpected manufacturing units")
    coords=[(float(x)-101.6,float(y)-101.6) for x,y in re.findall(r"^X([.0-9]+)Y([.0-9]+)",holes,re.M)]
    if len(coords)!=4 or len(board["mounts"])!=4 or holes.count("T01C2.99999")==0:
        raise ValueError("Expected four 3 mm unplated mounting holes")
    mounts={}
    for ref,x,y,d,plated in board["mounts"]:
        match,=[p for p in coords if hypot(p[0]-x,p[1]-y)<.002]
        if plated or d!=3 or abs(abs(x)-22)>.002 or abs(abs(y)-13)>.002:
            raise ValueError("Unexpected mount")
        mounts[ref]=match
    pins={}
    for _,name,x,y,side,kind,_,_,shape,w,h,*_ in probe["pins"]["rows"]:
        # Circumscribed pad radius, also valid for rotated rectangular pads.
        item=((x-4000)*.0254,(y-4000)*.0254,.0127*(w if shape=="C" and w==h else hypot(w,h)),side,kind)
        if item!=pins.setdefault(name,item):
            raise ValueError("Inconsistent duplicate "+name)
    if len(pins)!=389:
        raise ValueError("PCB2 pin count changed")
    return mounts,pins


def under(x,angle=ANGLE,rise=RISE):
    # Plane through board centre, pivot at mid-thickness, negative pitch at D1.
    return rise - x*tan(angle) - PCB_THICKNESS*.5*(1/cos(angle)-1)


def above(x,angle=ANGLE):
    return STACK-under(x,angle)-PCB_THICKNESS*(1/cos(angle)-1)


def washer(name,height,angle):
    p=cylinder(name,"Outer head","spacer",Vec(0,0,height*.5),Z,RADIUS,height,bore=BORE)
    vertices=[]
    for v in p.vertices:
        # Locate the thin side with a flat, preserving ring triangulation by
        # using the chord between two existing vertices on the outer ring.
        x=min(v.x,RADIUS*cos(radians(36))) if angle else v.x
        vertices.append(Vec(x,v.y,0 if v.z<height/2 else height-x*tan(angle)))
    result=replace(p,vertices=vertices)
    check_meshes([result])
    return result


def parts():
    return {"thin":washer("D1 lower or D5 upper",under(22),ANGLE),
            "thick":washer("D5 lower or D1 upper",under(-22),ANGLE),
            "flat":washer("2 mm level comparison",RISE,0)}


def screen(angle=ANGLE,rise=RISE):
    mounts,pins=hardware()
    if not 0<=angle<=radians(3) or not 0<=rise<=4:
        raise ValueError("Only the small-angle fixture geometry is supported")
    cells=[]
    holes={}
    for ref,(x,y) in mounts.items():
        # A vertical shank in a tilted cylindrical hole. Bound the centre
        # offset at both board faces plus the elliptical shank projection.
        offset=abs(x)*(1/cos(angle)-1)+PCB_THICKNESS*.5*tan(angle)
        free=1.499995-offset-SHANK/cos(angle)
        gap,name=min((hypot(px-x,py-y)-r-RADIUS/cos(angle)-offset,n)
                     for n,(px,py,r,*_) in pins.items())
        if min(gap,free)<=0:
            raise ValueError("Mount interferes with screw or pad")
        holes[ref]=dict(x=x,y=y,under=under(x,angle,rise),shank_margin=free,
                        nearest_pin=name,pad_margin=gap)
    left,right=CELL_X-HEAD_CELL_SIZE[0]/2,CELL_X+HEAD_CELL_SIZE[0]/2
    low,high=CELL_Y-HEAD_CELL_SIZE[1]/2,CELL_Y+HEAD_CELL_SIZE[1]/2
    def room(x):
        return HEAD_STANDOFF_HEIGHT+under(x,angle,rise)-LINER-HEAD_CELL_SIZE[2]
    for name,(px,py,r,side,kind) in pins.items():
        if not (side=="B" or kind=="DIP"):
            continue
        # Conservative planar envelope of board-side solder, no assumed tail trim.
        x=px*cos(angle)-PCB_THICKNESS*.5*sin(angle)
        if hypot(max(0,left-x,x-right),max(0,low-py,py-high))<=r:
            cells.append(dict(pin=name,space=room(min(x+r,right)),x=x,y=py))
    return dict(mounts=holes,cell_min=room(right),pin_envelopes=cells)


def sheet():
    from draw_window_comparison import SHAPES, checked_outline, contour
    mounts,pins=hardware()
    with ZipFile(REVIEW) as z:
        pts,_=checked_outline(z,contour(*SHAPES["wide"]))
    s=['<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297">',
       '<title>PCB2 断电试装检查</title><g font-family="Microsoft YaHei, sans-serif" fill="#123249">']
    def label(x,y,t,h=3.5,bold=False):
        s.append(f'<text x="{x}" y="{y}" font-size="{h}" font-weight="{700 if bold else 400}">{t}</text>')
    def polygon(points,color):
        coords=" ".join(f"{x:.4f},{y:.4f}" for x,y in points)
        s.append(f'<polygon points="{coords}" fill="{color}" stroke="#123249" stroke-width=".22"/>')
    def padgroup(x0,y0,scale):
        for name,(x,y,r,*_) in pins.items():
            if name.startswith(("J1_","J201_")):
                color="#ac3806" if name.startswith("J201") else "#675791"
                s.append(f'<circle cx="{x0-y*scale}" cy="{y0-x*scale}" r="{r*scale}" fill="none" stroke="{color}" stroke-width=".35"/>')
    label(15,18,"硅基彼岸   /   PCB2 头部断电试装",6,True)
    label(15,27,"A4 纵向，实际尺寸 100% 打印。关闭缩放及页眉页脚。用绝缘假块代替电池。")
    label(15,40,"01   元件面朝上   /   原高俯视 1∶1",4.4,True)
    label(111,40,"02   J201 局部   /   放大 5 倍",4.4,True)
    polygon([(56-y,86-x) for x,y in pts],"#f4f8fa")
    s.append('<rect x="46" y="69" width="22" height="36" fill="#a4dacf" stroke="#137463" stroke-width=".2"/>')
    for x in (-7.5,6.5):
        s.append(f'<rect x="42.5" y="{86-x-4}" width="29" height="8" fill="#f3bf67" opacity=".7"/>')
        for y in (-13.5,11.5):
            s.append(f'<rect x="{56-y-1.1}" y="{86-x-4.75}" width="2.2" height="9.5" fill="none" stroke="#9c5817" stroke-width=".22"/>')
    padgroup(56,86,1)
    for ref,(x,y) in mounts.items():
        s.append(f'<circle cx="{56-y}" cy="{86-x}" r="1.5" fill="white" stroke="#123249" stroke-width=".2"/>')
        label(56-y-3.9,86-x+(-3 if x>0 else 5.5),ref,2.7)
    label(49,46,"↑ D1 前",3.3,True)
    label(51,123,"D5 后",3)
    label(51,67,"J1 留空",2.9)
    s.append('<g transform="translate(111 49)"><rect width="84" height="53" fill="#f4f8fa"/>'
             '<rect x="30" width="54" height="53" fill="#a4dacf"/>'
             '<rect x="12.5" y="2.5" width="71.5" height="40" fill="#f3bf67" opacity=".65"/>'
             '<rect x="17" width="11" height="46.25" fill="none" stroke="#9c5817" stroke-width=".3"/>'
             '<path d="M30 0V53" stroke="#137463" stroke-width=".45"/>')
    # Project the same manufacturing coordinates as in the 1:1 view.
    for n in ("J201_1","J201_2"):
        x,y,r,*_=pins[n]
        cx,cy=80-y*5,55-x*5
        s.append(f'<circle cx="{cx}" cy="{cy}" r="{5*r}" stroke="#ac3806" stroke-width=".6" fill="none"/>'
                 f'<rect x="{cx-1.6}" y="{cy-1.6}" width="3.2" height="3.2" fill="#ac3806"/>')
    label(35,11,"绿色竖线为假块边缘",3.4,True)
    label(35,28,"方针距边约 0.28 mm")
    label(35,41,"焊盘跨边约 0.25 mm")
    s.append('</g>')
    label(111,110,"检查两根针脚、焊锡和绑带转角。")
    label(111,117,"方针按 0.64 mm 估算，未含偏移。")
    label(111,124,"圆圈为焊盘外包络，非实际焊点。")
    label(15,135,"青色为 36 × 22 mm 假块投影，橙色为两条 8 mm 绑带的示意路径。紫色 J1 不装排针。",3.3)
    label(15,151,"03   板心抬高 2 mm，朝 D1 下倾 2°   /   侧面示意，厚度放大",4.3,True)
    label(19,162,"后  MH2 / MH4",3.6,True)
    label(147,162,"前  MH1 / MH3",3.6,True)
    polygon([(28,175),(182,185),(182,192),(28,182)],"#a4dacf")
    for x in (44,166):
        def top(t):
            return 175+(t-28)*10/154
        for i,j in ((169,0),(0,198)):
            polygon([(a,b or top(a)+(7 if j else 0)) for a,b in
                     [(x-9,i),(x+9,i),(x+9,j),(x-9,j)]],"#f3bf67")
        s.append(f'<path d="M{x} 166V201" stroke="#123249" stroke-width=".45" stroke-dasharray="2 1"/>')
    for x,y,t in ((56,174,"上薄"),(56,194,"下厚"),(146,177,"上厚"),(146,197,"下薄"),(97,186,"PCB2")):
        label(x,y,t,3.5,True)
    label(15,211,"斜面贴板。下垫片的小平切边朝前，上垫片的小平切边朝后。水平对照用 8 片平垫。")
    label(15,221,"04   断电检查记录   /   单位 mm",4.3,True)
    for i,t in enumerate(("假块厚度 ______   衬垫 ______   束紧后总高 ______",
                          "J201 最大突出 ______   最小剩余间隙 ______",
                          "前后高度差 ______   螺钉有效旋合 ______",
                          "轻推至各侧极限。若有擦碰、压痕、翘曲或余量不足，停止装配。")):
        label(15,231+i*8,t,3.3)
    s.append('<path d="M15 267v4m0 -2h50m0 -2v4 M190 224h4m-2 0v50m-2 0h4" stroke="#123249" stroke-width=".25"/>')
    label(70,270,"横竖标尺均为 50 mm，核对后再比尺寸。",3.3)
    label(15,282,"试装纸样  /  仅用于定位和记录，不用于制板或切削。",3.3)
    return "\n".join(s+["</g></svg>"])+"\n"


def generate(folder):
    folder.mkdir(parents=True,exist_ok=True)
    report={"flat-original":screen(0,0),"flat-raised":screen(0,RISE),"down-2":screen()}
    (folder/"PCB2-fit-A4.svg").write_text(sheet(),encoding="utf-8",newline="\n")
    solids=parts()
    report["pieces"]={}
    for name,p in solids.items():
        export_stl(p,folder/(name+".stl"))
        report["pieces"][name]=dict(min_top=min(v.z for v in p.vertices if v.z>0),max_top=p.bounds()[2][1])
    (folder/"geometry.json").write_text(json.dumps(report,indent=2)+"\n",encoding="ascii",newline="\n")
    return report


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    args=p.parse_args()
    if args.folder.exists():
        p.error("Choose a new output directory")
    result=generate(args.folder)
    print(result["pieces"])
    for name in ("flat-original","flat-raised","down-2"):
        r=result[name]
        print(name,r["cell_min"],[(pad["pin"],round(pad["space"],3)) for pad in r["pin_envelopes"]])
