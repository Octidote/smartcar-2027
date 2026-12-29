"""Four A4 bench sheets. Drawing coordinates are in millimetres, y down the page."""
from io import BytesIO
from math import cos, hypot, radians, sin
import os
from pathlib import Path
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas

INK="#153735"
MUTED="#4B6865"
LINE="#C5D5CF"
MINT="#E8F4ED"
TEAL="#006B5C"
BLUE="#2C518E"
ORANGE="#AD431E"
GOLD="#945909"
PALE="#FFF1DC"
WHITE="#FFFFFF"
GRAY="#B5C8C1"
BG="#F5F8F6"


def make_card(data):
    fonts=Path(os.environ.get("WINDIR","C:/Windows"))/"Fonts"
    pdfmetrics.registerFont(TTFont("BenchRegular",str(fonts/"msyh.ttc"),subfontIndex=0))
    pdfmetrics.registerFont(TTFont("BenchBold",str(fonts/"msyhbd.ttc"),subfontIndex=0))
    out=BytesIO()
    c=Canvas(out,pagesize=A4,pageCompression=1,invariant=1)
    c.setTitle("PCB2 首件卡 | 硅基彼岸")
    c.setAuthor("温州大学 · 硅基彼岸")
    c.setSubject("D1 单路光电初筛、分步装配与球壳相对响应记录")
    pads={f"{p['ref']}_{p['pin']}":p for p in data["pads"]}
    stages=[{p["ref"] for p in data["parts"] if p["group"]==n} for n in range(4)]
    def Y(y):return A4[1]-y*mm
    def fill(x):c.setFillColor(HexColor(x))
    def stroke(x,w):c.setStrokeColor(HexColor(x));c.setLineWidth(w*mm)
    def box(x,y,w,h,bg=BG,br=None,r=2):
        if bg:fill(bg)
        if br:stroke(br,.24)
        c.roundRect(x*mm,Y(y+h),w*mm,h*mm,r*mm,fill=int(bool(bg)),stroke=int(bool(br)))
    def line(x1,y1,x2,y2,color=LINE,w=.24):
        stroke(color,w);c.line(x1*mm,Y(y1),x2*mm,Y(y2))
    def dot(x,y,r,bg=TEAL,br=None):
        if bg:fill(bg)
        if br:stroke(br,.24)
        c.circle(x*mm,Y(y),r*mm,fill=int(bool(bg)),stroke=int(bool(br)))
    def txt(x,y,t,size=9,color=INK,b=False,align="l",width=None):
        face="BenchBold" if b else "BenchRegular"
        c.setFont(face,size);fill(color)
        l=pdfmetrics.stringWidth(t,face,size)/mm
        if width is not None and l>width+.05:
            raise ValueError(f"Text exceeds {width:.1f} mm ({l:.2f}): {t}")
        start=x if align=="l" else x-l/2 if align=="c" else x-l
        if start<8 or start+l>202:raise ValueError(f"Outside safe printing area {t}")
        c.drawString(start*mm,Y(y),t)
    def head(page,title,subtitle):
        txt(14,14,"温州大学    /    硅基彼岸                             珠走玉盘    ·    原版 PCB2",8.7,TEAL,True)
        txt(196,14,f"首件卡     {page:02}  /  04",8.7,TEAL,True,"r")
        line(14,18,196,18,TEAL,.56)
        txt(14,29,title,20,INK,True)
        txt(14,36.5,subtitle,9.2,MUTED,width=182)
        line(14,280,196,280)
        txt(14,285.5,"本地制板核对件    "+data["revision"][:16]+"     /     顶面视图，先与实物逐项确认",7.5,MUTED)
        txt(196,285.5,"仅限静止台架    ·    未作实测",7.5,MUTED,True,"r")
    def section(x,y,title):
        box(x,y-4,1.7,5,TEAL,r=.5);txt(x+4.2,y,title,11.2,INK,True)
    def tick(x,y,t,w=165,size=9):
        box(x,y-3.0,3.2,3.2,WHITE,MUTED,.45)
        txt(x+5.3,y,t,size,INK,width=w-5.3)
    def board(x,y,w,h,center,scale,selected,target,back=BG):
        if back:box(x,y,w,h,back,LINE,2)
        ox=x+w/2-center[0]*scale;oy=y+h/2+center[1]*scale
        def xy(a,b):return ox+a*scale,oy-b*scale
        c.saveState();path=c.beginPath()
        path.roundRect(x*mm,Y(y+h),w*mm,h*mm,2*mm)
        c.clipPath(path,stroke=0,fill=0)
        path=c.beginPath()
        for i,(a,b) in enumerate(data["outline"]):
            ax,ay=xy(a,b)
            (path.lineTo if i else path.moveTo)(ax*mm,Y(ay))
        path.close();fill(WHITE);stroke(MUTED,.25)
        c.drawPath(path,fill=1,stroke=1)
        for _,a,b,d,_ in data["mounts"]:
            ax,ay=xy(a,b);dot(ax,ay,d*scale/2,"#E0E9E4",MUTED)
        for key,p in pads.items():
            ax,ay=xy(p["x"],p["y"])
            if ax<x-2*scale or ax>x+w+2*scale or ay<y-2*scale or ay>y+h+2*scale:continue
            color=ORANGE if key in target else TEAL if p["ref"] in selected else BLUE if (
                p["ref"]=="J201" or (p["ref"]=="J1" and p["pin"]<4)) else GRAY
            c.saveState();c.translate(ax*mm,Y(ay));c.rotate(p["a"])
            sw,sh=p["w"]*scale*mm,p["h"]*scale*mm
            radius=min(sw,sh)/2 if p["shape"]!="R" else 0
            fill(color);c.roundRect(-sw/2,-sh/2,sw,sh,radius,fill=1,stroke=0)
            if p["drill"]:
                fill(WHITE);c.circle(0,0,p["drill"]*scale*mm/2,fill=1,stroke=0)
            c.restoreState()
        c.restoreState()
        def loc(key):return xy(pads[key]["x"],pads[key]["y"])
        loc.scale=scale
        return loc
    def pin_label(loc,key,mark,clr=WHITE,sz=7.3):
        x,y=loc(key);txt(x,y+sz*.119,mark,sz,clr,True,"c")
    def leader(loc,key,x,y,t,right=False,color=INK,sz=8.4):
        xx,yy=loc(key)
        w=pdfmetrics.stringWidth(t,"BenchBold",sz)/mm
        end=x-w-1 if right else x+w+1
        dx,dy=end-xx,y-1.1-yy
        gap=0 if loc.scale==1 else (3.9 if key.startswith("J") else 1.12)
        d=hypot(dx,dy) or 1
        line(xx+gap*dx/d,yy+gap*dy/d,end,y-1.1,color,.29)
        if not gap:dot(xx,yy,.54,color)
        box(x-w-.6 if right else x-.6,y-3.6,w+1.2,4.7,WHITE,r=.5)
        txt(x,y,t,sz,color,True,"r" if right else "l")
    def scale50(x,y):
        line(x,y,x+50,y,INK,.36)
        for i in range(11):
            dx=x+i*5;line(dx,y,dx,y-(3 if i%2==0 else 1.6),INK,.27)
        txt(x+25,y+4.4,"打印后量此线，须为 50 mm",7.7,MUTED,False,"c")
    # 1 / Top and supply
    head(1,"第一块只焊 4 件","取一片裸板，顶面朝上。找到 J1 竖排最下方的方焊盘，让 D1 光窗朝右。余板先收好。")
    section(14,46,"按实物找方向")
    section(108,46,"A 组  /  焊好一件勾一件")
    loc=board(14,50,88,86,(0,0),1,stages[0],{"J201_1","J1_2","R1_1","D1_2"})
    leader(loc,"J201_1",85,63,"J201",True,BLUE)
    leader(loc,"R201_1",23,68,"R201",False,TEAL)
    leader(loc,"C5_1",97,77,"C5",True,TEAL)
    leader(loc,"D1_2",101,88,"D1",True,ORANGE)
    leader(loc,"R1_1",98,110,"R1",True,TEAL)
    leader(loc,"J1_1",74,125,"J1 方焊盘",True,BLUE)
    txt(16,133,"1 ∶ 1",8.2,MUTED,True)
    for i,(name,value,code) in enumerate([
        ("R201","0 Ω   /   0603","C21189"),("C5","100 nF   /   0603","C14663"),
        ("R1","10 kΩ   /   0603","C98220"),("D1","VEMD10940F","C3211032")]):
        y=56+i*10
        tick(109,y,name,23,9.8)
        txt(130,y,value,9.2,INK,True)
        txt(196,y,code,8.3,MUTED,False,"r")
        line(109,y+3.2,196,y+3.2)
    txt(109,96,"另备两根固定绝缘线，或可靠供电夹具。",8.7,width=87)
    txt(109,102,"本批全部插座留空，J201 只接线。",8.7,width=87)
    box(108,107,88,16.6,PALE)
    txt(112,113.5,"J201 左地右正，两个孔都是圆的。",9.1,GOLD,True,width=80)
    txt(112,119.2,"先断电确认，不能靠线色或方孔认正极。",8.3,GOLD,width=80)
    scale50(127,131.4)
    section(14,146,"电源  /  J201 与 R201")
    section(108,146,"光窗  /  D1 与 R1")
    p=board(14,150,88,53,(2.2,9.45),6,stages[0],{"J201_1"})
    for k,t in [("J201_1","1"),("J201_2","2")]:pin_label(p,k,t,INK,9)
    leader(p,"J201_2",44,159,"GND",False,BLUE)
    leader(p,"J201_1",96,159,"3.3 V",True,ORANGE)
    leader(p,"R201_1",18,174,"R201",False,TEAL)
    txt(18,199,"6 倍",7.8,MUTED,True)
    p=board(108,150,88,53,(33.1,-.1),4.65,stages[0],{"D1_2","R1_1"})
    for k in ("D1_1","D1_2","D1_3","R1_1","R1_2","C5_1","C5_2"):pin_label(p,k,k[-1],WHITE,6.8)
    leader(p,"D1_2",193,164,"阴极",True,ORANGE)
    leader(p,"D1_1",193,190,"阳极",True,TEAL)
    leader(p,"C5_2",111,155,"C5",False,TEAL)
    leader(p,"R1_1",112,193,"R1 · PD0",False,ORANGE)
    txt(191,177,"板外 →",7.7,MUTED,True,"r")
    txt(14,209,"R201 接通两路 3.3 V。R301 和电池支路留空。",8.45,MUTED,width=88)
    txt(108,209,"光窗朝板外，3 脚仅固定。R1 上端测 PD0。",8.45,MUTED,width=88)
    section(14,220,"接线之前，关闭电源输出")
    tick(14,229,"确认板径约 76 mm、四个安装孔、八个光窗。检查 D1 方向、焊点和线头，排除锡桥。",182)
    tick(14,237,"通断挡核对 J201-2 到 J1-2，J201-1 经 R201 到 J1-1 均连通。J1-1 与地无持续短路。",182)
    tick(14,245,"确认 D1-1 到 R1 上端、D1-2 到 J1-1 连通，R1 下端接地。固定引线，防止探针滑动。",182)
    box(14,251,182,23,MINT)
    txt(18,258,"只从 J201 接限流稳压 3.3 V，禁止用 5 V 或电池。上电后先查 J1-1 电压。",9.6,TEAL,True)
    txt(18,265,"确认仪器共地安全，10× 直流耦合，地线只接 J1-2。限流、发热、接反或接触不稳，立即关输出。",8.6,INK,width=174)
    txt(18,271,"打印选 A4、实际大小或 100%，不要缩放。 第 2 页查孔序，第 3 页记录，第 4 页对准。",8.5,MUTED)
    c.showPage()
    # 2 / Measure points and optional additions
    head(2,"测点与后补顺序","先测 A。能分辨裸光时去第 3 页做对照。需要放大或验证单路电路时，才按 B、C 组补焊。")
    section(14,46,"J1 测量孔")
    section(84,46,"先分清测点")
    j=board(14,50,63,67,(16,-7.35),5,[],{"J1_2"})
    for k,t in (("J1_3","3"),("J1_2","2"),("J1_1","1")):pin_label(j,k,t,INK,9.1)
    for k,t,col in (("J1_3","ADC0",BLUE),("J1_2","GND",ORANGE),("J1_1","电源",BLUE)):
        _,yy=j(k);leader(j,k,74,yy+1.1,t,True,col)
    leader(j,"R301_1",17,110,"R301 空",False,MUTED,7.4)
    for i,(name,info,desc) in enumerate((
        ("A   /   R1 上端","PD0","无 1.65 V 偏置要求。J1-3 此时无有效输出。"),
        ("B   /   C42 左端","REF165","确认约 1.65 V、无明显振荡，合格后再焊 C。"),
        ("C   /   J1 第 3 孔","ADC0","先查暗态基准和削顶，再量 40 kHz 载波。"))):
        top=50+i*23.3
        box(84,top,112,20,MINT if not i else BG)
        txt(88,top+7,name,9.7,INK,True);txt(192,top+7,info,9.7,TEAL,True,"r")
        txt(88,top+14.7,desc,8.8,MUTED,width=104)
    txt(14,124,"从方焊盘往上数，J1-1 测模拟电源。仅作测点，不从这里反向供电。切换测点前关闭输出。",8.9,MUTED)
    section(14,136,"B 组  /  再加 9 件")
    section(108,136,"C 组  /  再加 8 件")
    p=board(14,140,88,52,(5.45,3.2),4.35,stages[1],{"U9_1","C42_1"})
    q=board(108,140,88,52,(29.25,0),4.35,stages[2],{"U1_1"})
    for loc,ref in ((p,"U9"),(q,"U1")):
        for i in range(1,6):pin_label(loc,f"{ref}_{i}",str(i),WHITE,5.2)
    for k,t,x,y,r,col in [
        ("U9_1","U9",19,185,False,ORANGE),("C42_1","C42",78,189,True,ORANGE),
        ("R33_1","R33",18,151,False,TEAL),("R34_1","R34",40,145,False,TEAL),
        ("C41_1","C41",58,146,False,TEAL),("C43_2","C43",98,165,True,TEAL),
        ("C44_2","C44",98,146,True,TEAL),("C45_2","C45",99,184,True,TEAL),
        ("R35_1","R35",47,189,False,TEAL)]:
        leader(p,k,x,y,t,r,col,7.3)
    for k,t,x,y,r,col in [
        ("U1_1","U1",117,153,False,ORANGE),("R4_1","R4",112,176,False,TEAL),
        ("R2_2","R2",149,189,False,TEAL),("R3_2","R3",172,184,True,TEAL),
        ("C1_1","C1",160,148,True,TEAL),("C2_1","C2",181,149,True,TEAL),
        ("C3_1","C3",133,145,False,TEAL)]:
        leader(q,k,x,y,t,r,col,7.3)
    txt(14,199,"U9 的 1 脚在左下，三脚一排朝下。",8.9,ORANGE,True)
    txt(108,199,"U1 的 1 脚在左上，三脚一排朝左。",8.9,ORANGE,True)
    lists=[["R33、R34    10 kΩ       /       R35    22 Ω","C41、C44、C45    100 nF    0603",
            "C42、C43    10 µF    0805","U9    TSV771ILT    SOT-23-5"],
           ["R2   2 kΩ     /     R3   44.2 kΩ     /     R4   680 Ω","C1、C3    470 pF    C0G    /    C2    22 nF",
            "C4    4.7 nF    0805    板心左下，图外","U1    TSV771ILT    SOT-23-5"]]
    for i,names in enumerate(lists):
        for a,name in enumerate(names):tick(14+i*94,209+a*8.3,name,88,8.55)
    box(14,241,182,32,PALE)
    txt(18,248,"A + B + C 合计 21 件。J201 座会盖到 R201 焊盘，暂不装任何插座。",9.7,GOLD,True)
    txt(18,255,"C4 在板心左 11.23 mm、下 11.68 mm。用离线助手点选位号。补焊时仍留空主控、无线与电池支路。",8.5,INK,width=174)
    txt(18,262,"每次断电补焊后都复查短路。J1-1 记录 ________ V，C42 左端 ________ V，暗态 J1-3 ________ V。",8.55,INK,width=174)
    txt(18,269,"器件方向核对    Vishay VEMD10940F 第 4 页    /    ST TSV771ILT 引脚图    /    首件助手逐脚图",8.2,MUTED)
    c.showPage()
    # 3 / Optical path and write-in log
    head(3,"球外直射与三轮对照","按答疑第 71 条把光电管放在球外。先测同高裸光，按球壳不透光设计。穿壳信号只用于查杂光。")
    section(14,46,"选做  /  水平板与完整空壳尺寸示例")
    box(14,50,86,74,BG,LINE)
    s=.182;cx=40;yy=118
    def coord(x,z):return cx+x*s,yy-z*s
    dot(*coord(0,120),120*s,"#C1DCCE",TEAL)
    dot(*coord(0,120),118*s,WHITE,"#9ABFAB")
    dot(*coord(0,120),.7,MUTED)
    line(17,yy,96,yy,MUTED,.3)
    txt(37,97,"球心",7.4,MUTED,False,"r")
    a=data["window"][1];h=266.9062;light=15
    line(*coord(-38,h-.5),*coord(38,h-.5),INK,.84)
    line(*coord(0,120),*coord(0,0),MUTED,.17)
    dot(*coord(a,h),1,ORANGE)
    txt(48,67,"D1",7.2,ORANGE,True)
    for x,col in ((300,TEAL),(150,BLUE)):
        line(*coord(a,h),*coord(x,light),col,.45)
        dot(*coord(x,light),1,col)
        txt(coord(x,light)[0],122,str(x),7.1,col,True,"c")
    txt(21,58,"直线示意   /   绿色光路绕过球壳",7.5,MUTED,True)
    txt(105,55,"外径 240 mm，壁厚 2 mm，球心高 120 mm。",8.5,INK,width=91)
    txt(105,61,"光窗高 266.9 mm，发光点高 15 mm。",8.5,INK)
    txt(105,67,"板心对准球心，径向误差余量按 5 mm。",8.5,INK)
    line(105,71,196,71)
    txt(105,77,"水平距离",8.3,MUTED,True)
    txt(138,77,"最近处",8.3,MUTED,True,"c")
    txt(159,77,"初选用途",8.3,MUTED,True)
    for i,(x,t,col) in enumerate([(300,"球外直射",TEAL),(250,"临界，换位置",ORANGE),
                                   (200,"杂光对照",TEAL),(150,"杂光对照",BLUE)]):
        d=abs(a*(light-120)-x*(h-120))/hypot(x-a,light-h)
        y=85+i*8
        txt(105,y,f"{x} mm",8.7,col,True)
        txt(138,y,f"{d:.1f} mm",8.5,INK,False,"c")
        txt(159,y,t,8.6,col,True)
        line(105,y+2.1,196,y+2.1)
    txt(105,117,"最近处指线段到球心的最短距离。",8.1,MUTED)
    txt(105,123,"距离从球心投影算，不能从 D1 起算。",8.1,MUTED)
    txt(14,131,"先实测发光点高度与支架尺寸，用离线助手重新算。确认灯罩、独立支架不碰壳，接缝确实经过交点。",8.7,MUTED,width=182)
    section(14,143,"同组不移动灯和板  /  只更换遮挡物")
    txt(14,152,"日期 ____________    板号 ____________    样品 ____________________    测点    □ PD0    □ ADC0",9.0)
    txt(14,161,"方式    □ 裸光    □ 单层片    □ 空球壳    □ 绕壳对照        载频 __________ Hz      J1-1 _________ V",9.0)
    txt(14,170,"外径 ________    壁厚 ________    球心高 ________    光窗高 ________    发光点高 ________    单位 mm",8.7)
    txt(14,179,"水平距 ________    板心偏移 ________    余量 ________ mm       仪器分辨下限 __________ mV 峰值",8.7)
    cols=[14,30,56,82,111,140,168,196]
    box(14,185,182,10,MINT,r=1)
    for i,name in enumerate(("轮次","关灯","挡光","裸光前","光滑面","接缝","裸光后")):
        txt((cols[i]+cols[i+1])/2,191.7,name,8.7,TEAL,True,"c")
    for x in cols:line(x,195,x,228)
    for i in range(4):
        line(14,195+i*11,196,195+i*11)
        if i<3:txt(22,202+i*11,str(i+1),9,INK,True,"c")
    txt(14,235,"统一填实测载频的基波峰值，单位 mV。挡光时灯仍工作。无样品用斜线划空，未分辨请写“未分辨”。",8.6,INK,width=182)
    txt(14,243,"仪器设置、接缝位置、异常 ___________________________________________________________________",8.4,MUTED)
    box(14,249,182,25,MINT)
    txt(18,256,"每轮用前后裸光的均值作参考，三轮取相对响应的中位数。",9.6,TEAL,True)
    txt(18,263,"裸光漂移超过 10% 或裸光不超过噪声的 5 倍，先排查。未分辨不能记为零透光。",8.6,INK)
    txt(18,270,"用 850 nm、约 40 kHz 的已知光源。不要直视红外发射器。本表不表示材料绝对透过率或竞赛验收。",8.4,INK,width=174)
    c.showPage()
    # 4 / Unaided alignment of the stationary, exposed board at actual size
    head(4,"固定板，按方位摆灯","A4 实际大小。按顶面俯视，灯从 D1 朝 D2 移动为正。先用直尺量下方刻度，方向线仅供摆位。")
    ox,oy=105,124
    def polar(angle,radius):
        return ox+radius*cos(radians(angle)),oy-radius*sin(radians(angle))
    def ray(angle,inner,outer,color=INK,weight=.22):
        line(*polar(angle,inner),*polar(angle,outer),color,weight)
    for r in (48,66):
        dot(ox,oy,r,None,LINE)
    for i in range(144):
        visible=i%9==0
        clr=TEAL if i%18==0 else GOLD if visible else GRAY
        ray(2.5*i,39 if visible else 63 if i%3==0 else 64.5,68 if visible else 66,clr,.42 if visible else .18)
        if visible:
            a=2.5*i
            shown=a if a<=180 else a-360
            x,y=polar(a,78)
            text=f"{shown:+g}°" if shown and shown!=180 else f"{shown:g}°"
            if i%18==0:
                txt(x,y-1,"D"+str(1+i//18),10.3,clr,True,"c",14)
                txt(x,y+3.6,text,8.7,MUTED,False,"c",16)
            else:
                txt(x,y+1,text,9.4,clr,True,"c",17)
    loc=board(ox-39,oy-39,78,78,(0,0),1,stages[0],{"J1_1","D1_1","D1_2"},None)
    for key,(a,b) in {"D1_2":(35.83,1.75),"J1_1":(16,-9.75)}.items():
        assert hypot(loc(key)[0]-ox-a,loc(key)[1]-oy+b)<.01
    for _,x,y,d,_ in data["mounts"]:
        ax=ox+x;ay=oy-y
        line(ax-2,ay,ax+2,ay,MUTED,.19);line(ax,ay-2,ax,ay+2,MUTED,.19)
    dot(ox,oy,2,None,TEAL)
    line(ox-6,oy,ox+6,oy,TEAL,.3);line(ox,oy-6,ox,oy+6,TEAL,.3)
    dot(ox,oy,.45,TEAL)
    ray(0,40,67,TEAL,.65)
    for dy in (-2,2):line(ox+62,oy+dy,ox+67,oy,TEAL,.65)
    line(ox-50,211,ox+50,211,INK,.35)
    for k in range(21):
        x=ox-50+k*5;line(x,211,x,211+(3.3 if k%2==0 else 1.8),INK,.27)
    txt(105,219,"量两端，应为 100 mm。四孔中心距横向 44 mm，纵向 26 mm。",8.6,MUTED,False,"c")
    box(14,225,182,28,MINT)
    txt(18,232,"1   固定纸张，隔着绝缘支架从正上方对齐四孔和板心。D1 朝右，J1 方焊盘在下。",9.1,TEAL,True,width=174)
    txt(18,240,"2   沿线延长到所需距离，从板心量到发光点的水平投影。先同高、0°，再试 ±22.5°。",9,INK,width=174)
    txt(18,248,"3   单路只记 D1 响应。八路齐后再比较相邻通道。不要把纸当作绝缘底座或钻孔工装。",9,INK,width=174)
    txt(14,262,"板号 ___________    水平距 ______ mm    光窗高 ______ mm    出光高 ______ mm    载频 __________ Hz",9,INK,width=182)
    txt(14,271,"角度 ______ °    光源与姿态 ______________________    记录文件 __________________________________",9,INK,width=182)
    c.showPage();c.save()
    return out.getvalue()
