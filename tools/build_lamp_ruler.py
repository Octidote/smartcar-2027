"""Three landscape A4 sheets for the removable side-view target (mm above floor)."""
import argparse
from io import BytesIO
import os
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas

ROOT = Path(__file__).resolve().parents[1]
TARGET = ROOT / 'hardware/结构/过灯侧拍标尺.pdf'
SIZE = landscape(A4)
CENTERS = (-250, 0, 250)
POINTS = dict(A=(-350,30), B=(350,30), C=(350,180), D=(-350,180),
              E=(-180,75), F=(180,135))
INK, TEAL, GRAY, ACCENT = '#132732', '#006759', '#516a70', '#993c14'
PALE, SOFT = '#d7e6e2', '#82948e'


def generate():
    folder = Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts'
    for face, filename in [('R','msyh.ttc'),('B','msyhbd.ttc')]:
        pdfmetrics.registerFont(TTFont(face, str(folder / filename), subfontIndex=0))
    out = BytesIO()
    c = Canvas(out, pagesize=SIZE, pageCompression=1, invariant=1)
    c.setTitle('过灯侧拍标尺 | 三张 A4 横向拼接')
    c.setAuthor('温州大学 · 硅基彼岸')
    c.setSubject('仅用于手推录像前标定。实量复核四角和 E、F。')

    # All geometry uses mm. Label sizes use points.
    def stroke(color, width):
        c.setStrokeColor(HexColor(color))
        c.setLineWidth(width * mm)

    def line(x1, y1, x2, y2, color=PALE, width=.28):
        stroke(color, width)
        c.line(x1*mm, y1*mm, x2*mm, y2*mm)

    def text(x, y, body, size=10, color=INK, *, bold=False, anchor='l', max_mm=190):
        font = 'B' if bold else 'R'
        length = pdfmetrics.stringWidth(body,font,size) / mm
        start = x - length * {'l':0,'r':1,'c':.5}[anchor]
        if length > max_mm or start < 10 or start+length > 287 or not 10 < y < 200:
            raise ValueError((x,y,body,round(length,2)))
        c.setFillColor(HexColor(color))
        c.setFont(font, size)
        c.drawString(start*mm, y*mm, body)

    def seam(x, label):
        c.setDash([2*mm,1.5*mm])
        line(x,11,x,199,GRAY,.22)
        c.setDash()
        # Knock the seam line out behind the labels so both marks stay readable.
        c.setFillColor(HexColor('#ffffff'))
        for y in (42,142,103):
            c.rect((x-4)*mm,(y-1)*mm,8*mm,6*mm,fill=1,stroke=0)
        for z in (55,155):
            line(x-7,z,x+7,z,GRAY,.32)
            line(x,z-7,x,z+7,GRAY,.32)
            stroke(GRAY,.4)
            c.rect((x-4)*mm,(z-4)*mm,8*mm,8*mm,stroke=1,fill=0)
            text(x,z-12,'缝 '+label,9,GRAY,anchor='c',bold=True)
        text(x,104,'接缝',9,GRAY,anchor='c')

    def target(x,z,label,side):
        # Black ring, centre cross and white annulus remain distinctive in greyscale.
        c.setFillColor(HexColor('#ffffff'))
        stroke(INK,1.65)
        c.circle(x*mm,z*mm,7.4*mm,stroke=1,fill=1)
        line(x-5,z,x+5,z,INK,.66)
        line(x,z-5,x,z+5,INK,.66)
        xx,zz = POINTS[label]
        align = 'l' if side > 0 else 'r'
        text(x+side*12,z+.1,label,17,INK,bold=True,anchor=align)
        text(x+side*12,z-5,'X  %d     Z  %d' % (xx,zz),10,GRAY,anchor=align)

    def test_bar(x,y,vertical=False):
        ux,uy = (0,1) if vertical else (1,0)
        line(x,y,x+ux*100,y+uy*100,INK,.4)
        for k in range(101):
            a,b = x+k*ux,y+k*uy
            sz = 4.5 if k%10==0 else (2.6 if k%5==0 else 1.25)
            line(a,b,a+uy*sz,b+ux*sz,INK,.28 if k%10==0 else .14)
        if vertical:
            text(x+8,y+49,'100',10,GRAY,bold=True)
            text(x+8,y+44,'mm',9,GRAY)
        else:
            text(x+50,y-7,'100 mm',10,GRAY,anchor='c',bold=True)

    for page,center in enumerate(CENTERS):
        origin = 148.5-center
        left,right = (48.5 if page==0 else 23.5), (248.5 if page==2 else 273.5)
        for h in (30,180):
            line(left,h,right,h,SOFT,.24)
        for mark in range(-350,351,25):
            if not left <= origin+mark <= right:
                continue
            height = 4 if mark%50==0 else 2
            for z,v in ((30,1),(180,-1)):
                line(origin+mark,z,origin+mark,z+height*v,SOFT,.25)
        if page==0:
            line(left,30,left,180,SOFT,.24)
        if page==2:
            line(right,30,right,180,SOFT,.24)
        if page:
            seam(left,('','I','II')[page])
        if page<2:
            seam(right,('I','II')[page])
        for name,(x,z) in POINTS.items():
            if abs(x-center)<125:
                target(origin+x,z,name,1 if name in 'ADF' else -1)
        text(45,193,'硅基彼岸   /   过灯侧拍',11,TEAL,bold=True)
        text(148.5,193,('01    左片','02    中片','03    右片')[page],
             12,INK,bold=True,anchor='c')
        text(252,193,'A4 横向   ·   实际大小 100%',10,GRAY,anchor='r')
        text(45,12,'下边贴地    /    检查两端十字离地 30 mm',9,GRAY)
        text(252,12,'球向右滚动     >     >     >',10,TEAL,anchor='r',bold=True)
        if page!=1:
            tx = 113 if not page else 93
            test_bar(72 if not page else 208,55,True)
            test_bar(101 if not page else 109,49)
            title, lines = [
                ('01    先量纸上长度',[
                  '关闭适配纸张、无边扩印和双面打印。',
                  '用直尺复核横竖两条 100 mm 刻线。',
                  '按左、中、右顺序重叠相邻两张纸。',
                  '对准同号方框十字，在背面固定。']),
                ('03    录标尺，再手推',[
                  '镜头固定，标尺面与球心轨迹共面。',
                  '先拍标尺，移走后原位放灯罩。',
                  '走同一路线，向右慢推三次。',
                  '入灯前和出灯后各留足平地。'])][page//2]
            text(tx,143 if not page else 114,title,17,TEAL,bold=True)
            for i,s in enumerate(lines):
                text(tx,(131 if not page else 102)-8.5*i,s,11,INK,max_mm=112)
        else:
            x=148.5
            line(x,18,x,185,TEAL,.55)
            for z in (30,180):
                line(x-6,z,x+6,z,TEAL,.6)
            text(x-4,23,'X = 0',11,TEAL,bold=True,anchor='r')
            text(x+4,23,'对准灯心',11,TEAL,bold=True)
            text(43,150,'02    对准灯心',17,TEAL,bold=True)
            for i,s in enumerate(['以球心路线为准，竖直贴平硬板。','两条虚线处分别有上下两个方框。','检查两侧是否齐高、平行，','再量四角间距和两条对角线。']):
                text(43,138-i*8.5,s,11,max_mm=81)
            test_bar(125,53,True)
            test_bar(158,49)
            text(161,150,'以十字中心为准',15,INK,bold=True)
            for i,s in enumerate(['四角    A → B → C → D','内部    E → F  独立复核','宽 700 mm    高 150 mm','图上均为设计值，请量实物。']):
                text(161,138-i*8.5,s,11,ACCENT if i==3 else INK,max_mm=98)
        c.showPage()
    c.save()
    return out.getvalue()


if __name__=='__main__':
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--check',action='store_true')
    opts = args.parse_args()
    b = generate()
    if opts.check:
        if TARGET.read_bytes()!=b:
            args.error('Regenerate the print target')
    else:
        TARGET.write_bytes(b)
    print(TARGET.name,len(b))
