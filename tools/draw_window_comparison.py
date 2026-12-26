"""Draw a scaled, board-only D1 comparison from the archived and trial Gerbers."""
from pathlib import Path
from zipfile import ZipFile
from check_window_exports import checked_outline, SHAPES, load_archive, contour, geometry

DIRECTORY = Path(__file__).resolve().parents[1]/"hardware/PCB/光窗对照试样"


def drawing():
    stock,pads=load_archive()
    lens=geometry(stock)[0][0][0]
    parts=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 526" width="1200" height="526">',
           '<title>PCB2 的 D1 光窗局部俯视对照</title>',
           '<rect width="1200" height="526" fill="#f2f5f9"/>',
           '<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif" fill="#152b40">',
           '<text x="32" y="47" font-size="27" font-weight="bold">PCB2　光窗开口对照</text>',
           '<text x="1168" y="46" text-anchor="end" font-size="17">D1 局部俯视　·　板外朝上　·　同一比例</text>']
    def poly(vertices):
        return ' '.join(f'{-y*60:.3f},{(38-x)*60:.3f}' for x,y in vertices)
    for i,(key,title) in enumerate((("stock","原板"),("wide","优先试样"),("extra","加宽对照"))):
        if key=="stock":
            points=stock
        else:
            with ZipFile(DIRECTORY/f"{key}-review.zip") as z:
                points,_=checked_outline(z,contour(*SHAPES[key]))
        x,y=max(points)
        half=abs(y)*60
        dy=(38-x)*60
        color="#06785d" if i==1 else "#254d79"
        parts.extend([f'<g transform="translate({212+i*388},196)">',
                      f'<rect x="-182" y="-122" width="364" height="375" rx="14" fill="white" stroke="{color}" stroke-width="{3 if i==1 else 1}"/>',
                      f'<text y="-83" text-anchor="middle" font-size="21" font-weight="bold" fill="{color}">{title}</text>',
                      f'<clipPath id="panel{i}"><rect x="-169" y="-5" width="338" height="243" rx="6"/></clipPath>',
                      f'<g clip-path="url(#panel{i})"><polygon points="{poly(points)}" fill="#105b54"/>'])
        for pad in pads:
            if pad[0][0]>34:
                parts.append(f'<polygon points="{poly(pad)}" fill="#f6c364" stroke="#ffdf94"/>')
        parts.extend(['</g>',f'<circle cx="0" cy="{(38-lens[0])*60:.3f}" r="5" fill="#c74a3e"/>',
                      f'<path d="M {-half} {dy} V -30 M {half} {dy} V -30 M {-half} -23 H {half}" fill="none" stroke="#2566b1" stroke-width="2"/>',
                      f'<text text-anchor="middle" y="-37" font-size="21" fill="#175ea8">{2*abs(y):.3f} mm</text></g>'])
    parts.extend(['<text x="33" y="496" font-size="17">绿色为板材，金色为焊盘，红点为光窗中心投影。尺寸取自 Gerber 板框，未计加工公差。</text>',
                  '<path d="M 1074 485 v10 m0 -5 h60 m0 -5 v10" stroke="#152b40" stroke-width="2"/>',
                  '<text x="1104" y="479" text-anchor="middle" font-size="15">1 mm</text></g></svg>'])
    return "\n".join(parts)+"\n"


if __name__=="__main__":
    (DIRECTORY/"windows.svg").write_text(drawing(),encoding="utf-8",newline="\n")
