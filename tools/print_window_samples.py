"""A4 templates of the actual board silhouettes, with scale checks in both axes."""
from zipfile import ZipFile
from draw_window_comparison import DIRECTORY, SHAPES, load_archive, checked_outline, contour


def sheet():
    parts=['<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297">',
           '<title>硅基彼岸 · PCB2 光窗纸样</title>',
           '<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif" fill="#151515">',
           '<text x="16" y="17" font-size="5.6" font-weight="bold">硅基彼岸　PCB2 光窗纸样</text>',
           '<text x="16" y="25" font-size="3.3">A4 纵向，按实际尺寸 100% 打印，关闭适应页面和页眉页脚。先用尺核对两条标尺。</text>']
    for i,(key,label) in enumerate((("stock","原板"),("wide","优先试样"),("extra","加宽对照"))):
        if key=="stock":
            points=load_archive()[0]
        else:
            with ZipFile(DIRECTORY/f"{key}-review.zip") as z:
                points,_=checked_outline(z,contour(*SHAPES[key]))
        width=2*abs(max(points)[1])
        coords=" ".join(f"{-y:.5f},{-x:.5f}" for x,y in points)
        parts.append(f'<g transform="translate(61 {72+83*i})">'
                     f'<polygon points="{coords}" fill="none" stroke="black" stroke-width="0.1"/>'
                     '<path d="M-3 0H3M0 -3V3M0 -30V-33" fill="none" stroke="#333" stroke-width=".15"/>'
                     '<text x="0" y="-25" text-anchor="middle" font-size="3">D1</text>'
                     f'<text x="0" y="14" text-anchor="middle" font-size="4.6">{label}　{width:.3f} mm</text>'
                     f'<text x="50" y="-20" font-size="4.5">{i+1}　{label}</text>'
                     f'<text x="50" y="-11" font-size="3.5">槽口宽 {width:.3f} mm</text>'
                     '<text x="50" y="-3" font-size="3.5">沿外框细线中线检查尺寸。</text></g>')
    parts.extend(['<path d="M111 90H161 M111 88V92 M161 88V92 M175 111V161 M173 111H177 M173 161H177" fill="none" stroke="#111" stroke-width=".2"/>',
                  '<g font-size="3.5"><text x="111" y="98">横向 50 mm</text><text x="151" y="137">纵向 50 mm</text>',
                  '<text x="111" y="251">纸样只检查外形和安装空间。</text>',
                  '<text x="111" y="259">板厚、透光和电气性能需实测。</text>',
                  '<text x="111" y="267">请勿用此图生产或切削电路板。</text></g></g></svg>'])
    return "\n".join(parts)+"\n"


if __name__=="__main__":
    (DIRECTORY/"PCB2-A4.svg").write_text(sheet(),encoding="utf-8",newline="\n")
