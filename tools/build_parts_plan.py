"""Build the offline four-board inventory calculator from verified assembly references."""
import argparse
from collections import Counter, defaultdict
import csv
from hashlib import sha256
import json
from pathlib import Path
import re

from export_first_article_bom import PCB1_IMU_ONLY, staged_assembly, D1_ANALOG, D1_FIRST

ROOT=Path(__file__).resolve().parents[1]
TOOLS=ROOT/"tools"
BOM=ROOT/"hardware/BOM"
HEAD=ROOT/"hardware/PCB/PCB2-单路透光打样"
OUT=BOM/"四板分步缺料.html"
PARTS=BOM/"四板按位号装配.csv"
ORDERS=BOM/"四板按料号备料.csv"
STEP=HEAD/"PCB2分步备料.csv"
BASE=BOM/"PCB2单路与球壳透光核价.html"
EXPECTED={"a":4,"b":9,"c":8,"socket":1,"mcu":14,"eight":77,"radio":3,"battery":12,
          "safety":51,"imu":6,"power":41,"encoder":25,"leave":3}
# Reference quantities/prices are copied by SKU from the earlier estimate. No
# other SKU (including the C4 alternative and alternate op amp) inherits them.
OLD_PRICES={"C3211032":(1,24000),"C14663":(100,256),"C21189":(100,84),"C98220":(100,100)}
PHASE={"PCB2其余七路":"eight","PCB2无线预留":"radio","PCB2电池供电":"battery",
       "PCB3台架":"power","PCB4编码器转接":"encoder","按需空焊":"leave"}


def require(ok,msg):
    if not ok:
        raise ValueError(msg)


def table(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        data=list(csv.DictReader(f,strict=True))
    require(data and all(None not in r and None not in r.values() for r in data),path.name)
    return data


def verify_subset(path,placement,board,references,quantity):
    actual={}
    for row in table(path):
        refs=row["位号"].split("、")
        require(len(refs)==int(row[quantity]),f"Quantity {path.name}")
        for ref in refs:
            require(ref not in actual,"Repeated reference "+ref)
            actual[ref]=row["立创料号"]
            require(row["厂商型号"]==placement[board,ref]["厂商型号"],f"Unexpected device {ref}")
    require(actual=={r:placement[board,r]["立创料号"] for r in references},f"Reference mismatch {path}")


C_BOARD=ROOT/"hardware/PCB/断线联锁修订"
C_PARTS=C_BOARD/"联锁版四板按位号.csv"
C_OUT=C_BOARD/"C版四板分步缺料.html"


def make_data(interlock=False):
    records=table(C_PARTS if interlock else PARTS)
    placements={(r["板号"],r["位号"]):r for r in records}
    require(len(placements)==len(records)==(272 if interlock else 254),"Missing or repeated board placements")
    if interlock:
        ref={(r["板号"],r["位号"]):r for r in table(PARTS)}
        added={("PCB1",k) for k in ("U106","U107","C108","C109","C110","R113","R114","R115")}
        added.update(("PCB3",prefix+str(start+i)) for prefix,start,n in (("U",407,3),("C",418,3),("R",412,6))
                     for i in range(n))
        require(placements.keys()-ref.keys()==added and ref.keys()-placements.keys()=={("PCB3","U402"),("PCB3","C405")},
                "Wrong C placement delta")
        require(all(placements[k]==ref[k] for k in placements.keys() & ref.keys()), "Unexpected part difference")
        delta=Counter(r["立创料号"] for r in records)
        delta.subtract(r["立创料号"] for r in ref.values())
        require({k:n for k,n in delta.items() if n}==
                {"C14663":4,"C16036":1,"C22962":3,"C68245":3,"C7849":1,"C98220":6}, "C SKU delta")
    else:
        main={r for b,r in placements if b=="PCB1"}
        verify_subset(BOM/"PCB1首批采购.csv",placements,"PCB1",main,"单板最低数量")
        verify_subset(BOM/"PCB1无IMU联锁采购.csv",placements,"PCB1",main-PCB1_IMU_ONLY,"单板最低数量")
    verify_subset(BOM/"PCB2单路模拟首焊.csv",placements,"PCB2",D1_ANALOG,"数量")
    steps={}
    for r in table(STEP):
        ref=r["位号"]
        part=placements["PCB2",ref]
        require(r["每板新增数量"]==("0" if ref=="J201" else "1") and ref not in steps and
                all(r[k]==part[k] for k in ("厂商型号","立创料号")),f"Step {ref}")
        steps[ref]={"A":"a","B":"b","C":"c","留空":"socket"}[r["阶段（每阶段新增）"].split()[0]]
    require(set(steps)==D1_ANALOG and steps["J201"]=="socket","Wrong analog steps")
    products={}
    counts=Counter()
    parts=defaultdict(Counter)
    for (board,ref),r in placements.items():
        legacy,comment=staged_assembly(board,ref)
        require(legacy==r["阶段"] and comment==r["说明"],f"Unexpected grouping {board} {ref}")
        if board=="PCB1":
            group="imu" if ref in PCB1_IMU_ONLY else "safety"
        elif board=="PCB2" and ref in D1_FIRST:
            group=steps.get(ref,"mcu")
        else:
            group=PHASE[legacy]
        code=r["立创料号"]
        require(re.fullmatch(r"C[1-9]\d+",code) and re.fullmatch(r"[A-Z]+\d+",ref),"Unrecognized part")
        model,value,package=(r[k] for k in ("厂商型号","值","封装"))
        require(all(not re.match(r'[\s=+@-]',v) and not set(v).intersection("\r\n\t") for v in (model,value,package)),
                "Unexpected control character")
        item=products.setdefault(code,dict(code=code,model=model,value=value,package=package,places=[]))
        require((model,value,package)==(item["model"],item["value"],item["package"]),f"SKU conflict {code}")
        require(r["板面"] in ("顶面","背面"),"Side")
        item["places"].append([group,board,ref,r["板面"]])
        parts[code][legacy]+=1
        counts[group]+=1
    if interlock:
        require(counts==dict(EXPECTED,safety=59,power=51) and len(products)==68,"C grouping mismatch")
    else:
        require(counts==EXPECTED and len(products)==66,"Incomplete stage map")
        # Check every grouped quantity, including DNI and packages shared between boards.
        orders=table(ORDERS)
        require(len(orders)==len(products)==len({r["立创料号"] for r in orders}),"Unexpected summary")
        for r in orders:
            code=r["立创料号"]
            item=products[code]
            phases={row["阶段"] for row in records}
            require(all(int(r[p])==parts[code][p] for p in phases),f"Stage totals {code}")
            require((item["model"],item["value"])==(r["厂商型号"],r["值"]) and
                    int(r["合计含后续且不含空焊"])==sum(parts[code].values())-parts[code]["按需空焊"],
                    f"Summary {code}")
    text=BASE.read_text("utf8")
    old=json.loads(re.search(r"^const items=(\[.*\]);$",text,re.M)[1])
    for item in old:
        _,_,sku,model,_,minimum,price,*_=item
        if sku in OLD_PRICES:
            require(products[sku]["model"]==model and (minimum,price)==OLD_PRICES[sku],sku)
            products[sku]["old"]=[minimum,price]
    require({code for code,row in products.items() if "old" in row}==set(OLD_PRICES),"Reference prices")
    wanted={r["立创料号"] for (b,ref),r in placements.items() if b=="PCB2" and steps.get(ref)=="a"}
    require(wanted==set(OLD_PRICES),"Unexpected first four")
    goods=sorted(products.values(),key=lambda x:int(x["code"][1:]))
    digest=sha256(json.dumps(goods,ensure_ascii=False,sort_keys=True).encode()).hexdigest()
    return dict(version=1,digest=digest,parts=goods,**({"revision":"C"} if interlock else {}))


def render(interlock=False):
    blob=json.dumps(make_data(interlock),ensure_ascii=False,separators=(",",":")).replace("<","\\u003c")
    html=(TOOLS/"parts_plan.html.in").read_text("utf8")
    if interlock:
        for old,new in [
            ("四板分步缺料","C 版四板分步缺料"), ("联锁 · 51 件","联锁 · 59 件"),
            ("累计 57 件","累计 65 件"), ("功率板 · 41 件","功率板 · 51 件"),
            ('href="../../先看这里.html"', 'href="../../../先看这里.html"'),
            ('href="PCB2单路与球壳透光核价.html"', 'href="../../BOM/PCB2单路与球壳透光核价.html"'),
            ('href="../PCB/PCB2-', 'href="../PCB2-'),
            ('href="四板按位号装配.csv">254 个位置','href="联锁版四板按位号.csv">272 个位置'),
            ('href="四板按料号备料.csv">66 种料号','href="联锁版用料变更.csv">68 种料号的变化'),
            ('<div class="g2">','<p class="muted"><b>C 版估价专用。</b> PCB1 C 与 PCB3 C 成套核对。'
             'PCB2 的首测仍按已下单原板。新加芯片 C7849 × 1、C68245 × 3，未填价格均为待询价。'
             ' <a href="README.md">核对版次与适用范围</a></p><div class="g2">')
        ]:
            require(old in html,old)
            html=html.replace(old,new,1) if old=='<div class="g2">' else html.replace(old,new)
    else:
        html=html.replace('<div class="g2">','<p class="muted">本页 PCB1、PCB3 只供早期 A/B 版对照。'
                          '断线联锁方案请切换到 <a href="../PCB/断线联锁修订/C版四板分步缺料.html">C 版估价</a>。'
                          'PCB2 首件初筛两页相同。</p><div class="g2">',1)
    for marker,data in (("@@DATA@@",blob),("@@MODEL@@",(TOOLS/"parts_plan.js").read_text("utf8")),
                        ("@@UI@@",(TOOLS/"parts_plan_ui.js").read_text("utf8"))):
        require(html.count(marker)==1,marker)
        html=html.replace(marker,data)
    return html.encode("utf8")


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check",action="store_true")
    args=ap.parse_args()
    for path,mode in ((OUT,False),(C_OUT,True)):
        result=render(mode)
        if args.check:
            require(path.read_bytes().replace(b"\r\n",b"\n")==result,"Rebuild "+path.name)
        else:
            path.write_bytes(result)
        print(path.name,len(result),"bytes", "272 locations / 68 SKUs" if mode else "254 locations / 66 SKUs")
