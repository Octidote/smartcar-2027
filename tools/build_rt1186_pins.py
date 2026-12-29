"""Cross-check current bench functions against the four review Gerbers and the pin-mux sources."""
import argparse
import csv
from hashlib import sha256
import io
import json
from pathlib import Path
import re
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
PCB = ROOT/"hardware/PCB"
VIEW = PCB/"RT1186接点核对.html"
SHEET = PCB/"RT1186无线接口清单.csv"
OLD = PCB/"RT1180核心板接口对照.csv"
TOOLS = ROOT/"tools"
RADIO = ROOT/"firmware/common/si24_bench_bus.c"
SDK = ROOT/"tmp/rt1186-rebuild-deps/sdk/mcux-devices-rt-85cc37edc7b9d00a69f41b1072e8cb19ae6e5311/RT1180/MIMXRT1189/drivers/fsl_iomuxc.h"
QSG = "https://www.nxp.com/docs/en/quick-reference-guide/FRDM-IMXRT1186QSG.pdf"
# Only the used header contacts, cross-read from FRDM-IMXRT1186QSG pages 5,7,9.
HEADERS = {
    "J1": {"EMC_B1": {1:3,3:2,10:14,12:15}, "AON": {2:9}},
    "J2": {"AD": {1:12}, "EMC_B1": {2:17,6:25,8:24,10:23,12:22}},
    "J51": {"AD": {2:15,4:16,6:17,10:19,12:18}, "AON": {9:6,11:7}},
    "J3": {"EMC_B1": {3:7,4:8,5:5,6:6,8:4}},
}
PINS = {f"{name}-{pin}":f"GPIO_{bank}_{n:02d}" for name, banks in HEADERS.items()
        for bank, pins in banks.items() for pin, n in pins.items()}
WIRELESS = [
    ("SCK", "J2-12", "LPSPI4_SCK", "输出", 3, 40, 10, "RF_SCK"),
    ("MOSI", "J2-8", "LPSPI4_SOUT", "输出", 4, 42, 8, "RF_MOSI"),
    ("MISO", "J2-10", "LPSPI4_SIN", "输入", 5, 41, 9, "RF_MISO"),
    ("CSN", "J2-6", "GPIO2_IO25", "输出", 6, 39, 11, "RF_CS_N"),
    ("CE", "J2-2", "GPIO2_IO17", "输出", 8, 46, 0, "RF_GPIO"),
]
COLUMNS = ["信号","对象","对端接点或功能","板内飞针网络","方向相对壳内主控","基准焊盘","基准复用","FRDM接点",
           "候选接点","候选焊盘","复用","IO电压_V","复位及冲突核对","资料页码或出处"]


def require(value, why):
    if not value:
        raise ValueError(why)


def probe(path):
    with ZipFile(path) as z:
        pins = json.loads(z.read("FlyingProbeTesting.json"))["pins"]
    idx, net = map(pins["fields"].index, ("PIN_NAME","NET_NAME"))
    table = {}
    for row in pins["rows"]:
        name = row[idx].replace("_","-")
        if re.fullmatch(r"[JUR]\d+-[1-9]\d*",name):
            require(table.setdefault(name,row[net]) == row[net],f"Conflicting {path.name} {name}")
    return table


def sources():
    return "\n".join(f.read_text("utf8") for f in sorted((ROOT/"firmware/body").glob("rt1186_*.c")))


def collect(nets, serial, body, radio, sdk=None):
    require(len(serial)==18 and len({r[0] for r in serial})==18,"Expected 18 existing UART contacts")
    require(all(len(r)==12 for r in serial),"Unexpected legacy column count")
    uart = [r[:8] for r in serial]
    shared = [r[:] for r in uart if r[0]!="HEAD_RX"]
    require(len(shared)==17 and next(r for r in uart if r[0]=="HEAD_RX")[7]=="J1-2","Missing UART bench RX")
    for sig,board,j,net,direction,pad,mux,frdm in uart:
        require(nets[board][j]==net,f"Net mismatch {sig}")
        require(PINS[frdm]==pad,f"Header mismatch {sig}")
        require(board in ("PCB1","PCB3","PCB4") or (sig=="HEAD_RX" and board=="PCB2"),"Cross-shell signal")
    body_mux = set(re.findall(r"IOMUXC_SetPinMux\((IOMUXC_GPIO_\w+),",body))
    radio_mux = set(re.findall(r"IOMUXC_SetPinMux\((IOMUXC_GPIO_\w+),",radio))
    rx, tx = [], []
    for sig,j,mux,direction,k,pin,port,net in WIRELESS:
        rx.append(["NRF_"+sig,"壳内接收模块",sig,"独立模块",direction,PINS[j],mux,j])
        require(nets["PCB2"][f"J203-{k}"]==nets["PCB2"][f"U200-{pin}"]==net,
                f"PCB2 RF mismatch {sig}")
        kind="in" if sig=="MISO" else "io" if sig in ("CSN","CE") else "out"
        require(f"PORT_SetPinConfig(PORT3, {port}u, &{kind});" in radio, f"Head pin mode {port}")
        tx.append([sig, f"J203-{k}",f"U200-{pin}",f"P3_{port}",net])
    require(nets["PCB2"]["J203-7"]==nets["PCB2"]["U200-45"]=="RF_IRQ","Incorrect IRQ")
    require(nets["PCB2"]["R205-2"]=="RF_CS_N" and nets["PCB2"]["R205-1"]=="V3V3_D" and
            nets["PCB2"]["R206-2"]=="V3V3_RF" and nets["PCB2"]["R206-1"]=="V3V3_D","RF jumper")
    for v in ("RGPIO_PinWrite(RGPIO2, 25u, (uint8_t)high);","RGPIO_PinWrite(RGPIO2, 17u, (uint8_t)high);",
              "RGPIO_PinInit(RGPIO2, 25u, &high);","RGPIO_PinInit(RGPIO2, 17u, &low);",
              "GPIO3->PSOR = 1u << 11;","GPIO3->PSOR = 1u;","ce(NULL, false);","csn(true);"):
        require(v in radio,"Check CE and CSN direction or initial state")
    for row in uart+rx:
        name="IOMUXC_"+row[5]+"_"+row[6].split()[0]
        require(name in (radio_mux if row[0].startswith("NRF_") else body_mux),f"Firmware missing {name}")
        if sdk is not None:
            require(re.search(r"^#define\s+"+name+r"\s",sdk,re.M),f"Unknown SDK function {name}")
    for field in (0,5,7):
        require(len({r[field] for r in uart+rx})==23,"Duplicate GPIO or FRDM pin")
    require(len(PINS)==23,"FRDM mapping")
    return {"wireless":shared+rx,"uart":uart,"external":tx}


def model(check_sdk=False):
    nets = {f"PCB{i}":probe(PCB/f"赛用标识审查/PCB{i}.zip") for i in range(1,5)}
    with OLD.open(encoding="utf-8-sig",newline="") as f:
        records = list(csv.reader(f))[1:]
    m=collect(nets,records,sources(),RADIO.read_text("utf8"),SDK.read_text("utf8") if check_sdk else None)
    m["headers"]=COLUMNS
    m["id"]=sha256(json.dumps(m,sort_keys=True).encode()).hexdigest()
    return m


def build(check=False,check_sdk=False):
    m=model(check_sdk)
    data=io.StringIO()
    out=csv.writer(data,lineterminator="\n")
    out.writerow(COLUMNS)
    out.writerows([*row,*[""]*6] for row in m["wireless"])
    page=(TOOLS/"rt1186_pins.html.in").read_text("utf8")
    require(page.count('<p id="status"') == 1, "Missing revision marker")
    page=page.replace('<p id="status"', '<section style="background:#fff1da;color:#713212"><strong>仅核对 A、B 版。'
                      '旧版存在断线风险，电机和电池保持断开。J101-10 与 C 版方向相反，切勿混接。</strong> '
                      '<a href="断线联锁修订/C版RT1186接点核对.html">转到联锁 C 接点表</a></section>\n<p id="status"')
    page=page.replace("@@DATA@@",json.dumps(m,ensure_ascii=False).replace("<","\\u003c"))
    page=page.replace("@@SCRIPT@@",(TOOLS/"rt1186_pins.js").read_text("utf8")).replace("@@QSG@@",QSG)
    for path,value in [(SHEET,"\ufeff"+data.getvalue()),(VIEW,page)]:
        if check:
            require(path.read_text("utf8")==value,f"Regenerate {path.name}")
        else:
            path.write_text(value,"utf8",newline="\n")
    print("17 common + 5 local SPI radio, 18 UART bench, 23 unique MCU contacts, 5 independent exterior signals",
          "including SDK macros" if check_sdk else "")


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check",action="store_true")
    ap.add_argument("--sdk",action="store_true",help="Additionally read the SDK used for the FRDM fixture")
    opt=ap.parse_args()
    build(opt.check,opt.sdk)
