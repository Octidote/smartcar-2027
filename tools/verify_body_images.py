"""Check the six archived RT1186 RAM images, including the steering A/B pair."""
import json
import struct
from hashlib import sha256
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
BUILD="firmware/body/build/"
MANIFEST=BUILD+"rt1186-build.json"
ARC=BUILD+"interior-arc/rt1186-bench.elf"
REDUCED=BUILD+"interior-arc10/rt1186-bench.elf"


def regions(data):
    if data[:7]!=b"\x7fELF\x01\x01\x01" or struct.unpack_from("<HH",data,16)!=(2,40):
        raise ValueError("Expected an ARM ELF32 executable")
    entry,offset=struct.unpack_from("<II",data,24)
    stride,count=struct.unpack_from("<HH",data,42)
    if stride!=32 or offset+stride*count>len(data):
        raise ValueError("Invalid program headers")
    result={}
    for j in range(count):
        kind,start,addr,load,length,size,flags,_=struct.unpack_from("<8I",data,offset+j*stride)
        if kind!=1:
            continue
        if addr in result or start+length>len(data) or size<length:
            raise ValueError("Invalid load segment")
        result[addr]=(load,size,flags,data[start:start+length])
    if sorted(result)!=[0x0ffe0000,0x0ffe0400,0x20000000]:
        raise ValueError("Unexpected RAM layout")
    for addr,(load,size,flags,b) in result.items():
        end={0x0ffe0000:0x0ffe0400,0x0ffe0400:0x10000000,0x20000000:0x20020000}[addr]
        if addr+size>end or load<0x0ffe0000 or load+len(b)>0x10000000:
            raise ValueError("Segment outside the expected bench RAM")
    sp,reset=struct.unpack_from("<II",result[0x0ffe0000][3])
    if not 0x20000000<sp<=0x20020000 or reset!=entry or entry!=0x0ffe0401:
        raise ValueError("Invalid startup vectors")
    return result


def describe(data):
    return dict(sha256=sha256(data).hexdigest(),entry_point="0x0ffe0401",
                load_regions=[dict(address=hex(addr),memory_bytes=r[1]) for addr,r in regions(data).items()])


def compare_images(a,b):
    before,after=regions(a),regions(b)
    code=0x0ffe0400
    for address in before:
        if before[address][:3]!=after[address][:3] or (address!=code and before[address]!=after[address]):
            raise ValueError("The observation images use different layouts or data")
    x,y=before[code][3],after[code][3]
    differences=[i for i,(u,v) in enumerate(zip(x,y,strict=True)) if u!=v]
    if len(differences)!=1:
        raise ValueError("Expected a single changed coefficient")
    pos=differences[0]&~3
    if x[pos:pos+4]!=struct.pack("<f",.4) or y[pos:pos+4]!=struct.pack("<f",.1):
        raise ValueError("Unexpected steering coefficient")
    return code+pos


def verify(root=ROOT):
    manifest=json.loads((root/MANIFEST).read_bytes())
    for path,digest in manifest["sources"].items():
        if sha256((root/path).read_bytes()).hexdigest()!=digest:
            raise ValueError("Source mismatch: "+path)
    for path,record in manifest["images"].items():
        if dict(options=record["options"],**describe((root/path).read_bytes()))!=record:
            raise ValueError("Image mismatch: "+path)
    for name,options in [(ARC,["--shadow-interior-arc"]),(REDUCED,["--shadow-interior-arc","--shadow-arc-percent","10"])]:
        if manifest["images"][name]["options"]!=options:
            raise ValueError("Unexpected comparison build mode")
    return dict(sources=len(manifest["sources"]),images=len(manifest["images"]),
                coefficient_addr=hex(compare_images((root/ARC).read_bytes(),(root/REDUCED).read_bytes())))


if __name__=="__main__":
    print(json.dumps(verify(),indent=2))
