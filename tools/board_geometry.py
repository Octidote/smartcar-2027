"""Local geometry for the two EasyEDA Pro designs. Dimensions in mm.

Keep the archived sample independent from later fit experiments. Use EPRU
layer 48 for nominal housing outlines, actual probe records for all pad
centres and PAD_NET to resolve the exporter's anonymous net names.
"""
from collections import Counter
from dataclasses import dataclass
import json
import math
from pathlib import Path

import shapely as geo
from shapely import affinity

import verify_competition_boards as review
import verify_pcb_manufacturing as pcb
from board_artwork import require


ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT / "hardware/PCB/装配间距修订"
SAMPLE = ROOT / "hardware/PCB/PCB2-单路透光打样/PCB2.zip"
SAMPLE_HASH = "3546ba2c65a70acb576afc82f7749635e22f9adc5d179a9337652e6c2909b84e"
MIL = 0.0254
COMPONENT_FIELDS = "COMPONENT_NO COMPONENT_NAME LAYER X_COORDINATE Y_COORDINATE ANGLE".split()
PIN_FIELDS = ("PIN_NO PIN_NAME PIN_X PIN_Y LAYER PIN_TYPE NET_NAME NET_TYPE PAD_SHAPE "
              "PAD_SIZEX PAD_SIZEY HOLE_SIZE HOLE_LEN PAD_ANGLE").split()


def xy(x, y):
    return (round((x - 4000) * MIL, 9), round((y - 4000) * MIL, 9))


def transform(shape, point, angle):
    if angle % 360:
        shape = affinity.rotate(shape, angle, origin=(0, 0))
    return affinity.translate(shape, *point)


def polygon(path, *, absolute=False):
    if isinstance(path[0], list):
        path, = path
    require(path[2] == "L" and len(path) % 2 == 1, "Expected straight polygon")
    coords = path[:2] + path[3:]
    points = zip(coords[::2], coords[1::2], strict=True)
    poly = geo.Polygon([xy(x, y) if absolute else (x*MIL, y*MIL) for x, y in points])
    require(poly.is_valid and poly.area > 0, "Malformed polygon")
    return poly


def housing(footprint):
    outline, = [record["path"] for (kind, _), record in footprint.items()
                if kind in ("FILL", "POLY") and record["layerId"] == 48]
    if "ARC" in outline:
        # Conservative box around the lens, not a generic LED substitution.
        require(footprint["META", "META"]["title"].startswith("LED-SMD_L3.0-W2.0-"),
                "Unknown housing arc")
        return geo.box(-1.5, -.15, 1.5, 1.851)
    return polygon(outline)


def land_shape(kind, width, height, footprint):
    if kind == "P":
        pad, = [r for (k, _), r in footprint.items()
                if k == "PAD" and r["defaultPad"]["padType"] == "POLYGON"]
        # Custom paths use package coordinates. The flying-probe centre can be offset.
        return affinity.translate(polygon(pad["defaultPad"]["path"]),
                                  -pad["centerX"]*MIL, -pad["centerY"]*MIL)
    require(min(width, height) > 0, "Empty pad")
    if kind == "R":
        return geo.box(-width/2, -height/2, width/2, height/2)
    require(kind in ("C", "O"), f"Unknown land shape {kind}")
    if kind == "C" or abs(width - height) < .00001:
        return geo.Point(0, 0).buffer(max(width, height)/2, quad_segs=32)
    x, y = max(0, width-height)/2, max(0, height-width)/2
    return geo.LineString([(-x, -y), (x, y)]).buffer(min(width, height)/2, quad_segs=32)


@dataclass(frozen=True)
class Contact:
    key: str
    ref: str
    pos: tuple[float, float]
    net: str
    layer: int  # 0 = plated through hole, 1 = top, 2 = bottom
    bore: float
    shape: geo.Geometry


def from_via(key, record, pos=None, net=None):
    point = pos or xy(record["centerX"], record["centerY"])
    return Contact(key, "", point, net or record["netName"], 0, MIL * record["holeDiameter"],
                   geo.Point(point).buffer(MIL * record["viaDiameter"]/2, quad_segs=32))


def read_source(path):
    return pcb.load_documents(path, board_records=(*pcb.BOARD_LAYOUT, "LINE"),
                              footprint_records=(*pcb.FOOTPRINT_LAYOUT, "VIA"))


def assembly_data():
    return pcb.read_assembly_bom((ROOT / pcb.ASSEMBLY_BOM).read_bytes())


class Board:
    """One named board. The same named part on another board is independent."""

    def __init__(self, name, docs, files, assembly):
        self.name = name
        self.records = records = docs["PCB", pcb.BOARDS[name][0]]
        self.files = files
        self.stats = pcb.inspect_baseline_board(name, files, assembly)
        self.description = {ref: row for (board, ref), row in assembly.items() if board == name}
        self.outline, = [polygon(r["path"], absolute=True) for (k, _), r in records.items()
                         if k == "POLY" and r["layerId"] == 11]
        self.mounts = {r["num"]: (xy(r["centerX"], r["centerY"]), MIL * r["hole"]["width"])
                       for (k, _), r in records.items() if k == "PAD" and r["hole"]}
        self.vias = {i: from_via(i, r) for (k, i), r in records.items() if k == "VIA"}
        probe = json.loads(files["FlyingProbeTesting.json"])
        require(probe["components"]["fields"] == COMPONENT_FIELDS and probe["pins"]["fields"] == PIN_FIELDS,
                "Flying-probe field order changed")
        designators = [r for (k, _), r in records.items() if k == "ATTR" and r["key"] == "Designator"]
        self.ids = {r["value"]: r["parentId"] for r in designators}
        self.visible = {r["value"] for r in designators if r["valueVisible"]}
        packages = {r["parentId"]: docs["FOOTPRINT", r["value"]] for (k, _), r in records.items()
                    if k == "ATTR" and r["key"] == "Footprint"}
        self.positions, self.side, self.bodies = {}, {}, {}
        for _, ref, layer, x, y, angle in probe["components"]["rows"]:
            if ref == "TPJLC":
                continue
            uid = self.ids[ref]
            component = records["COMPONENT", uid]
            side = {"T": 1, "B": 2}[layer]
            point = xy(x, y)
            require(side == component["layerId"] and math.dist(point, xy(component["x"], component["y"])) < .001
                    and abs(math.remainder(component["angle"]-angle, 360)) < .01, f"{ref} probe placement differs")
            self.positions[ref] = (*point, angle % 360)
            self.side[ref] = side
            self.bodies[ref] = transform(housing(packages[uid]), point, angle)
        require(self.positions.keys() == self.description.keys(), "Incomplete component positions")
        self.pads = self._resolve_pads(probe["pins"]["rows"], packages)
        self._add_package_vias(packages)

    def _resolve_pads(self, rows, packages):
        mapping = {}
        for (kind, key), record in self.records.items():
            if kind == "PAD_NET" and record["padNet"]:
                _, uid, number, *_ = json.loads(key)
                require(mapping.setdefault((uid, number), record["padNet"]) == record["padNet"],
                        f"Conflicting net on {uid}.{number}")
        pads, seen, names = {}, {}, {}
        for row in rows:
            _, key, x, y, side, style, alias, _, shape, w, h, bore, length, angle = row
            require(bore == length, f"{key} expected a round hole")
            ref, number = key.rsplit("_", 1)
            if key in seen:
                if style == "DIP" and seen[key] == row[1:]:
                    continue  # flying-probe report lists both faces of each PTH
                require(key == "J106_0" and self.name == "PCB1", f"Repeated pad {key}")
                key += "b"  # second mechanical hold-down
                require(key not in seen, "Unexpected mechanical hold-down")
            seen[key] = row[1:]
            uid = self.ids.get(ref)
            net = mapping.get((uid, number), alias)
            require(names.setdefault(alias, net) == net, f"{key} conflicting flying-probe net")
            require(alias == net or alias.startswith("NET_"), f"Named net mismatch on {key}")
            point = xy(x, y)
            copper = land_shape(shape, w*MIL, h*MIL, packages.get(uid))
            layer = 0 if style == "DIP" else {"T": 1, "B": 2}[side]
            pads[key] = Contact(key, ref, point, net, layer, bore*MIL, transform(copper, point, angle))
        counts = Counter(p.net for p in pads.values())
        require(all(count == 1 for net, count in counts.items() if net.startswith("NET_")),
                "Unresolved nets with more than one land")
        return pads

    def _add_package_vias(self, packages):
        # Revision A embeds four holes in the U102 exposed pad.
        for ref, (x, y, angle) in self.positions.items():
            for (kind, vid), record in packages[self.ids[ref]].items():
                if kind != "VIA":
                    continue
                point = transform(geo.Point(record["centerX"]*MIL, record["centerY"]*MIL), (x, y), angle)
                pad, = [p for p in self.pads.values() if p.ref == ref and p.shape.contains(point)]
                key = f"{ref}_{vid}"
                self.vias[key] = from_via(key, record, (point.x, point.y), pad.net)


def source_pair():
    """Verify both immutable inputs, including the actual ordered PCB2 files."""
    assembly = assembly_data()
    meta = json.loads((FOLDER / "装配基线.json").read_text("utf8"))
    expected = {meta["project"], meta["portable"], *(name + ".zip" for name in pcb.BOARDS)}
    require(meta["review_only"] is True and meta["revision"] == "B" and expected == meta["files"].keys(),
            "Unexpected revision or file list")
    require(all(Path(key).name == key for key in expected), "Expected local filenames")
    payload = {name: review.read_checked(FOLDER / name, digest) for name, digest in meta["files"].items()}
    first = json.loads((review.FOLDER / "审查基线.json").read_text("utf8"))
    review.read_checked(review.FOLDER / first["portable"], first["files"][first["portable"]])
    before = read_source(review.FOLDER / first["portable"])
    after = read_source(FOLDER / meta["portable"])
    pcb.verify_assembly(assembly, before)
    pcb.verify_assembly(assembly, after)
    for name, (uid, *_) in pcb.BOARDS.items():
        filename = name + ".zip"
        original = pcb.read_gerbers(review.read_checked(review.FOLDER / filename, first["files"][filename]))
        if name == "PCB2":
            ordered = pcb.read_gerbers(review.read_checked(SAMPLE, SAMPLE_HASH))
            review.same_layers(original, ordered, ())
            original = ordered
        review.check_marks(after["PCB", uid])
        pcb.verify_layout(meta["layouts"], after, name, uid, None)
        yield (Board(name, before, original, assembly),
               Board(name, after, pcb.read_gerbers(payload[filename]), assembly))
