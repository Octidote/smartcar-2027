"""Resolve plated holes and same-layer copper connected components from actual plots.

All tolerances below are geometric reader tolerances for this export profile,
not PCB-fabrication design rules or estimates of high-current performance.
"""
from collections import defaultdict
import math

import shapely as geo

import verify_pcb_manufacturing as pcb
from board_artwork import ORIGIN, merge, read_plots, require, split_plot

LAYERS = (
    (1, pcb.COPPER), (2, "Gerber_BottomLayer.GBL"),
    (15, "Gerber_InnerLayer1.G1"), (16, "Gerber_InnerLayer2.G2"),
)


def polygons(shape):
    if shape.geom_type == "Polygon":
        if not shape.is_empty:
            yield shape
    elif shape.geom_type in ("MultiPolygon", "GeometryCollection"):
        for part in shape.geoms:
            yield from polygons(part)


def disc(coord, diameter):
    return geo.Point(coord).buffer(diameter/2, quad_segs=32)


def local_drills(data, plated):
    return { (round(x-ORIGIN, 6), round(y-ORIGIN, 6)): size
             for (x, y), size in pcb.read_round_drills(data, plated).items() }


def drill_match(records, holes):
    """One-to-one source vs exported centres and drill sizes, including vias."""
    left = dict(holes)
    for key, pos, diameter in records:
        nearby = [pt for pt, d in left.items() if math.dist(pos, pt) < .001 and abs(d-diameter) < .001]
        require(len(nearby) == 1, f"Missing, shifted or repeated drill for {key}")
        del left[nearby[0]]
    require(not left, "Unexpected exported drills")


def drill_image(board):
    plated = local_drills(board.files[pcb.THROUGH], True)
    mounts = local_drills(board.files[pcb.MOUNTS], False) if board.mounts else {}
    via_holes = local_drills(board.files[pcb.VIAS], True)
    require(via_holes.items() <= plated.items(), "Plated vs via drill mismatch")
    drill_match(((k, p.pos, p.bore) for k, p in board.vias.items()), via_holes)
    drill_match(((k, *r) for k, r in board.mounts.items()), mounts)
    drill_match(((k, p.pos, p.bore) for k, p in board.pads.items() if p.bore),
                {pt: d for pt, d in plated.items() if pt not in via_holes})
    return geo.union_all([disc(pt, d) for pt, d in (plated | mounts).items()])


def image_layers(board):
    holes = drill_image(board)
    for side, filename in LAYERS[:board.stats["copper_layers"]]:
        exposures = list(read_plots(board.files[filename]))
        raw = merge(exposures)
        yield side, raw.difference(holes)


def touches(shape, parts, index):
    # Bounds and linear tangency alone are insufficient for a sound contact.
    return [int(i) for i in index.query(shape, predicate="intersects")
            if shape.intersection(parts[i]).area > .00005]


def connect_layer(side, image, contacts, graph, mask=None):
    """Connect pads to a *single* island per layer. Return counts, not graphics."""
    parts = list(polygons(image))
    index = geo.STRtree(parts)
    assigned = {}
    for contact in contacts:
        if contact.layer not in (0, side):
            continue
        links = touches(contact.shape, parts, index)
        require(len(links) == 1, f"{contact.key} has {len(links)} copper contacts on layer {side}")
        island = (side, links[0])
        previous = assigned.setdefault(island, contact.net)
        require(previous == contact.net, f"Short on layer {side} between {previous} and {contact.net}")
        graph[island].add(contact.key)
        graph[contact.key].add(island)
    if mask is not None:
        for window in polygons(mask):
            hits = touches(window, parts, index)
            require(len(hits) == 1 and (side, hits[0]) in assigned,
                    f"Missing or mixed copper at opening on layer {side}, {window.bounds}")
    return len(assigned)


def require_connected(contacts, graph):
    groups = defaultdict(set)
    for contact in contacts:
        require(graph.get(contact.key), f"{contact.key} has no copper")
        groups[contact.net].add(contact.key)
    for net, pads in groups.items():
        if len(pads) == 1:
            continue
        start = min(pads)
        seen = {start}
        queue = [start]
        for node in queue:
            others = graph[node] - seen
            seen.update(others)
            queue.extend(others)
        require(pads <= seen, f"Open on {net} from {start} to {sorted(pads-seen)[:5]}")
    return len(groups)


def connectivity(board):
    contacts = [*board.pads.values(), *board.vias.values()]
    graph, summary = defaultdict(set), {}
    require(len({p.key for p in contacts}) == len(contacts), "Duplicate node key")
    for layer, image in image_layers(board):
        mask = None
        if layer in (1, 2):
            key = pcb.MASK if layer == 1 else "Gerber_BottomSolderMaskLayer.GBS"
            raw_mask = split_plot(board.files[key])["Pad"]
            windows = []
            for window in polygons(raw_mask):
                mounts = [(pt, d) for pt, d in board.mounts.values() if window.contains(geo.Point(pt))]
                if mounts:
                    (pos, diameter), = mounts
                    require(window.within(disc(pos, diameter+.12)) and window.intersection(image).area < .001,
                            "Copper or oversize opening at a mounting hole")
                else:
                    windows.append(window)
            mask = geo.union_all(windows)
        summary[str(layer)] = connect_layer(layer, image, contacts, graph, mask)
    return {"copper_islands_with_contacts": summary, "nets_including_singletons": require_connected(contacts, graph),
            "through_pads": sum(bool(p.bore) for p in board.pads.values()),
            "distinct_lands": len(board.pads), "vias": len(board.vias)}
