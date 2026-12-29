"""C only. Trial wire positions for a detachable loom and an unselected compact controller."""
import csv
from math import hypot

from board_geometry import require
from body_harness_data import Lead, rounded_path, tube
from build_drive_mount import pack_mesh
from build_mechanical_model import Vec
from check_harness_continuity import C_HARNESS, C_ECHO, checks

PITCH = 1.075
XH_OD = 1.0
SH_OD = .65
SLOT = 4.8
EC_RADIUS = 5.1
SIGNALS = {
    "J402": ["PGND", "PWM_L", "DIR_L", "PWM_R", "DIR_R", "DRV_PWR_GOOD",
             "EN_ECHO", "LEFT_A", "RIGHT_A"],
    "J101": ["GND", "RUN_REQ", "CTRL_HEARTBEAT", "ARMED_Q", "START_PERMIT",
             "FAULT_N", "SAFE_LOOP_OK"],
    "J106": ["GND", "IMU_SCL", "IMU_SDA"],
}


def bezier(p, u, v, q, steps=32):
    for i in range(steps):
        t = i / steps
        k = 1 - t
        yield p*(k**3) + u*(3*k*k*t) + v*(3*k*t*t) + q*(t**3)


def min_radius(points):
    """Lower observed circumradius of triples, not a guarantee for the real cable."""
    estimates = []
    for a, b, c in zip(points, points[1:], points[2:]):
        sine = (b-a).unit().cross((c-b).unit()).length()
        if sine > 1e-6:
            estimates.append((c-a).length()/(2*sine))
    return min(estimates)


def plug(boards, ref, pin):
    b = boards["PCB3" if ref == "J402" else "PCB1"]
    z = b["board"][0]
    p = b["pads"][f"{ref}_{pin}"]
    require(p["net"] == ("EN_ECHO" if ref == "J101" and pin == 10 else SIGNALS[ref][pin-1]),
            f"Wrong C pin {ref}-{pin}")
    x, y = p["pos"]
    if ref == "J402":
        return Vec(z+9.8, x, y-8)
    if ref == "J106":
        _, y0, _, y1 = b["parts"][ref]["bounds"]
        return Vec(x-15, (y0+y1)/2, z+6)
    return Vec(x-15, y, z+9.8)


def power_signals(boards, trunk):
    """Nine conductors in parallel-transported frames, then a separate return to PCB1."""
    center, _ = rounded_path(trunk["path"], trunk["bend"])
    # Retain the second turn and all subsequent corners of the B central guide.
    start = next(i for i, v in enumerate(center) if (v-Vec(51, -25, -4)).length() < 1e-4)
    run = [Vec(51, -22, -4), *center[start:]]
    tangents = [(b-a).unit() for a, b in zip(run, run[1:])]
    normals = [tangents[0], *((a+b).unit() for a, b in zip(tangents, tangents[1:])), tangents[-1]]
    u = Vec(1, 0, 0)
    frames = []
    for n in normals:
        u = (u-n*u.dot(n)).unit()
        frames.append((u, n.cross(u)))
    for i in range(9):
        p = plug(boards, "J402", i+1)
        path = [s + x*((i//3-1)*PITCH) + h*((i%3-1)*PITCH)
                for s, (x, h) in zip(run, frames, strict=True)]
        inlet = bezier(p, p+Vec(10+i*.5, 0, 0), path[0]+Vec(0, 8+i*1.25, 0), path[0])
        if i == 6:
            v = path[-1]
            e = plug(boards, "J101", 10)
            ext, _ = rounded_path([(3.5, v.y, v.z), (-6.6, v.y, v.z), (-6.6, 11.6, -8.6),
                                   (e.x, e.y, -10.85), e], EC_RADIUS)
            path[-1:] = ext
        yield "J402", i+1, [*inlet, *path]


def routes(boards, trunk):
    yield from power_signals(boards, trunk)
    for i in range(7):
        p = plug(boards, "J101", i+1)
        q, _ = rounded_path([p, (p.x, p.y, -12.6), (-22.2+i*1.51, 4, -12.6)], 4)
        yield "J101", i+1, q
    for i in range(3):
        p = plug(boards, "J106", i+1)
        q, _ = rounded_path([p, (p.x, p.y, -12.6), (-22-i, -4+.4*i, -12.6)], 3)
        yield "J106", i+1, q


def branch_data(boards, trunk):
    destinations = {k: v for h in (C_HARNESS, "J106-FRDM") for k, v, expected in checks(h)
                    if expected == "closed"}
    require(destinations.pop(C_ECHO[0]) == C_ECHO[1], "Lost independent EC")
    destinations[C_ECHO[1]] = C_ECHO[0]
    rows = []
    od = 2*hypot(PITCH, PITCH) + XH_OD
    require(od <= trunk["diameter"] < SLOT and PITCH > XH_OD, "No room for nine XH leads")
    for ref, pin, points in routes(boards, trunk):
        n = 3 if ref == "J402" else 1
        name = f"PCB{n} {ref}-{pin}"
        diameter = SH_OD if ref == "J106" else XH_OD
        radius = min_radius(points)
        signal = SIGNALS[ref][pin-1]
        minimum = 3 if ref == "J106" else 4 if ref == "J101" else 5
        require(radius > minimum-.001, f"Tight {name} curve")
        item = Lead(name, "control", diameter/2, radius, tuple(points))
        length = sum((a-b).length() for a, b in zip(points, points[1:]))
        # The FRDM references are for continuity only. These endpoints do not model the EVK.
        rows.append({"name": name, "ref": ref, "n": n, "signal": signal, "far": destinations.pop(name),
                     "length": round(length, 2), "radius": round(radius, 3), "diameter": diameter,
                     "path": [[round(v, 5) for v in p] for p in points],
                     "nominal": pack_mesh(tube(item, points, diameter/2)),
                     "margin": pack_mesh(tube(item, points, diameter/2+1))})
    require(not destinations and len(rows) == 19, "Incomplete control wiring")
    return {"rows": rows, "pitch": PITCH, "bundle_od": round(od, 5), "slot": SLOT}


def wire_card(file, control):
    with file.open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(["C 版起点", "信号", "通断表另一端", "建模终点", "试排中心线折长mm", "假定绝缘外径mm",
                         "相邻三点最小外接圆半径mm", "轨迹采样mm (X前 Y左 Z上)", "限用"])
        for row in control["rows"]:
            name = {"DIR_L": "LEFT_B (DIR_L)", "DIR_R": "RIGHT_B (DIR_R)"}.get(row["signal"], row["signal"])
            path = " → ".join("("+", ".join(map(str, xyz))+")" for xyz in row["path"])
            writer.writerow([row["name"], name, row["far"], "PCB1 J101-10，直通" if name == "EN_ECHO"
                             else "小核心板上方，未选接口，不含 FRDM 飞线", row["length"], row["diameter"],
                             row["radius"], path, "按实物量弯曲、压接、线夹和余量，禁止照表裁线"])
