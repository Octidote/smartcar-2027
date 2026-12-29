"""Predict where fixed yaw shifts the forward gap. Use the unchanged linked SWC1 estimator.
All rows are synthetic. Heading conversion after SWC1 is offline, with a stationary body.
"""
import argparse
import csv
from io import StringIO
from math import remainder
from statistics import median

from check_pcb2_side import DISTANCES, ROOT, adjacent, execute, make_model, outlines, require, trace, windows

SAVED = ROOT / "test/pcb2-yaw-arm.csv"
YAW = (0., -22.5)
SWEEP = (250, 275, 300, 350, 400, 600)
ANGLES = tuple(k/2 for k in range(-20,21))


def rays():
    model = make_model()
    variant, polygon = next(outlines())
    require(variant == "stock", "Ordering")
    height = model["presets"]["240"]-model["windows"][0][4]
    layout = tuple(windows(model, polygon, (0,0,0)))
    return lambda distance, bearing: trace(layout, polygon, height, distance, bearing)


def compare():
    """Count 720 equally spaced body angles. Repeat independently at the second mounting angle."""
    ray = rays()
    for distance in DISTANCES:
        a, b = [[ray(distance, i/2-mount)[1] for i in range(720)] for mount in YAW]
        require(a[45:]+a[:45] == b, "A flat, centred mount must only rotate coverage")
        arc = [int(sum(adjacent(masks[k]) for k in range(-20,21))) for masks in (a,b)]
        yield distance, *arc, sum(map(adjacent,a))


def batch(ray, mount):
    requests = []
    for distance in SWEEP:
        for body in ANGLES:
            head = body-mount
            mask, reserved, _, gains = ray(distance, head)
            requests.append((dict(distance_mm=distance, body_deg=body, head_deg=head,
                                  nominal=mask, reserve5=reserved), gains))
    # Same independent noise and carrier phase at matching poses. Retain four dark controls.
    requests += [(dict(distance_mm="",body_deg="",head_deg="",nominal=0,reserve5=0),[0.]*8)]*4
    return requests


def render():
    ray = rays()
    output = StringIO()
    writer = None
    for mount in YAW:
        poses = batch(ray, mount)
        summary, rows = execute([(q["nominal"],g,i) for i,(q,g) in enumerate(poses)])
        require(not summary["interference"], "Check interference")
        for index, ((pose,_), obs) in enumerate(zip(poses,rows,strict=True), 1):
            seen = obs["detected"]
            require(bool(seen) == adjacent(pose["nominal"]), "Review detection")
            reading = obs["bearing_deg"]
            # Do not change any calibration or motor setting in the hardware.
            converted = remainder(reading+mount,360) if seen else None
            angle = pose["body_deg"]
            result = dict(synthetic=1,mount_deg=mount,window=index,**pose,detected=seen,
                          observed_head_deg=round(reading,5) if seen else "",
                          projected_body_deg=round(converted,5) if seen else "",
                          err_as_zero_deg=round(abs(remainder(reading-angle,360)),5) if seen else "",
                          error_deg=round(abs(remainder(converted-angle,360)),5) if seen else "")
            if writer is None:
                writer = csv.DictWriter(output, fieldnames=list(result), lineterminator="\n")
                writer.writeheader()
            writer.writerow(result)
    return output.getvalue()


def describe(table):
    rows = list(csv.DictReader(StringIO(table)))
    for d in SWEEP:
        for mount in YAW:
            hits = [r for r in rows if r["distance_mm"] == str(d)
                    and float(r["mount_deg"]) == mount and int(r["detected"])]
            for use_margin in (False,True):
                group = [r for r in hits if not use_margin or adjacent(int(r["reserve5"]))]
                if not group:
                    print(d,mount,use_margin,0)
                    continue
                err = [float(r["error_deg"]) for r in group]
                stale = [float(r["err_as_zero_deg"]) for r in group]
                print(d,mount,use_margin,len(group),
                      "median/max, stale max",round(median(err),3),max(err),max(stale),
                      "center",next((r["projected_body_deg"] for r in group if not float(r["body_deg"])),None))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--write",action="store_true")
    args = p.parse_args()
    print("distance, forward pairs 0/-22.5, full pairs with 5mm reserve",list(compare()))
    data = render()
    if args.write:
        SAVED.write_text(data, encoding="ascii", newline="\n")
    else:
        require(SAVED.read_text(encoding="ascii") == data, "Yaw sweep changed")
    describe(data)
    print("No physical test. No firmware settings changed.")
