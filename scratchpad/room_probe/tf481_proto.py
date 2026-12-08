"""Scratch for TF48.1: a hand-made rooms-and-doors file and picture for one saved map."""

import datetime
import os
import sys
from pathlib import Path

import cv2
import networkx as nx
import numpy as np
import yaml

sys.path.insert(0, "/home/pitosalas/ros2_ws/src/dome_nav/scratchpad/room_probe")
import probe

RES = 0.05
NECK_HALF_MAX_M = 0.75
SIDE_MIN_M2 = 4.0
CUT_MAX_M = 1.6
run, out = sys.argv[1], sys.argv[2]
meta = yaml.safe_load(
    Path(os.path.expanduser(f"~/.dome/slam_maps/{run}.yaml")).read_text()
)
ox, oy = meta["origin"][0], meta["origin"][1]
pgm = cv2.flip(
    cv2.imread(
        os.path.expanduser(f"~/.dome/slam_maps/{run}.pgm"), cv2.IMREAD_UNCHANGED
    ),
    0,
)
grid = np.full(pgm.shape, -1, np.int16)
grid[pgm >= 250] = 0
grid[pgm <= 5] = 100


def world(col, row):
    return [
        round(float(ox + (float(col) + 0.5) * RES), 2),
        round(float(oy + (float(row) + 0.5) * RES), 2),
    ]


def parts_of(free):
    n, lab, st, _ = cv2.connectedComponentsWithStats(
        free.astype(np.uint8), connectivity=4
    )
    return [
        i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] * RES * RES >= SIDE_MIN_M2
    ], lab


work, _, _ = probe.working_free(grid, True)
dist = cv2.distanceTransform(work.astype(np.uint8), cv2.DIST_L2, 5) * RES
skel = probe.thinning(work)
skel &= dist >= probe.ROBOT_RADIUS_M
g = probe.pixel_graph(skel)
g = probe.prune_spurs(g.subgraph(max(nx.connected_components(g), key=len)).copy(), dist)
chains, _ = probe.chains(g)
cands = []
for ch in chains:
    if len(ch) < 5:
        continue
    cl = np.array([dist[p] for p in ch])
    for i in range(2, len(cl) - 2):
        if cl[i] == cl[max(0, i - 8) : i + 9].min() and cl[i] <= NECK_HALF_MAX_M:
            cands.append((cl[i], ch[i]))
cands.sort(key=lambda t: t[0])
free = work.copy()
base, _ = parts_of(free)
cuts = []
for _, (y, x) in cands:
    (x1, y1), (x2, y2) = probe.cut_line(work, y, x)
    w = float(np.hypot(x2 - x1, y2 - y1)) * RES
    if w > CUT_MAX_M:
        continue
    trial = free.astype(np.uint8)
    cv2.line(trial, (x1, y1), (x2, y2), 0, 2)
    p, _ = parts_of(trial.astype(bool))
    if len(p) > len(base):
        free = trial.astype(bool)
        base = p
        cuts.append(((x1, y1), (x2, y2), w))
parts, lab = parts_of(free)
seeds = np.ones(work.shape, np.uint8)
part_of = np.zeros(work.shape, np.int32)
for k, i in enumerate(parts, 1):
    seeds[lab == i] = 0
    part_of[lab == i] = k
_, near = cv2.distanceTransformWithLabels(
    seeds, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL
)
ys, xs = np.nonzero(seeds == 0)
lut = np.zeros(near.max() + 1, np.int32)
lut[near[ys, xs]] = part_of[ys, xs]
labels = np.where(work, lut[near], 0)
# rooms, largest first
order = sorted(range(1, len(parts) + 1), key=lambda k: -(labels == k).sum())
rid = {k: f"R{n}" for n, k in enumerate(order, 1)}
rooms = []
for k in order:
    m = (labels == k).astype(np.uint8)
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    c = max(cs, key=cv2.contourArea)
    poly = cv2.approxPolyDP(c, 3.0, True)[:, 0, :]
    ry, rx = np.nonzero(m)
    rooms.append(
        {
            "id": rid[k],
            "area_m2": round(float(m.sum()) * RES * RES, 1),
            "centroid": world(rx.mean(), ry.mean()),
            "doors": [],
        }
    )
doors = []
for n, ((x1, y1), (x2, y2), w) in enumerate(cuts, 1):
    mx, my = (x1 + x2) / 2, (y1 + y2) / 2
    vx, vy = (y2 - y1), -(x2 - x1)
    nrm = np.hypot(vx, vy)
    vx, vy = vx / nrm, vy / nrm
    sides = []
    for s in (1, -1):
        for step in range(2, 12):
            cx, cy = round(mx + s * vx * step), round(my + s * vy * step)
            if (
                0 <= cy < labels.shape[0]
                and 0 <= cx < labels.shape[1]
                and labels[cy, cx]
            ):
                sides.append(rid[int(labels[cy, cx])])
                break
    d = {
        "id": f"D{n}",
        "width_m": round(w, 2),
        "centre": world(mx, my),
        "ends": [world(x1, y1), world(x2, y2)],
        "joins": sorted(set(sides)),
    }
    doors.append(d)
    for r in rooms:
        if r["id"] in d["joins"]:
            r["doors"].append(d["id"])
doc = {
    "map": run,
    "frame": "map",
    "built": datetime.date.today().isoformat(),
    "resolution_m": RES,
    "free_area_m2": round(float((grid == 0).sum()) * RES * RES, 1),
    "rooms": rooms,
    "doors": doors,
}


class Flow(list):
    pass


yaml.add_representer(
    Flow,
    lambda dmp, v: dmp.represent_sequence("tag:yaml.org,2002:seq", v, flow_style=True),
)


def flow(o):
    if isinstance(o, dict):
        return {k: flow(v) for k, v in o.items()}
    if isinstance(o, list):
        return (
            Flow(o)
            if o and all(not isinstance(v, (dict, list)) for v in o)
            else [flow(v) for v in o]
        )
    return o


Path(f"{out}/{run}.rooms.yaml").write_text(
    yaml.dump(flow(doc), sort_keys=False, width=100)
)
# picture
S = 5
H = grid.shape[0]
img = np.full(grid.shape + (3,), 150, np.uint8)
img[grid == 0] = 255
tint = [(255, 215, 200), (200, 235, 205), (205, 215, 255), (200, 240, 245)]
for n, k in enumerate(order):
    img[labels == k] = tint[n % 4]
img[grid >= 65] = 30
img = cv2.flip(cv2.resize(img, None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST), 0)
px = lambda c, r: (int(c * S + S / 2), int((H - 1 - r) * S + S / 2))
ink = (150, 0, 120)
for ((x1, y1), (x2, y2), w), d in zip(cuts, doors):
    cv2.line(img, px(x1, y1), px(x2, y2), (0, 0, 230), 4)
    mx, my = px((x1 + x2) / 2, (y1 + y2) / 2)
    cv2.putText(
        img,
        f"{d['id']}  {d['width_m']:.2f} m",
        (mx + 14, my + 5),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 0, 200),
        2,
    )
for r, k in zip(rooms, order):
    ry, rx = np.nonzero(labels == k)
    cx, cy = px(rx.mean(), ry.mean())
    cv2.putText(img, r["id"], (cx - 20, cy), cv2.FONT_HERSHEY_SIMPLEX, 1.0, ink, 2)
    cv2.putText(
        img,
        f"{r['area_m2']:.1f} m2",
        (cx - 36, cy + 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        ink,
        2,
    )
# map origin and 1 m scale bar
oc, orow = -ox / RES, -oy / RES
if 0 <= oc < grid.shape[1] and 0 <= orow < H:
    o = px(oc, orow)
    cv2.drawMarker(img, o, (0, 120, 0), cv2.MARKER_CROSS, 16, 2)
    cv2.putText(
        img,
        "map origin (0, 0)",
        (o[0] + 10, o[1] - 8),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (0, 120, 0),
        1,
    )
bw = int(1.0 / RES * S)
cv2.rectangle(img, (14, img.shape[0] - 24), (14 + bw, img.shape[0] - 18), (0, 0, 0), -1)
cv2.putText(
    img, "1 m", (14, img.shape[0] - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2
)
cv2.putText(img, run, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2)
cv2.imwrite(f"{out}/{run}.rooms.built.png", img)
print(Path(f"{out}/{run}.rooms.yaml").read_text())
