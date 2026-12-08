"""Scratch for TF48.1: redraw the rooms picture from the saved map and its rooms file alone."""

import os
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

run, src, out = sys.argv[1], sys.argv[2], sys.argv[3]
maps = os.path.expanduser("~/.dome/slam_maps")
meta = yaml.safe_load(Path(f"{maps}/{run}.yaml").read_text())
res = meta["resolution"]
ox, oy = meta["origin"][:2]
doc = yaml.safe_load(Path(f"{src}/{run}.rooms.yaml").read_text())
pgm = cv2.flip(cv2.imread(f"{maps}/{run}.pgm", cv2.IMREAD_UNCHANGED), 0)
free, occ = pgm >= 250, pgm <= 5
H = pgm.shape[0]
cell = lambda xy: (int((xy[0] - ox) / res), int((xy[1] - oy) / res))
cut = free.astype(np.uint8)
for d in doc["doors"]:
    cv2.line(cut, cell(d["ends"][0]), cell(d["ends"][1]), 0, 2)
n, lab = cv2.connectedComponents(cut, connectivity=4)
S = 5
img = np.full(pgm.shape + (3,), 150, np.uint8)
img[free] = 255
tint = [(255, 215, 200), (200, 235, 205), (205, 215, 255), (200, 240, 245)]
ink = (150, 0, 120)
px = lambda xy: (int(((xy[0] - ox) / res) * S), int((H - (xy[1] - oy) / res) * S))
areas = {}
for k, r in enumerate(doc["rooms"]):
    c, w = cell(r["centroid"])
    ys, xs = np.nonzero(lab > 0)
    i = int(
        np.argmin((xs - c) ** 2 + (ys - w) ** 2)
    )  # the free cell nearest the centroid names the room
    room = lab == lab[ys[i], xs[i]]
    img[room] = tint[k % 4]
    areas[r["id"]] = round(float(room.sum()) * res * res, 1)
img[occ] = 30
img = cv2.flip(cv2.resize(img, None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST), 0)
for d in doc["doors"]:
    cv2.line(img, px(d["ends"][0]), px(d["ends"][1]), (0, 0, 230), 4)
    m = px(d["centre"])
    cv2.putText(
        img,
        f"{d['id']}  {d['width_m']:.2f} m",
        (m[0] + 14, m[1] + 5),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 0, 200),
        2,
    )
for r in doc["rooms"]:
    c = px(r["centroid"])
    cv2.drawMarker(img, c, ink, cv2.MARKER_TILTED_CROSS, 12, 2)
    cv2.putText(
        img, r["id"], (c[0] + 10, c[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 1.0, ink, 2
    )
    cv2.putText(
        img,
        f"{r['area_m2']:.1f} m2",
        (c[0] + 10, c[1] + 18),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        ink,
        2,
    )
o = px((0.0, 0.0))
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
bw = int(1.0 / res * S)
cv2.rectangle(img, (14, img.shape[0] - 24), (14 + bw, img.shape[0] - 18), (0, 0, 0), -1)
cv2.putText(
    img, "1 m", (14, img.shape[0] - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2
)
cv2.putText(img, run, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2)
cv2.imwrite(f"{out}/{run}.rooms.png", img)
print(
    run,
    "redrawn from the file; flooded areas",
    areas,
    "| file says",
    {r["id"]: r["area_m2"] for r in doc["rooms"]},
)
