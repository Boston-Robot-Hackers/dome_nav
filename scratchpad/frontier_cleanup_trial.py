"""Scratch: which cleanup idea removes the robot maps' fake frontiers? Counts clusters of 10+ cells."""

import base64
import json
import zlib

import cv2
import numpy as np

K4 = np.array([[0, 1, 0], [1, 0, 1], [0, 1, 0]], np.uint8)
RES = 0.05


def load(name):
    with open(f"/tmp/explore-{name}.decisions.jsonl") as records:
        r = [json.loads(line) for line in records][-1]
    mi = r["map_info"]
    return (
        np.frombuffer(zlib.decompress(base64.b64decode(r["map_zlib_b64"])), np.int8)
        .reshape(mi["height"], mi["width"])
        .copy()
    )


def frontier(g):
    return (g == 0) & (cv2.dilate((g == -1).astype(np.uint8), K4) > 0)


def big(front):
    n, lab, st, _ = cv2.connectedComponentsWithStats(
        front.astype(np.uint8), connectivity=8
    )
    keep = [i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= 10]
    return (
        len(keep),
        int(sum(st[i, cv2.CC_STAT_AREA] for i in keep)),
        np.isin(lab, keep),
    )


def fill_pockets(g, max_cells=60):
    g = g.copy()
    unk = (g == -1).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(unk, connectivity=4)
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] <= max_cells:
            g[lab == i] = 0
    return g


def their_cleanup(g, r=1):
    # stand-in for bilateral+threshold: an unknown cell with >=6 of 8 free neighbours becomes free; then dilate free by r; occupied fixed
    g = g.copy()
    free = (g == 0).astype(np.float32)
    nb = (
        cv2.filter2D(
            free, -1, np.ones((3, 3), np.float32), borderType=cv2.BORDER_CONSTANT
        )
        - free
    )
    g[(g == -1) & (nb >= 6)] = 0
    d = (
        cv2.dilate(
            (g == 0).astype(np.uint8),
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)),
        )
        > 0
    )
    g[(g == -1) & d] = 0
    return g


def drop_near_obstacle(g, front, radius_m=0.17):
    dist = cv2.distanceTransform((g <= 0).astype(np.uint8), cv2.DIST_L2, 5) * RES
    return front & (dist > radius_m)


def reachable(g, front):
    # WFD's outer search: keep frontier cells in the largest free component (stand-in for "reachable from the robot")
    _n, lab, st, _ = cv2.connectedComponentsWithStats(
        (g == 0).astype(np.uint8), connectivity=4
    )
    return front & (lab == 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA])))


print(
    f"{'run':10s} {'raw':>9s} {'pockets':>9s} {'theirs':>9s} {'near-obs':>9s} {'pock+near':>10s} {'+reach':>8s}   (clusters of 10+ / cells in them)"
)
pics = []
for name in (
    "2026-12-07-tf477off2",
    "2026-12-07-tf477on2",
    "2026-12-08-base2",
    "2026-12-08-base3",
    "2026-12-08-base4",
):
    g = load(name)
    f0 = frontier(g)
    gp = fill_pockets(g)
    gt = their_cleanup(g)
    v = [
        big(f0),
        big(frontier(gp)),
        big(frontier(gt)),
        big(drop_near_obstacle(g, f0)),
        big(drop_near_obstacle(gp, frontier(gp))),
        big(reachable(gp, drop_near_obstacle(gp, frontier(gp)))),
    ]
    print(f"{name[11:]:10s} " + " ".join(f"{a:3d}/{b:<5d}" for a, b, _ in v))
    img = np.full(g.shape + (3,), 128, np.uint8)
    img[g == 0] = 255
    img[g > 0] = 0
    img[v[0][2]] = (0, 170, 255)
    img[v[5][2]] = (0, 0, 255)
    img = cv2.flip(
        cv2.resize(img, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST), 0
    )
    cv2.imwrite(f"front/after_{name[11:]}.png", img)
