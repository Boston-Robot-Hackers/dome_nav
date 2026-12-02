#!/usr/bin/env python3
# probe.py — scratch: place graph, doors and rooms on a saved grid
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-01
# Updated: 2026-12-01
# Open Source Under MIT license
"""Scratch probe for design-survey.md section 6, step 1 (2026-12-01).

Skeleton of the free space -> place graph -> doors -> rooms, on the last map
snapshot of each run in load.RUNS. Run from this folder: python3 probe.py.
Writes graph_<run>_{raw,clean}.png. Not package code and not tested.

Known flaw: a door's width is reported as twice the clearance at its
narrowest skeleton point, which reads short on an irregular opening (0.9 m
for a real 1.3 m). Measure wall to wall across the opening instead.
"""

import cv2
import networkx as nx
import numpy as np
from load import RUNS, last_grid

RES = 0.05
CLUTTER_MAX_CELLS = 6  # occupied group up to 0.3 m across is clutter
HOLE_MAX_CELLS = 60  # enclosed unknown pocket up to 0.15 m2 is filled
ROBOT_RADIUS_M = 0.17
SPUR_M = 0.5
DOOR_HALF_MIN_M, DOOR_HALF_MAX_M = 0.25, 0.60
DOOR_WIDEN = 1.5  # each side must reach this multiple of the neck
ROOM_MIN_M2 = 1.0


def working_free(grid, erase_clutter):
    free = grid == 0
    occupied = grid >= 65
    erased = 0
    if erase_clutter:
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            occupied.astype(np.uint8), connectivity=8
        )
        for i in range(1, count):
            w, h = stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
            if max(w, h) <= CLUTTER_MAX_CELLS:
                blob = labels == i
                ring = cv2.dilate(blob.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
                ring &= ~blob
                if ring.sum() and (free[ring].mean() > 0.7):
                    free = free | blob
                    erased += 1
    # fill small enclosed non-free pockets (lidar streak gaps)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        (~free).astype(np.uint8), connectivity=4
    )
    filled = 0
    for i in range(1, count):
        if stats[i, cv2.CC_STAT_AREA] <= HOLE_MAX_CELLS:
            blob = labels == i
            if (
                not occupied[blob].any()
                or erase_clutter
                and occupied[blob].mean() < 0.5
            ):
                free = free | blob
                filled += 1
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        free.astype(np.uint8), connectivity=4
    )
    biggest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return labels == biggest, erased, filled


def thinning(mask):
    """Zhang-Suen thinning of a boolean mask."""
    img = np.pad(mask.astype(np.uint8), 1)
    while True:
        removed = 0
        for step in (0, 1):
            p2, p3, p4 = img[:-2, 1:-1], img[:-2, 2:], img[1:-1, 2:]
            p5, p6, p7 = img[2:, 2:], img[2:, 1:-1], img[2:, :-2]
            p8, p9 = img[1:-1, :-2], img[:-2, :-2]
            ring = [p2, p3, p4, p5, p6, p7, p8, p9]
            count = sum(r.astype(np.int16) for r in ring)
            trans = sum(
                ((ring[i] == 0) & (ring[(i + 1) % 8] == 1)).astype(np.int16)
                for i in range(8)
            )
            cond = (img[1:-1, 1:-1] == 1) & (count >= 2) & (count <= 6) & (trans == 1)
            if step == 0:
                cond &= (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                cond &= (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            removed += int(cond.sum())
            img[1:-1, 1:-1][cond] = 0
        if removed == 0:
            return img[1:-1, 1:-1] > 0


def pixel_graph(skel):
    g = nx.Graph()
    ys, xs = np.nonzero(skel)
    pix = set(zip(ys.tolist(), xs.tolist()))
    for y, x in pix:
        g.add_node((y, x))
        for dy, dx in ((0, 1), (1, 0)):
            if (y + dy, x + dx) in pix:
                g.add_edge((y, x), (y + dy, x + dx), w=1.0)
        for dy, dx in ((1, 1), (1, -1)):
            if (
                (y + dy, x + dx) in pix
                and (y + dy, x) not in pix
                and (y, x + dx) not in pix
            ):
                g.add_edge((y, x), (y + dy, x + dx), w=1.4142)
    return g


def prune_spurs(g, dist_m):
    changed = True
    while changed:
        changed = False
        for end in [n for n in g if g.degree(n) == 1]:
            if end not in g or g.degree(end) != 1:
                continue
            chain, length, prev, cur = [end], 0.0, None, end
            while True:
                nbrs = [n for n in g[cur] if n != prev]
                if g.degree(cur) != 2 and cur != end or not nbrs:
                    break
                nxt = nbrs[0]
                length += g[cur][nxt]["w"]
                prev, cur = cur, nxt
                if g.degree(cur) == 2:
                    chain.append(cur)
            if g.degree(cur) >= 3 and length * RES < max(SPUR_M, dist_m[cur]):
                g.remove_nodes_from(chain)
                changed = True
    return g


def chains(g):
    """Edges of the place graph: pixel chains between key (degree != 2) pixels."""
    key = {n for n in g if g.degree(n) != 2}
    out, seen = [], set()
    for start in key:
        for nb in g[start]:
            if (start, nb) in seen:
                continue
            chain, prev, cur = [start, nb], start, nb
            while cur not in key:
                nxt = next(n for n in g[cur] if n != prev)
                chain.append(nxt)
                prev, cur = cur, nxt
            seen.add((start, nb))
            seen.add((cur, prev))
            out.append(chain)
    return out, key


def find_doors(edge_chains, dist_m):
    doors = []
    for chain in edge_chains:
        if len(chain) < 5:
            continue
        clear = np.array([dist_m[p] for p in chain])
        i = int(np.argmin(clear))
        neck = clear[i]
        if not (DOOR_HALF_MIN_M <= neck <= DOOR_HALF_MAX_M):
            continue
        left, right = clear[: i + 1].max(), clear[i:].max()
        if left >= DOOR_WIDEN * neck and right >= DOOR_WIDEN * neck:
            doors.append((chain[i], neck))
    return doors


def cut_line(work, y, x):
    """End points of the wall-to-wall line through a door pixel."""
    ys, xs = np.nonzero(~work[max(0, y - 20) : y + 21, max(0, x - 20) : x + 21])
    ys = ys + max(0, y - 20) - y
    xs = xs + max(0, x - 20) - x
    k = int(np.argmin(ys * ys + xs * xs))
    norm = float(np.hypot(ys[k], xs[k]))
    vy, vx = ys[k] / norm, xs[k] / norm
    ends = []
    for sign in (1, -1):
        step = 0.0
        while step < 30:
            step += 0.5
            cy, cx = round(y + sign * vy * step), round(x + sign * vx * step)
            if (
                not (0 <= cy < work.shape[0] and 0 <= cx < work.shape[1])
                or not work[cy, cx]
            ):
                break
        ends.append((cx, cy))
    return ends


def rooms_from(work, doors, g):
    """Cut the graph at each door; each free cell joins its nearest graph part."""
    cut = g.copy()
    for (y, x), _ in doors:
        near = [n for n in cut if abs(n[0] - y) <= 1 and abs(n[1] - x) <= 1]
        cut.remove_nodes_from(near)
    seeds = np.ones(work.shape, np.uint8)
    part_of = np.zeros(work.shape, np.int32)
    for k, part in enumerate(nx.connected_components(cut), start=1):
        for y, x in part:
            seeds[y, x] = 0
            part_of[y, x] = k
    _, nearest = cv2.distanceTransformWithLabels(
        seeds, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL
    )
    ys, xs = np.nonzero(seeds == 0)
    lookup = np.zeros(nearest.max() + 1, np.int32)
    lookup[nearest[ys, xs]] = part_of[ys, xs]
    labels = np.where(work, lookup[nearest], 0)
    rooms = [
        (k, float((labels == k).sum()) * RES * RES) for k in np.unique(labels) if k
    ]
    return labels, rooms


def analyse(grid, erase_clutter):
    work, erased, filled = working_free(grid, erase_clutter)
    dist_m = cv2.distanceTransform(work.astype(np.uint8), cv2.DIST_L2, 5) * RES
    skel = thinning(work)
    skel &= dist_m >= ROBOT_RADIUS_M
    g = pixel_graph(skel)
    biggest = max(nx.connected_components(g), key=len)
    g = prune_spurs(g.subgraph(biggest).copy(), dist_m)
    edge_chains, key = chains(g)
    loops = (
        g.number_of_edges() - g.number_of_nodes() + nx.number_connected_components(g)
    )
    doors = find_doors(edge_chains, dist_m)
    labels, rooms = rooms_from(work, doors, g)
    return {
        "work": work,
        "dist": dist_m,
        "g": g,
        "chains": edge_chains,
        "key": key,
        "loops": loops,
        "doors": doors,
        "labels": labels,
        "rooms": rooms,
        "erased": erased,
        "filled": filled,
    }


def draw(grid, r, name, scale=4):
    img = np.full(grid.shape + (3,), 128, np.uint8)
    img[grid == 0] = 255
    palette = [
        (255, 200, 200),
        (200, 255, 200),
        (200, 200, 255),
        (255, 255, 180),
        (255, 200, 255),
        (200, 255, 255),
        (230, 210, 180),
        (210, 230, 180),
    ]
    for k, (label, _) in enumerate(sorted(r["rooms"], key=lambda t: -t[1])):
        img[r["labels"] == label] = palette[k % len(palette)]
    img[grid >= 65] = 0
    img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    for y, x in r["g"].nodes:
        cv2.circle(img, (x * scale + 2, y * scale + 2), 1, (200, 80, 0), -1)
    for y, x in r["key"]:
        cv2.circle(img, (x * scale + 2, y * scale + 2), 4, (0, 140, 0), -1)
    for (y, x), neck in r["doors"]:
        cv2.circle(img, (x * scale + 2, y * scale + 2), 9, (0, 0, 255), 2)
    img = cv2.flip(img, 0)
    for k, (label, area) in enumerate(sorted(r["rooms"], key=lambda t: -t[1])):
        ys, xs = np.nonzero(r["labels"] == label)
        cy = (grid.shape[0] - 1 - int(ys.mean())) * scale
        cv2.putText(
            img,
            f"R{k + 1} {area:.0f}m2",
            (int(xs.mean()) * scale - 30, cy),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (90, 0, 90),
            1,
        )
    cv2.imwrite(name, img)


if __name__ == "__main__":
    for run in RUNS:
        grid, info, _ = last_grid(run)
        for erase in (False, True):
            r = analyse(grid, erase)
            print(
                f"{run} clutter_erased={erase}: erased {r['erased']} filled {r['filled']} | "
                f"nodes {len(r['key'])} edges {len(r['chains'])} loops {r['loops']} | "
                f"doors {len(r['doors'])} "
                f"{[round(float(2 * n), 2) for _, n in r['doors']]} | rooms "
                f"{sorted((round(float(a), 1) for _, a in r['rooms']), reverse=True)}"
            )
            draw(grid, r, f"graph_{run}_{'clean' if erase else 'raw'}.png")
