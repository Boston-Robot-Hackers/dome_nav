#!/usr/bin/env python3
# tf482_options.py — scratch: three rules for where a passage is cut, drawn side by side
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-12-08
# Updated: 2026-12-08
# Open Source Under MIT license
"""Scratch for TF48.2: every cut that splits the floor, grouped into passages, three rules."""

import os
import sys

import cv2
import networkx as nx
import numpy as np

sys.path.insert(0, "/home/pitosalas/ros2_ws/src/dome_nav/scratchpad/room_probe")
import probe

RES = 0.05
CELL_M2 = RES * RES
NECK_HALF_MAX_M = 0.75
SIDE_MIN_M2 = 4.0
CUT_MAX_M = 1.6
SCALE = 3
TINTS = {1: (255, 205, 205), 2: (205, 255, 205), 3: (150, 220, 255)}
RULES = ("A narrowest cut", "B passage to the larger room", "C passage on its own")


def load(run):
    pgm = cv2.flip(
        cv2.imread(
            os.path.expanduser(f"~/.dome/slam_maps/{run}.pgm"), cv2.IMREAD_UNCHANGED
        ),
        0,
    )
    grid = np.full(pgm.shape, -1, np.int16)
    grid[pgm >= 250] = 0
    grid[pgm <= 5] = 100
    return grid


def split_by(work, ends):
    """The two big parts a cut leaves, or None if it does not split the floor."""
    trial = work.astype(np.uint8)
    cv2.line(trial, ends[0], ends[1], 0, 2)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(trial, connectivity=4)
    big = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] * CELL_M2 >= SIDE_MIN_M2]
    if len(big) != 2:
        return None
    return lab == big[0], lab == big[1]


def splitting_cuts(work):
    """Every wall-to-wall cut, along the skeleton's narrow stretches, that splits the floor."""
    dist = cv2.distanceTransform(work.astype(np.uint8), cv2.DIST_L2, 5) * RES
    skel = probe.thinning(work)
    skel &= dist >= probe.ROBOT_RADIUS_M
    g = probe.pixel_graph(skel)
    g = probe.prune_spurs(
        g.subgraph(max(nx.connected_components(g), key=len)).copy(), dist
    )
    chains, _ = probe.chains(g)
    cuts = []
    for chain in chains:
        for y, x in chain[::2]:
            if dist[y, x] > NECK_HALF_MAX_M:
                continue
            ends = probe.cut_line(work, y, x)
            width = float(np.hypot(ends[1][0] - ends[0][0], ends[1][1] - ends[0][1])) * RES
            if width > CUT_MAX_M:
                continue
            sides = split_by(work, ends)
            if sides:
                cuts.append({"at": (y, x), "ends": ends, "width": width, "sides": sides})
    return cuts


def passages(cuts):
    """Group cuts whose splits differ by less than one room's worth of floor."""
    groups = []
    for cut in cuts:
        for group in groups:
            ref = group[0]["side"]
            a, b = cut["sides"]
            for side in (a, b):
                if (side ^ ref).sum() * CELL_M2 < SIDE_MIN_M2:
                    cut["side"] = side
                    group.append(cut)
                    break
            if "side" in cut:
                break
        else:
            cut["side"] = min(cut["sides"], key=lambda m: m.sum())
            groups.append([cut])
    for group in groups:
        group.sort(key=lambda c: c["side"].sum())
    return groups


def label_rooms(work, group, rule):
    """Labels 1 and 2 for the rooms, 3 for a passage; the cuts drawn; the areas."""
    low, high = group[0], group[-1]
    narrow = min(group, key=lambda c: c["width"])
    room1_bare = low["side"]
    room2_bare = work & ~high["side"]
    if rule == 0:
        chosen = [narrow]
    elif rule == 1:
        chosen = [low if room1_bare.sum() < room2_bare.sum() else high]
    else:
        chosen = [low, high]
    seeds = np.zeros(work.shape, np.int32)
    seeds[chosen[0]["side"]] = 1
    seeds[work & ~chosen[-1]["side"]] = 2
    if rule == 2:
        seeds[work & high["side"] & ~low["side"]] = 3
    for cut in chosen:
        cv2.line(seeds, cut["ends"][0], cut["ends"][1], 0, 2)
    kept = np.zeros(work.shape, np.int32)
    for k in (1, 2, 3):
        n, lab, stats, _ = cv2.connectedComponentsWithStats(
            (seeds == k).astype(np.uint8), connectivity=4
        )
        if n > 1:
            kept[lab == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))] = k
    _, near = cv2.distanceTransformWithLabels(
        (kept == 0).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL
    )
    ys, xs = np.nonzero(kept)
    lut = np.zeros(near.max() + 1, np.int32)
    lut[near[ys, xs]] = kept[ys, xs]
    labels = np.where(work, lut[near], 0)
    areas = {k: float((labels == k).sum()) * CELL_M2 for k in (1, 2, 3)}
    return labels, chosen, areas


def panel(grid, labels, chosen, areas, title):
    img = np.full(grid.shape + (3,), 128, np.uint8)
    img[grid == 0] = 255
    for k, tint in TINTS.items():
        img[labels == k] = tint
    img[grid >= 65] = 0
    img = cv2.resize(img, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_NEAREST)
    for cut in chosen:
        (x1, y1), (x2, y2) = cut["ends"]
        cv2.line(img, (x1 * SCALE, y1 * SCALE), (x2 * SCALE, y2 * SCALE), (0, 0, 255), 3)
    img = cv2.flip(img, 0)
    height = grid.shape[0]
    for k, name in ((1, "R"), (2, "R"), (3, "passage")):
        if areas[k] == 0:
            continue
        ys, xs = np.nonzero(labels == k)
        text = f"{areas[k]:.1f} m2" if k < 3 else f"{areas[k]:.1f}"
        at = (int(xs.mean()) * SCALE - 30, (height - 1 - int(ys.mean())) * SCALE)
        cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (90, 0, 90), 2)
    widths = ", ".join(f"{c['width']:.2f} m" for c in chosen)
    cv2.putText(img, title, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 160), 1)
    cv2.putText(img, f"cut {widths}", (6, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 160), 1)
    return img


def crop_box(work):
    ys, xs = np.nonzero(work)
    pad = 12
    return (
        max(0, ys.min() - pad),
        min(work.shape[0], ys.max() + pad),
        max(0, xs.min() - pad),
        min(work.shape[1], xs.max() + pad),
    )


out = sys.argv[1]
os.makedirs(out, exist_ok=True)
for run in sys.argv[2:]:
    grid = load(run)
    work, _, _ = probe.working_free(grid, True)
    y0, y1, x0, x1 = crop_box(work)
    grid, work = grid[y0:y1, x0:x1], work[y0:y1, x0:x1]
    groups = passages(splitting_cuts(work))
    if not groups:
        print(f"{run}: no cut splits the floor")
        continue
    for n, group in enumerate(groups, 1):
        widths = [c["width"] for c in group]
        between = (group[-1]["side"].sum() - group[0]["side"].sum()) * CELL_M2
        print(
            f"{run} passage {n}: {len(group)} splitting cuts, width "
            f"{min(widths):.2f} to {max(widths):.2f} m, floor between the end cuts {between:.1f} m2"
        )
        panels = []
        for rule, title in enumerate(RULES):
            labels, chosen, areas = label_rooms(work, group, rule)
            panels.append(panel(grid, labels, chosen, areas, f"{run}  {title}"))
            print(
                f"   {title}: rooms {areas[1]:.1f} and {areas[2]:.1f} m2"
                + (f", passage {areas[3]:.1f} m2" if areas[3] else "")
                + f", cut {', '.join(format(c['width'], '.2f') for c in chosen)} m"
            )
        cv2.imwrite(f"{out}/{run}_p{n}.png", np.hstack(panels))
