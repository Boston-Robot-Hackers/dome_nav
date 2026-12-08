#!/usr/bin/env python3
# rooms_cut.py — scratch: doors as cuts that split the free floor, on saved .pgm maps
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-08
# Updated: 2026-12-08
# Open Source Under MIT license
"""Scratch: door = a neck whose wall-to-wall cut splits the free space in two big parts."""

import os
import sys

import cv2
import networkx as nx
import numpy as np

sys.path.insert(0, "/home/pitosalas/ros2_ws/src/dome_nav/scratchpad/room_probe")
import probe

RES = 0.05
NECK_HALF_MAX_M = float(os.environ.get("NECK", "0.75"))
SIDE_MIN_M2 = 4.0
CUT_MAX_M = float(os.environ.get("CUT", "1.6"))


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


def big_parts(free):
    n, lab, stats, _ = cv2.connectedComponentsWithStats(
        free.astype(np.uint8), connectivity=4
    )
    return [
        (i, stats[i, cv2.CC_STAT_AREA] * RES * RES)
        for i in range(1, n)
        if stats[i, cv2.CC_STAT_AREA] * RES * RES >= SIDE_MIN_M2
    ], lab


def local_minima(clear):
    idx = [
        i
        for i in range(2, len(clear) - 2)
        if clear[i] == clear[max(0, i - 8) : i + 9].min()
    ]
    out = []
    for i in idx:
        if not out or i - out[-1] > 8:
            out.append(i)
    return out


def analyse(grid):
    work, _erased, _filled = probe.working_free(grid, True)
    dist = cv2.distanceTransform(work.astype(np.uint8), cv2.DIST_L2, 5) * RES
    skel = probe.thinning(work)
    skel &= dist >= probe.ROBOT_RADIUS_M
    g = probe.pixel_graph(skel)
    g = probe.prune_spurs(
        g.subgraph(max(nx.connected_components(g), key=len)).copy(), dist
    )
    edge_chains, key = probe.chains(g)
    cands = []
    for chain in edge_chains:
        if len(chain) < 5:
            continue
        clear = np.array([dist[p] for p in chain])
        for i in local_minima(clear):
            if clear[i] <= NECK_HALF_MAX_M:
                cands.append((clear[i], chain[i]))
    cands.sort()
    free = work.copy()
    doors = []
    base, _ = big_parts(free)
    for neck, (y, x) in cands:
        (x1, y1), (x2, y2) = probe.cut_line(work, y, x)
        width = float(np.hypot(x2 - x1, y2 - y1)) * RES
        if width > CUT_MAX_M:
            continue
        trial = free.astype(np.uint8)
        cv2.line(trial, (x1, y1), (x2, y2), 0, 2)
        parts, _ = big_parts(trial.astype(bool))
        if len(parts) > len(base):
            free = trial.astype(bool)
            base = parts
            doors.append(((y, x), width, sorted(round(a, 1) for _, a in parts)))
    parts, lab = big_parts(free)
    seeds = np.ones(work.shape, np.uint8)
    part_of = np.zeros(work.shape, np.int32)
    for k, (i, _) in enumerate(parts, start=1):
        m = lab == i
        seeds[m] = 0
        part_of[m] = k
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
    return (
        {
            "g": g,
            "key": key,
            "doors": [(p, w / 2) for p, w, _ in doors],
            "labels": labels,
            "rooms": rooms,
        },
        doors,
        len(cands),
    )


out = sys.argv[1]
for run in sys.argv[2:]:
    grid = load(run)
    r, doors, n = analyse(grid)
    print(
        f"{run}: {n} necks tried | doors {[(round(w, 2)) for _, w, _ in doors]} | rooms {sorted((round(a, 1) for _, a in r['rooms']), reverse=True)}"
    )
    probe.draw(grid, r, f"{out}/cut_{run}.png")
