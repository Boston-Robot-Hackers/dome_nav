"""Why the explorer refused each leftover frontier in low6. Usage: leftover.py <out.png>

Reruns the explorer's own checks on the last snapshot of the run.
"""

import collections
import json
import os
import sys

import cv2
import numpy as np

from dome_nav.explore_context import MapInfo
from dome_nav.frontier_explorer import (
    cell_to_world,
    clearance_field,
    find_frontier_clusters,
    inset_goal_xy,
    world_to_cell,
)
from dome_nav.path_distance import path_distance_field
from dome_nav.snapshot_record import decode_grid

SNAPS = os.path.expanduser("~/.dome/telemetry/explore-2026-12-14-low6.snapshots.jsonl")
RADIUS, FLOOR, INSET, MIN_SIZE = 0.17, 0.37, 0.3, 10
with open(SNAPS) as snapshots_file:
    rec = [json.loads(line) for line in snapshots_file][-1]
grid = decode_grid(rec, "map")
data = list(grid.data)
info = grid.info if hasattr(grid, "info") else MapInfo(**rec["map_info"])
robot = tuple(rec["robot_xy"])
res, w, h = info.resolution, info.width, info.height
clear = clearance_field(data, info)
start = world_to_cell(robot, info)


def field(radius):
    return path_distance_field(data, info, start, clear, radius / res)


main = field(RADIUS)
tries = {r: field(r) for r in (0.16, 0.14, 0.12, 0.10, 0.07, 0.05, 0.0)}
clusters = find_frontier_clusters(data, info, 0)
big = sorted((c for c in clusters if len(c) >= MIN_SIZE), key=len, reverse=True)
print("clusters", len(clusters), "large", len(big), "robot", robot)
Z = 6
arr = np.array(data, np.int16).reshape(h, w)
img = np.full((h, w, 3), 255, np.uint8)
img[arr < 0], img[arr >= 50] = (200, 200, 200), (40, 40, 40)
for i in range(w * h):
    if data[i] == 0 and main.length_m(i) is not None:
        img[divmod(i, w)] = (225, 245, 215)
img = cv2.resize(img[::-1], None, fx=Z, fy=Z, interpolation=cv2.INTER_NEAREST)
total = collections.Counter()
for n, c in enumerate(big, 1):
    why, goal_clear = collections.Counter(), []
    for i in c:
        if main.length_m(i) is None:
            why["no_path"] += 1
            continue
        r, k = world_to_cell(inset_goal_xy(i, robot, info, INSET, main), info)
        goal_clear.append(clear[r * w + k] * res)
        why["clearance_floor" if goal_clear[-1] < FLOOR else "OK"] += 1
    total += why
    xy = np.array([cell_to_world(i, info) for i in c])
    widest = next(
        (
            r
            for r, f in tries.items()
            if f and any(f.length_m(i) is not None for i in c)
        ),
        None,
    )
    reach = [
        cell_to_world(i, info)
        for i in range(w * h)
        if data[i] == 0 and main.length_m(i) is not None
    ]
    gap = min(np.hypot(*(np.array(reach) - p).T).min() for p in xy)
    print(
        n,
        len(c),
        "cells at",
        xy.mean(0).round(2),
        dict(why),
        "best goal clearance",
        round(max(goal_clear), 2) if goal_clear else None,
        "| reachable at radius",
        widest,
        f"| nearest floor the robot can stand on: {gap:.2f} m",
    )
    colour = (0, 140, 255) if goal_clear else (0, 0, 220)
    for i in c:
        r, k = divmod(i, w)
        cv2.rectangle(
            img, (k * Z, (h - 1 - r) * Z), (k * Z + Z - 1, (h - r) * Z - 1), colour, -1
        )
    r, k = divmod(c[len(c) // 2], w)
    cv2.putText(
        img,
        str(n),
        (min(k * Z + 10, w * Z - 30), (h - r) * Z - 8),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        colour,
        2,
    )
print("cells", dict(total))
r, k = start
cv2.circle(img, (k * Z, (h - r) * Z), int(0.16 / res * Z), (255, 80, 0), 2)
head = np.full((110, img.shape[1], 3), 255, np.uint8)
for i, (t, col) in enumerate(
    [
        ("low6: frontiers left at the end, and why each was refused", (0, 0, 0)),
        ("red: no path wide enough for the robot", (0, 0, 220)),
        ("orange: reachable, but the goal is under 37 cm from a wall", (0, 140, 255)),
        (
            "pale green: floor where the robot's centre can go   blue: robot",
            (60, 140, 60),
        ),
    ]
):
    cv2.putText(
        head, t, (8, 22 + 25 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1, cv2.LINE_AA
    )
cv2.imwrite(sys.argv[1], np.vstack([head, img]))
