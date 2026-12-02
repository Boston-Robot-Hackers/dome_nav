#!/usr/bin/env python3
# load.py — scratch: last map snapshot from a decisions file
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-01
# Updated: 2026-12-01
# Open Source Under MIT license
import base64
import json
import os
import zlib

import numpy as np

RUNS = {
    "f41demo1": "explore-2026-11-30-f41demo1",
    "f41demo3": "explore-2026-11-30-f41demo3",
    "f41full2": "explore-2026-12-01-f41full2",
}


def last_grid(run):
    path = os.path.expanduser(f"~/.dome/telemetry/{RUNS[run]}.decisions.jsonl")
    with open(path) as decisions:
        rec = [json.loads(line) for line in decisions][-1]
    info = rec["map_info"]
    raw = zlib.decompress(base64.b64decode(rec["map_zlib_b64"]))
    grid = np.frombuffer(raw, dtype=np.int8).reshape(info["height"], info["width"])
    return grid, info, rec


def render(grid):
    img = np.full(grid.shape + (3,), 128, np.uint8)
    img[grid == 0] = 255
    img[grid >= 65] = 0
    return img
