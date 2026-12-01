#!/usr/bin/env python3
# decision_record.py — one replayable record per exploration goal decision
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-30
# Updated: 2026-11-30
# Open Source Under MIT license
"""What the explorer knew when it picked a goal, so the pick can be replayed.

One JSON line per goal sent, in ``<telemetry file stem>.decisions.jsonl`` next
to the session's telemetry file. A record holds the map (zlib-compressed int8
grid, base64), the robot position, the blacklist, the shared params and the
goal sent. ``algorithm`` is the algorithm's own ``decision_record()`` hook
result (tuning and ranked candidates for the frontier algorithm), passed
through unread; it is ``{}`` for an algorithm without the hook.
"""

import base64
import json
import zlib
from array import array
from dataclasses import asdict

from dome_nav.explore_context import ExplorationContext, ExploreParams, MapInfo

XY = tuple[float, float]


def decisions_path(telemetry_path: str) -> str:
    """``explore-<…>.jsonl`` -> ``explore-<…>.decisions.jsonl``."""
    return f"{telemetry_path.removesuffix('.jsonl')}.decisions.jsonl"


def encode_decision(
    ctx: ExplorationContext, goal_num: int, goal_xy: XY, algorithm: dict
) -> dict:
    grid_bytes = array("b", ctx.map_data).tobytes()
    return {
        "goal_num": goal_num,
        "goal_xy": list(goal_xy),
        "robot_xy": list(ctx.robot_xy),
        "start_xy": list(ctx.start_xy) if ctx.start_xy is not None else None,
        "blacklist": sorted(list(xy) for xy in ctx.blacklist),
        "params": asdict(ctx.params),
        "map_info": asdict(ctx.map_info),
        "map_zlib_b64": base64.b64encode(zlib.compress(grid_bytes)).decode("ascii"),
        "algorithm": algorithm,
    }


def decode_context(record: dict) -> ExplorationContext:
    """Rebuild the ExplorationContext a record was written from."""
    grid_bytes = zlib.decompress(base64.b64decode(record["map_zlib_b64"]))
    start_xy = record["start_xy"]
    return ExplorationContext(
        map_data=array("b", grid_bytes),
        map_info=MapInfo(**record["map_info"]),
        robot_xy=tuple(record["robot_xy"]),
        blacklist={tuple(xy) for xy in record["blacklist"]},
        start_xy=tuple(start_xy) if start_xy is not None else None,
        params=ExploreParams(**record["params"]),
    )


def read_decisions(path: str) -> list[dict]:
    with open(path) as decisions_file:
        return [json.loads(line) for line in decisions_file if line.strip()]


class DecisionWriter:
    """Appends records to the decisions file, opened on the first write."""

    def __init__(self, telemetry_path: str):
        self.path = decisions_path(telemetry_path)
        self.file = None

    def write(self, record: dict):
        if self.file is None:
            # Held open for the session, like TelemetryWriter; closed in close().
            self.file = open(self.path, "w")  # noqa: SIM115
        self.file.write(json.dumps(record) + "\n")
        self.file.flush()

    def close(self):
        if self.file is not None:
            self.file.close()
