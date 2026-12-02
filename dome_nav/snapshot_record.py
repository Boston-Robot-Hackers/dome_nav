#!/usr/bin/env python3
# snapshot_record — the map and global costmap the explorer saw when a goal failed
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-02
# Updated: 2026-12-02
# Open Source Under MIT license
"""What the explorer saw at a moment worth explaining later (F45).

One JSON line per snapshot, in ``<telemetry file stem>.snapshots.jsonl`` next
to the session's telemetry file. A snapshot holds the SLAM map and the global
costmap (zlib-compressed int8 grids, base64, as the decision record stores
the map), the robot position, the blacklist, the candidates the node rejected
on that tick, and what triggered it. It is a separate file from the decisions
file because replay treats every decisions row as a pick.

Either grid is ``None`` when the node had not received it yet.
"""

import base64
import zlib
from array import array
from dataclasses import asdict, dataclass

from dome_nav.decision_record import DecisionWriter
from dome_nav.explore_context import MapInfo

XY = tuple[float, float]

SNAPSHOT_MODES = ("failures", "all", "off")
DEFAULT_SNAPSHOT_MODE = "failures"


@dataclass(frozen=True)
class Grid:
    """An occupancy grid reduced to what a snapshot stores."""

    info: MapInfo
    data: array


def snapshots_path(telemetry_path: str) -> str:
    """``explore-<…>.jsonl`` -> ``explore-<…>.snapshots.jsonl``."""
    return f"{telemetry_path.removesuffix('.jsonl')}.snapshots.jsonl"


def validate_snapshot_mode(mode: str) -> str:
    if mode not in SNAPSHOT_MODES:
        raise ValueError(
            f"costmap_snapshots must be one of {SNAPSHOT_MODES}, got '{mode}'"
        )
    return mode


def grid_from_msg(msg) -> Grid | None:
    """A nav_msgs/OccupancyGrid (or None) as a Grid."""
    if msg is None:
        return None
    info = MapInfo(
        width=msg.info.width,
        height=msg.info.height,
        resolution=msg.info.resolution,
        origin_x=msg.info.origin.position.x,
        origin_y=msg.info.origin.position.y,
    )
    return Grid(info=info, data=msg.data)


def encode_grid(grid: Grid | None, prefix: str) -> dict:
    if grid is None:
        return {f"{prefix}_info": None, f"{prefix}_zlib_b64": None}
    grid_bytes = array("b", grid.data).tobytes()
    return {
        f"{prefix}_info": asdict(grid.info),
        f"{prefix}_zlib_b64": base64.b64encode(zlib.compress(grid_bytes)).decode(
            "ascii"
        ),
    }


def decode_grid(record: dict, prefix: str) -> Grid | None:
    if record[f"{prefix}_info"] is None:
        return None
    grid_bytes = zlib.decompress(base64.b64decode(record[f"{prefix}_zlib_b64"]))
    return Grid(info=MapInfo(**record[f"{prefix}_info"]), data=array("b", grid_bytes))


def encode_snapshot(
    stamp: str,
    trigger: str,
    goal_num: int,
    goal_xy: XY | None,
    robot_xy: XY | None,
    blacklist: set[XY],
    rejected: list[dict],
    map_grid: Grid | None,
    costmap_grid: Grid | None,
) -> dict:
    return {
        "stamp": stamp,
        "trigger": trigger,
        "goal_num": goal_num,
        "goal_xy": list(goal_xy) if goal_xy is not None else None,
        "robot_xy": list(robot_xy) if robot_xy is not None else None,
        "blacklist": sorted(list(xy) for xy in blacklist),
        "rejected": rejected,
        **encode_grid(map_grid, "map"),
        **encode_grid(costmap_grid, "costmap"),
    }


class SnapshotWriter(DecisionWriter):
    """Appends snapshots to the snapshots file, opened on the first write."""

    def __init__(self, telemetry_path: str):
        super().__init__(telemetry_path)
        self.path = snapshots_path(telemetry_path)
