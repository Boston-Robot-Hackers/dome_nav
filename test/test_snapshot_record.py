#!/usr/bin/env python3
# test_snapshot_record — snapshot encoding, the snapshots file and its mode setting
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-02
# Updated: 2026-12-02
# Open Source Under MIT license

import json
import os
from array import array

import pytest

from dome_nav.explore_context import MapInfo
from dome_nav.snapshot_record import (
    Grid,
    SnapshotWriter,
    decode_grid,
    encode_snapshot,
    snapshots_path,
    validate_snapshot_mode,
)


def small_grid(fill: int) -> Grid:
    info = MapInfo(width=3, height=2, resolution=0.05, origin_x=-1.0, origin_y=2.0)
    return Grid(info=info, data=array("b", [fill, 0, -1, 100, fill, 0]))


def snapshot(map_grid, costmap_grid) -> dict:
    return encode_snapshot(
        stamp="2026-12-02T07:10:35.000",
        trigger="goal_result:stuck",
        goal_num=11,
        goal_xy=(0.8, -0.91),
        robot_xy=(1.47, 2.53),
        blacklist={(2.0, 1.0), (-2.2, 4.9)},
        rejected=[{"xy": [0.75, -1.21], "why": "lethal", "cost": 100}],
        map_grid=map_grid,
        costmap_grid=costmap_grid,
    )


def test_snapshots_path_sits_beside_the_telemetry_file():
    assert snapshots_path("/t/explore-x.jsonl") == "/t/explore-x.snapshots.jsonl"


def test_round_trip_gives_back_the_map_and_costmap():
    record = json.loads(json.dumps(snapshot(small_grid(7), small_grid(99))))
    assert decode_grid(record, "map") == small_grid(7)
    assert decode_grid(record, "costmap") == small_grid(99)


def test_snapshot_fields():
    record = snapshot(small_grid(7), small_grid(99))
    assert record["trigger"] == "goal_result:stuck"
    assert record["goal_num"] == 11
    assert record["goal_xy"] == [0.8, -0.91]
    assert record["blacklist"] == [[-2.2, 4.9], [2.0, 1.0]]
    assert record["rejected"][0]["why"] == "lethal"


def test_missing_costmap_is_null_and_decodes_to_none():
    record = snapshot(small_grid(7), None)
    assert record["costmap_info"] is None
    assert record["costmap_zlib_b64"] is None
    assert decode_grid(record, "costmap") is None


def test_missing_goal_and_robot_are_null():
    record = encode_snapshot(
        "s", "no_target_first", 3, None, None, set(), [], None, None
    )
    assert record["goal_xy"] is None
    assert record["robot_xy"] is None


@pytest.mark.parametrize("mode", ["failures", "all", "off"])
def test_known_snapshot_modes_are_accepted(mode):
    assert validate_snapshot_mode(mode) == mode


def test_unknown_snapshot_mode_is_refused():
    with pytest.raises(ValueError, match="costmap_snapshots"):
        validate_snapshot_mode("sometimes")


def test_writer_creates_no_file_until_the_first_snapshot(tmp_path):
    writer = SnapshotWriter(str(tmp_path / "explore-x.jsonl"))
    assert not os.path.exists(writer.path)
    writer.close()
    assert not os.path.exists(writer.path)


def test_writer_appends_one_line_per_snapshot(tmp_path):
    writer = SnapshotWriter(str(tmp_path / "explore-x.jsonl"))
    writer.write(snapshot(small_grid(7), None))
    writer.write(snapshot(small_grid(8), None))
    writer.close()
    assert writer.path.endswith("explore-x.snapshots.jsonl")
    with open(writer.path) as snapshots_file:
        assert len(snapshots_file.readlines()) == 2
