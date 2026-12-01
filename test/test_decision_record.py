#!/usr/bin/env python3
# test_decision_record.py — decision records round-trip and stay small (F41)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-30
# Updated: 2026-11-30
# Open Source Under MIT license

import json

from explore_maps import room_ctx

from dome_nav.decision_record import (
    DecisionWriter,
    decisions_path,
    decode_context,
    encode_decision,
    read_decisions,
)


def test_decisions_path_sits_beside_telemetry():
    path = decisions_path("/t/explore-2026-11-30-m1.jsonl")
    assert path == "/t/explore-2026-11-30-m1.decisions.jsonl"


def test_round_trip_restores_context():
    ctx = room_ctx()
    record = json.loads(json.dumps(encode_decision(ctx, 3, (1.0, 2.0), {"k": 1})))
    restored = decode_context(record)
    assert list(restored.map_data) == list(ctx.map_data)
    assert restored.map_info == ctx.map_info
    assert restored.robot_xy == ctx.robot_xy
    assert restored.blacklist == ctx.blacklist
    assert restored.start_xy == ctx.start_xy
    assert restored.params == ctx.params
    assert record["goal_num"] == 3
    assert record["goal_xy"] == [1.0, 2.0]
    assert record["algorithm"] == {"k": 1}


def test_round_trip_without_start_position():
    ctx = room_ctx()
    ctx.start_xy = None
    assert decode_context(encode_decision(ctx, 1, (0.0, 0.0), {})).start_xy is None


def test_record_of_a_240_cell_map_is_under_20_kb():
    record = encode_decision(room_ctx(size=240), 1, (1.0, 1.0), {})
    assert len(json.dumps(record)) < 20_000


def test_writer_appends_one_line_per_record(tmp_path):
    telemetry = tmp_path / "explore-2026-11-30-m1.jsonl"
    writer = DecisionWriter(str(telemetry))
    writer.write({"goal_num": 1})
    writer.write({"goal_num": 2})
    writer.close()
    assert [r["goal_num"] for r in read_decisions(writer.path)] == [1, 2]


def test_writer_creates_no_file_without_records(tmp_path):
    writer = DecisionWriter(str(tmp_path / "explore-x.jsonl"))
    writer.close()
    assert list(tmp_path.iterdir()) == []
