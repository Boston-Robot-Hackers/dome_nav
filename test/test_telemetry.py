#!/usr/bin/env python3
# test_telemetry.py — unit tests for explore_telemetry names, rows and writer
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-11-24
# Updated: 2026-12-17
# Open Source Under MIT license

import json
import os
from datetime import datetime
from unittest.mock import patch

from dome_nav.explore_telemetry import (
    TelemetryWriter,
    build_row,
    build_telemetry_filename,
)

FIXED_NOW = datetime(2026, 7, 10, 14, 5, 9)  # noqa: DTZ001 (logs have no offset)
TELEMETRY_DIR = "/fake/.dome/telemetry"


def build_name(source, map_name, existing=()):
    existing_paths = {f"{TELEMETRY_DIR}/{name}" for name in existing}
    with (
        patch.dict("os.environ", DOME_HOME="/fake/.dome"),
        patch(
            "dome_nav.explore_telemetry.os.path.exists",
            side_effect=lambda path: path in existing_paths,
        ),
    ):
        return build_telemetry_filename(source, map_name, now=FIXED_NOW)


def test_filename_has_source_iso_date_and_map():
    assert build_name("explore", "basement1") == "explore-2026-07-10-basement1.jsonl"


def test_filename_without_map_omits_map_part():
    assert build_name("slam", "") == "slam-2026-07-10.jsonl"


def test_map_name_unsafe_chars_replaced():
    name = build_name("explore", "my map/run-2")
    assert name == "explore-2026-07-10-my_map_run_2.jsonl"


def test_map_name_truncated_at_32_chars():
    name = build_name("explore", "a" * 50)
    assert name == f"explore-2026-07-10-{'a' * 32}.jsonl"


def test_collision_adds_suffix():
    existing = ["explore-2026-07-10-test.jsonl"]
    assert build_name("explore", "test", existing) == "explore-2026-07-10-test-2.jsonl"


def test_collision_increments_to_three():
    existing = ["explore-2026-07-10-test.jsonl", "explore-2026-07-10-test-2.jsonl"]
    assert build_name("explore", "test", existing) == "explore-2026-07-10-test-3.jsonl"


def test_row_has_required_fields_first_then_event_fields():
    row = build_row("explore", "goal_sent", {"goal_num": 3}, now=FIXED_NOW)
    assert list(row)[:4] == ["source", "event", "stamp", "ts"]
    assert row["source"] == "explore"
    assert row["event"] == "goal_sent"
    assert row["stamp"] == "2026-07-10T14:05:09.000"
    assert isinstance(row["ts"], float)
    assert row["goal_num"] == 3


def test_writer_appends_json_lines(tmp_path):
    with patch("dome_nav.explore_telemetry.telemetry_dir", return_value=str(tmp_path)):
        writer = TelemetryWriter(source="explore", map_name="m1")
        first = build_row("explore", "session_start", {"map_name": "m1"})
        writer.write_row(first)
        writer.write_row(build_row("explore", "session_end", {"reason": "DONE"}))
        writer.close()
    assert os.path.dirname(writer.path) == str(tmp_path)
    with open(writer.path) as log:
        lines = [json.loads(line) for line in log]
    assert [line["event"] for line in lines] == ["session_start", "session_end"]
    assert lines[0] == first


def test_writer_creates_no_file_until_the_first_row(tmp_path):
    # F45: a launch stopped before any event must leave no empty file.
    with patch("dome_nav.explore_telemetry.telemetry_dir", return_value=str(tmp_path)):
        writer = TelemetryWriter(source="explore", map_name="m1")
    assert not os.path.exists(writer.path)
    writer.write_row(build_row("explore", "session_start", {}))
    assert os.path.exists(writer.path)
    writer.close()


def test_closing_an_unused_writer_creates_nothing(tmp_path):
    with patch("dome_nav.explore_telemetry.telemetry_dir", return_value=str(tmp_path)):
        writer = TelemetryWriter(source="explore", map_name="m1")
    writer.close()
    assert not os.path.exists(writer.path)


def test_files_go_under_dome_home(monkeypatch, tmp_path):
    monkeypatch.setenv("DOME_HOME", str(tmp_path))
    writer = TelemetryWriter("slam")
    writer.write_row({"event": "x"})
    writer.close()
    assert os.path.dirname(writer.path) == str(tmp_path / "telemetry")
    assert os.path.exists(writer.path)
