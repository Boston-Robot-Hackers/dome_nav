#!/usr/bin/env python3
# test_explore_events.py — unit tests for the F38 EventEmitter
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-24
# Updated: 2026-11-24
# Open Source Under MIT license

import json
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from dome_nav.explore_events import EventEmitter, log_at


def make_emitter():
    telemetry = MagicMock(source="explore")
    logger = MagicMock()
    publish_fn = MagicMock()
    return EventEmitter(telemetry, logger, publish_fn), telemetry, logger, publish_fn


def test_important_event_goes_to_telemetry_log_and_topic():
    emitter, telemetry, logger, publish_fn = make_emitter()
    row = emitter.emit("goal_sent", "Goal #1", goal_num=1)
    telemetry.write_row.assert_called_once_with(row)
    logger.info.assert_called_once()
    published = json.loads(publish_fn.call_args.args[0])
    assert published == row
    assert published["event"] == "goal_sent"
    assert published["source"] == "explore"
    assert published["goal_num"] == 1


def test_routine_event_reaches_telemetry_only():
    emitter, telemetry, logger, publish_fn = make_emitter()
    emitter.emit("no_frontier", reason="filtered")
    telemetry.write_row.assert_called_once()
    logger.info.assert_not_called()
    publish_fn.assert_not_called()


@pytest.mark.parametrize("level", ["info", "warning", "error"])
def test_summary_logged_at_requested_level(level):
    emitter, _telemetry, logger, _publish_fn = make_emitter()
    emitter.emit("wedged", "stuck", level=level)
    getattr(logger, level).assert_called_once()


def test_unknown_level_raises():
    with pytest.raises(ValueError):
        log_at(MagicMock(), "verbose", "text")


def test_info_logging_only_through_the_emitter():
    # F38: INFO is reserved for important events, which all go through
    # EventEmitter; any other INFO line would reintroduce log noise.
    package_dir = Path(__file__).parent.parent / "dome_nav"
    offenders = [
        path.name
        for path in package_dir.glob("*.py")
        if path.name != "explore_events.py" and ".info(" in path.read_text()
    ]
    assert offenders == []
