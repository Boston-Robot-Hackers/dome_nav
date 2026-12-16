#!/usr/bin/env python3
# test_event_announcer.py — unit tests for event_announcer phrases and node
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-11-24
# Updated: 2026-12-15
# Open Source Under MIT license

import json
from unittest.mock import MagicMock

import pytest
import rclpy
from std_msgs.msg import String

from dome_nav.event_announcer_node import (
    FIXED_PHRASES,
    EventAnnouncerNode,
    phrase_for,
)

SPOKEN_ROWS = [
    {"event": "session_start", "map_name": "n2402"},
    {"event": "goal_sent", "goal_num": 3, "dist_m": 2.134},
    {"event": "goal_sent", "goal_num": 3, "dist_m": -1.0},
    {"event": "goal_result", "goal_num": 3, "status": "reached"},
    {"event": "goal_result", "goal_num": 3, "status": "stuck"},
    {"event": "goal_result", "goal_num": 3, "status": "timeout"},
    {"event": "goal_result", "goal_num": 3, "status": "aborted"},
    {"event": "map_loaded", "map_name": "n2402"},
    *({"event": event} for event in FIXED_PHRASES),
    *(
        {"event": "session_end", "outcome": outcome, "reached": 5, "goals_sent": 6}
        for outcome in ("EXPLORED_DONE", "NO_TARGETS_BLOCKED", "STOPPED")
    ),
]


@pytest.mark.parametrize("row", SPOKEN_ROWS, ids=lambda row: row["event"])
def test_every_important_event_has_a_phrase(row):
    assert phrase_for(row)


def test_goal_sent_phrase_carries_number_and_rounded_distance():
    phrase = phrase_for({"event": "goal_sent", "goal_num": 3, "dist_m": 2.134})
    assert "3" in phrase
    assert "2.1" in phrase


def test_unknown_pose_goal_omits_distance():
    phrase = phrase_for({"event": "goal_sent", "goal_num": 3, "dist_m": -1.0})
    assert "-1" not in phrase


def test_failed_goal_phrase_names_the_status():
    phrase = phrase_for({"event": "goal_result", "goal_num": 2, "status": "timeout"})
    assert "timeout" in phrase


def test_session_end_phrase_carries_counts():
    row = {"event": "session_end", "outcome": "EXPLORED_DONE", "reached": 5}
    row["goals_sent"] = 6
    phrase = phrase_for(row)
    assert "5" in phrase and "6" in phrase


def session_end_row(outcome, **extra):
    row = {"event": "session_end", "outcome": outcome, "reached": 1, "goals_sent": 2}
    return {**row, **extra}


def test_session_end_phrase_carries_the_frontiers_left():
    assert "6" in phrase_for(session_end_row("EXPLORED_DONE", frontiers_left=6))


@pytest.mark.parametrize(
    ("outcome", "count"),
    [("EXPLORED_DONE", 0), ("EXPLORED_DONE", None), ("STOPPED", 6)],
)
def test_nothing_is_said_of_frontiers_when_none_are_left_or_it_was_stopped(
    outcome, count
):
    plain = phrase_for(session_end_row(outcome))
    assert phrase_for(session_end_row(outcome, frontiers_left=count)) == plain


def test_unknown_outcome_raises():
    with pytest.raises(KeyError):
        phrase_for({"event": "session_end", "outcome": "BOGUS"})


def test_unspoken_event_returns_none():
    assert phrase_for({"event": "telemetry_only_thing"}) is None


@pytest.fixture
def announcer():
    rclpy.init()
    node = EventAnnouncerNode()
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


def test_node_publishes_status_announcement(announcer):
    announcer.announcement_pub.publish = MagicMock()
    row = {"event": "goal_result", "goal_num": 1, "status": "reached"}
    announcer.on_event(String(data=json.dumps(row)))
    sent = announcer.announcement_pub.publish.call_args.args[0]
    assert sent.text == phrase_for(row)
    assert sent.priority == sent.PRIORITY_STATUS
    assert sent.source == "dome_nav"


def test_node_ignores_unspoken_event(announcer):
    announcer.announcement_pub.publish = MagicMock()
    announcer.on_event(String(data=json.dumps({"event": "telemetry_only_thing"})))
    announcer.announcement_pub.publish.assert_not_called()
