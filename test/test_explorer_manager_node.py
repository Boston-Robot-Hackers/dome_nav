#!/usr/bin/env python3
# test_explorer_manager_node.py — unit tests for ExplorerManagerNode
# Author: Pito Salas and Claude Code
# Version: 15
# Created: 2026-11-23
# Updated: 2026-12-17
# Open Source Under MIT license

import inspect
import json
import math
import queue
import re
import threading
import time
from unittest.mock import MagicMock, patch

import pytest
import rclpy
import rclpy.task
from action_msgs.msg import GoalStatus
from dome_nav_msgs.action import ExploreArea
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action.server import RCLError
from rclpy.executors import MultiThreadedExecutor

from dome_nav.explore_context import (
    OPTIONAL_HOOKS,
    ExploreParams,
    GoalDecision,
    MarkerSpec,
)
from dome_nav.frontier_algorithm import FrontierAlgorithm
from dome_nav.frontier_params import FrontierParams


class MockAlgorithm:
    # Minimal stub: implements next_goal only (no tuning_cls, so no params declared). It exposes NO
    # clusters, no diag, and none of the optional render/diagnostics hooks —
    # proving the node no longer requires latest_clusters/latest_diag or any
    # visualization surface (F23 T02). frontier_params is None: it needs only the
    # shared params and declares no frontier ROS params of its own (F23 T03).
    frontier_params = None

    def __init__(self, decision=None):
        # Default: a benign block so no-op ticks debounce without crashing.
        self.decision = decision if decision is not None else GoalDecision.blocked()

    def next_goal(self, ctx):
        return self.decision


@pytest.fixture(scope="module")
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(ros):
    from dome_nav.explorer_manager_node import ExplorerManagerNode

    with (
        patch("tf2_ros.TransformListener"),
        patch("rclpy.action.ActionClient"),
        patch(
            "dome_nav.explorer_manager_node.TelemetryWriter",
            return_value=MagicMock(source="explore", path="/fake.jsonl"),
        ),
    ):
        n = ExplorerManagerNode(algorithm=MockAlgorithm())
    n.snapshots = MagicMock()
    yield n
    n.destroy_node()


@pytest.fixture
def frontier_node(ros):
    # Node running the default FrontierAlgorithm, which self-declares its frontier
    # ROS params in the node's namespace (F23 T03).
    from dome_nav.explorer_manager_node import ExplorerManagerNode

    with (
        patch("tf2_ros.TransformListener"),
        patch("rclpy.action.ActionClient"),
        patch(
            "dome_nav.explorer_manager_node.TelemetryWriter",
            return_value=MagicMock(source="explore", path="/fake.jsonl"),
        ),
    ):
        n = ExplorerManagerNode(algorithm=FrontierAlgorithm())
    n.snapshots = MagicMock()
    yield n
    n.destroy_node()


def make_map():
    return OccupancyGrid()


def accept_goals(node):
    """Make Nav2 a fake that accepts every goal at once and never finishes it."""
    node.nav_client.server_is_ready = MagicMock(return_value=True)
    response = MagicMock()
    response.result.return_value = MagicMock(accepted=True)
    response.add_done_callback = lambda callback: callback(response)
    node.nav_client.send_goal_async = MagicMock(return_value=response)


def begin_goal(node):
    """Have a goal under way, without the bookkeeping of send_nav_goal."""
    accept_goals(node)
    node.nav_goal.send("goal", MagicMock(), MagicMock())


# --- ExploreArea session transitions (F35 T07) ---


def test_start_session_from_idle(node):
    node.state = "IDLE"
    node.robot_xy_in_map = MagicMock(return_value=(1.0, 2.0))
    assert node.start_session() is True
    assert node.state == "EXPL"


def test_start_session_from_done(node):
    node.state = "DONE"
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    assert node.start_session() is True
    assert node.state == "EXPL"


def test_start_session_while_exploring_rejected(node):
    node.state = "EXPL"
    node.goal_count = 3
    assert node.start_session() is False
    assert node.state == "EXPL"
    assert node.goal_count == 3  # not reset


def test_start_session_sets_map_name(node):
    node.state = "IDLE"
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.start_session("kitchen")
    assert node.map_name == "kitchen"


def test_stop_exploring_sets_idle(node):
    node.state = "EXPL"
    node.stop_exploring("IDLE")
    assert node.state == "IDLE"


def test_explore_goal_rejected_while_exploring(node):
    from rclpy.action import GoalResponse

    node.state = "EXPL"
    assert node.on_explore_goal(object()) == GoalResponse.REJECT


def test_explore_goal_accepted_when_idle(node):
    from rclpy.action import GoalResponse

    node.state = "IDLE"
    node.active_goal_handle = None
    assert node.on_explore_goal(object()) == GoalResponse.ACCEPT


def test_start_session_resets_blacklist_and_counters(node):
    node.state = "IDLE"
    node.blacklist = {(1.0, 2.0), (3.0, 4.0)}
    node.goal_count = 5
    node.goals_reached = 3
    node.goals_failed = 2
    node.no_target_count = 4
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.start_session()
    assert node.blacklist == set()
    assert node.goal_count == 0
    assert node.goals_reached == 0
    assert node.goals_failed == 0
    assert node.no_target_count == 0


# --- ExploreArea feedback + outcome (F35 T07) ---


def test_known_area_none_map_is_zero(node):
    assert node.known_area_m2(None) == 0.0


def test_known_area_counts_known_cells(node):
    grid = OccupancyGrid()
    grid.info.resolution = 0.5
    grid.data = [-1, 0, 100, -1]  # 2 known cells, each 0.25 m^2
    assert node.known_area_m2(grid) == pytest.approx(0.5)


def test_explore_feedback_reports_current_goal(node):
    node.current_goal_xy = (1.5, -2.0)
    node.explored_area_m2 = 3.0
    feedback = node.explore_feedback()
    assert feedback.current_goal.x == pytest.approx(1.5)
    assert feedback.current_goal.y == pytest.approx(-2.0)
    assert feedback.explored_area_m2 == pytest.approx(3.0)


def test_explore_feedback_no_goal_is_origin(node):
    node.current_goal_xy = None
    feedback = node.explore_feedback()
    assert feedback.current_goal.x == 0.0
    assert feedback.current_goal.y == 0.0


def test_explored_done_sets_outcome(node):
    from dome_nav_msgs.action import ExploreArea

    node.state = "EXPL"
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.algorithm = MockAlgorithm(GoalDecision.done())
    node.latest_map = make_map()
    node.find_and_send_goal()
    assert node.state == "DONE"
    assert node.session_outcome == ExploreArea.Result.EXPLORED_DONE


# --- find_and_send_goal via MockAlgorithm ---


def test_find_frontier_no_map_early_return(node):
    node.state = "EXPL"
    node.latest_map = None
    node.send_nav_goal = MagicMock()
    node.find_and_send_goal()
    node.send_nav_goal.assert_not_called()


def test_find_frontier_no_robot_xy_early_return(node):
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=None)
    node.send_nav_goal = MagicMock()
    node.find_and_send_goal()
    node.send_nav_goal.assert_not_called()


def test_find_frontier_blocked_increments_count(node):
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.no_target_count = 0
    node.send_nav_goal = MagicMock()
    node.algorithm = MockAlgorithm(GoalDecision.blocked())
    node.find_and_send_goal()
    assert node.no_target_count == 1
    node.send_nav_goal.assert_not_called()


def test_find_frontier_explored_done_ends_session_immediately(node):
    # EXPLORED_DONE ends the session at once — no NO_TARGET_PATIENCE wait, and
    # WITHOUT the node reading latest_clusters to decide.
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.no_target_count = 0
    node.send_nav_goal = MagicMock()
    node.dump_exhaustion = MagicMock()
    node.algorithm = MockAlgorithm(GoalDecision.done())
    node.find_and_send_goal()
    assert node.state == "DONE"
    node.send_nav_goal.assert_not_called()


def test_find_frontier_blocked_patience_clears_blacklist_once(node):
    # First patience exhaustion on a block clears the blacklist and retries —
    # it does NOT declare done.
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.no_target_count = node.NO_TARGET_PATIENCE - 1
    node.blacklist = {(1.0, 1.0)}
    node.blacklist_cleared_once = False
    node.send_nav_goal = MagicMock()
    node.algorithm = MockAlgorithm(GoalDecision.blocked())
    node.find_and_send_goal()
    assert node.state == "EXPL"
    assert node.blacklist == set()
    assert node.blacklist_cleared_once is True
    assert node.no_target_count == 0


def test_find_frontier_blocked_patience_after_clear_sets_done(node):
    # A second patience exhaustion (blacklist already cleared) gives up → done.
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.no_target_count = node.NO_TARGET_PATIENCE - 1
    node.blacklist_cleared_once = True
    node.send_nav_goal = MagicMock()
    node.dump_exhaustion = MagicMock()
    node.algorithm = MockAlgorithm(GoalDecision.blocked())
    node.find_and_send_goal()
    assert node.state == "DONE"
    node.send_nav_goal.assert_not_called()


def test_find_frontier_found_resets_patience_count(node):
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.no_target_count = 5
    node.send_nav_goal = MagicMock()
    node.algorithm = MockAlgorithm(GoalDecision.new_goal((3.0, 0.0)))
    node.find_and_send_goal()
    assert node.no_target_count == 0
    node.send_nav_goal.assert_called_once()


def test_find_frontier_sends_algorithm_goal(node):
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.send_nav_goal = MagicMock()
    node.algorithm = MockAlgorithm(GoalDecision.new_goal((1.0, 2.0)))
    node.find_and_send_goal()
    call_args = node.send_nav_goal.call_args
    sent_xy = call_args[0][0]
    assert sent_xy == (1.0, 2.0)


# --- F23 T02: visualization + diagnostics off the protocol ---
# The MockAlgorithm above exposes ONLY next_goal — no latest_clusters,
# latest_diag, or any render/diagnostics hook. These assert the node runs its
# visualization and telemetry paths against such a stub without error.


def test_protocol_no_longer_requires_cluster_state():
    # The required protocol surface must not mention frontier internals.
    from dome_nav.explore_context import ExploreAlgorithm

    annotations = getattr(ExploreAlgorithm, "__annotations__", {})
    assert "latest_clusters" not in annotations
    assert "latest_diag" not in annotations


def test_publish_markers_no_hook_does_not_publish(node):
    # Stub has no marker_spec hook -> nothing published, no error.
    node.marker_pub.publish = MagicMock()
    node.publish_markers()
    node.marker_pub.publish.assert_not_called()


def test_handle_no_target_writes_telemetry_without_cluster_state(node):
    # A stub exposing no clusters/diag still produces valid no_frontier telemetry.
    node.state = "EXPL"
    node.no_target_count = 0
    node.blacklist = set()
    node.telemetry.write_row = MagicMock()
    node.handle_no_target((0.0, 0.0), False)
    assert node.no_target_count == 1
    node.telemetry.write_row.assert_called_once()
    row = node.telemetry.write_row.call_args.args[0]
    assert row["reason"] == "filtered"
    assert "raw_clusters" not in row  # only present if the algorithm supplies it


# --- F38: important events reach /dome_nav/events; routine ones don't ---


def published_events(node):
    return [
        json.loads(c.args[0].data)["event"]
        for c in node.events_pub.publisher.publish.call_args_list
    ]


def test_no_frontier_streak_publishes_first_tick_only(node):
    node.state = "EXPL"
    node.no_target_count = 0
    node.events_pub.publisher.publish = MagicMock()
    node.telemetry.write_row = MagicMock()
    for _ in range(3):
        node.handle_no_target((0.0, 0.0), False)
    assert published_events(node) == ["no_frontier"]
    assert node.telemetry.write_row.call_count == 3


def test_goal_sent_and_result_are_published(node):
    node.events_pub.publisher.publish = MagicMock()
    node.nav_client.server_is_ready = MagicMock(return_value=True)
    node.nav_client.send_goal_async = MagicMock()
    node.state = "EXPL"
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.send_nav_goal((1.0, 0.0), (0.0, 0.0))
    node.write_goal_result((1.0, 0.0), (1.0, 0.0), "reached", 3.0)
    assert published_events(node) == ["goal_sent", "goal_result"]


def test_session_end_carries_outcome(node):
    node.events_pub.publisher.publish = MagicMock()
    node.session_outcome = ExploreArea.Result.NO_TARGETS_BLOCKED
    node.state = "EXPL"
    node.stop_exploring("DONE")
    row = json.loads(node.events_pub.publisher.publish.call_args.args[0].data)
    assert row["event"] == "session_end"
    assert row["outcome"] == "NO_TARGETS_BLOCKED"
    assert row["reason"] == "DONE"


def test_publish_event_skipped_after_shutdown(node):
    node.events_pub.publisher.publish = MagicMock()
    with patch("dome_nav.explore_events.rclpy.ok", return_value=False):
        node.events_pub("{}")
    node.events_pub.publisher.publish.assert_not_called()


def test_marker_spec_hook_published_as_marker_array(node):
    # The node adapts the algorithm's plain-data MarkerSpec into RViz markers.
    from unittest.mock import MagicMock as MM

    node.algorithm = MockAlgorithm()
    node.algorithm.marker_spec = MM(
        return_value=MarkerSpec(
            is_exploring=True,
            frontier_points=[(1.0, 2.0), (1.5, 2.0)],
            blacklist_points=[(3.0, 4.0)],
            goal_xy=(5.0, 6.0),
        )
    )
    node.marker_pub.publish = MM()
    node.publish_markers()
    (published,) = node.marker_pub.publish.call_args.args
    by_ns = {m.ns: m for m in published.markers}
    assert len(by_ns["frontiers"].points) == 2
    assert len(by_ns["blacklist"].points) == 1
    assert by_ns["goal"].pose.position.x == 5.0


def test_feedback_frontiers_remaining_comes_from_frontier_count_hook(node):
    node.algorithm = MockAlgorithm()
    node.algorithm.frontier_count = MagicMock(return_value=4)
    assert node.explore_feedback().frontiers_remaining == 4


def test_feedback_frontiers_remaining_zero_without_hook(node):
    node.algorithm = MockAlgorithm()
    assert node.explore_feedback().frontiers_remaining == 0


# --- check_goal_timeout ---


def test_timeout_not_expired_does_nothing(node):
    begin_goal(node)
    node.goal_start_time = time.monotonic()
    node.goal_timeout_s = 30.0
    node.current_goal_xy = (0.7, 0.0)
    node.check_goal_timeout()
    node.nav_goal.handle.cancel_goal_async.assert_not_called()
    assert node.nav_goal.is_active is True


def test_timeout_expired_cancels_goal(node):
    begin_goal(node)
    node.goal_start_time = 0.0
    node.goal_timeout_s = 30.0  # ancient → always expired
    mock_handle = node.nav_goal.handle
    node.current_goal_xy = (4.7, 5.0)
    node.check_goal_timeout()
    mock_handle.cancel_goal_async.assert_called_once()


def test_timeout_expired_blacklists_goal(node):
    begin_goal(node)
    node.goal_start_time = 0.0
    node.goal_timeout_s = 30.0
    node.current_goal_xy = (4.7, 5.0)
    node.blacklist = set()
    node.check_goal_timeout()
    assert (4.7, 5.0) in node.blacklist


def test_timeout_expired_clears_active_state(node):
    begin_goal(node)
    node.goal_start_time = 0.0
    node.goal_timeout_s = 30.0
    node.current_goal_xy = (0.7, 0.0)
    node.check_goal_timeout()
    assert node.nav_goal.is_active is False
    assert node.goal_start_time is None
    assert node.current_goal_xy is None


def test_timeout_result_carries_robot_position(node):
    begin_goal(node)
    node.goal_start_time = 0.0
    node.goal_timeout_s = 30.0
    node.current_goal_xy = (4.7, 5.0)
    node.robot_xy_in_map = MagicMock(return_value=(1.25, -0.5))
    node.check_goal_timeout()
    row = node.telemetry.write_row.call_args.args[0]
    assert row["status"] == "timeout"
    assert row["robot_xy"] == [1.25, -0.5]


# --- goal timeout is a ceiling that grows with goal distance (F41) ---


def send_goal_at(node, goal_xy):
    node.state = "EXPL"
    accept_goals(node)
    node.send_nav_goal(goal_xy, (0.0, 0.0))


@pytest.mark.parametrize(
    ("goal_dist_m", "expected_s"), [(0.0, 30.0), (2.0, 50.0), (4.8, 78.0)]
)
def test_goal_timeout_grows_with_distance(node, goal_dist_m, expected_s):
    send_goal_at(node, (goal_dist_m, 0.0))
    assert node.goal_timeout_s == pytest.approx(expected_s)


def test_goal_sent_row_carries_timeout(node):
    send_goal_at(node, (2.0, 0.0))
    row = node.telemetry.write_row.call_args.args[0]
    assert row["event"] == "goal_sent"
    assert row["timeout_s"] == 50.0


def test_far_goal_survives_past_old_fixed_timeout(node):
    send_goal_at(node, (3.0, 0.0))  # ceiling 60 s
    node.goal_start_time = time.monotonic() - 26.0
    node.check_goal_timeout()
    assert node.nav_goal.is_active is True
    node.goal_start_time = time.monotonic() - 61.0
    node.check_goal_timeout()
    assert node.nav_goal.is_active is False


def test_stuck_still_ends_goal_before_its_timeout(node):
    send_goal_at(node, (3.0, 0.0))
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.last_progress_time = time.monotonic() - (node.STUCK_T_S + 1.0)
    node.check_stuck()
    assert node.nav_goal.is_active is False


# --- the ceiling uses the path length when the algorithm gives one (F30) ---


class PathAlgorithm(MockAlgorithm):
    def goal_path_m(self):
        return 6.0


def test_goal_timeout_uses_path_length(node):
    node.algorithm = PathAlgorithm()
    send_goal_at(node, (2.0, 0.0))
    assert node.goal_timeout_s == pytest.approx(90.0)
    row = node.telemetry.write_row.call_args.args[0]
    assert row["path_m"] == 6.0
    assert row["dist_m"] == 2.0


def test_goal_sent_row_has_no_path_without_the_hook(node):
    send_goal_at(node, (2.0, 0.0))
    row = node.telemetry.write_row.call_args.args[0]
    assert "path_m" not in row


# --- decision record: one per goal sent (F41) ---


def test_decision_recorded_for_each_goal_sent(node):
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.nav_client.server_is_ready = MagicMock(return_value=True)
    node.nav_client.send_goal_async = MagicMock()
    node.decisions = MagicMock()
    node.algorithm = MockAlgorithm(GoalDecision.new_goal((1.0, 2.0)))
    node.find_and_send_goal()
    record = node.decisions.write.call_args.args[0]
    assert record["goal_num"] == 1
    assert record["goal_xy"] == [1.0, 2.0]
    assert record["algorithm"] == {}  # MockAlgorithm has no decision_record hook


def test_no_decision_recorded_when_goal_not_sent(node):
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.nav_client.server_is_ready = MagicMock(return_value=False)
    node.decisions = MagicMock()
    node.algorithm = MockAlgorithm(GoalDecision.new_goal((1.0, 2.0)))
    node.find_and_send_goal()
    node.decisions.write.assert_not_called()


def test_decision_write_failure_does_not_stop_exploration(node):
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.nav_client.server_is_ready = MagicMock(return_value=True)
    node.nav_client.send_goal_async = MagicMock()
    node.decisions = MagicMock()
    node.decisions.write.side_effect = OSError("disk full")
    node.algorithm = MockAlgorithm(GoalDecision.new_goal((1.0, 2.0)))
    node.find_and_send_goal()
    assert node.nav_goal.is_active is True


# --- publish_status JSON shape ---


def test_publish_status_idle_json(node):
    node.goals_reached = 0
    node.goals_failed = 0
    node.robot_xy_in_map = MagicMock(return_value=None)
    published = []
    node.status_pub.publish = lambda m: published.append(json.loads(m.data))
    node.publish_status("IDLE")
    assert published == [{"state": "IDLE", "reached": 0, "failed": 0}]


def test_publish_status_done_carries_counters(node):
    node.goals_reached = 5
    node.goals_failed = 1
    node.robot_xy_in_map = MagicMock(return_value=None)
    published = []
    node.status_pub.publish = lambda m: published.append(json.loads(m.data))
    node.publish_status("DONE")
    assert published[0] == {"state": "DONE", "reached": 5, "failed": 1}


def test_publish_status_exploring_no_goal(node):
    node.current_goal_xy = None
    node.goals_reached = 1
    node.goals_failed = 0
    node.goal_count = 2
    node.blacklist = set()
    node.no_target_count = 3
    node.robot_xy_in_map = MagicMock(return_value=(1.0, 2.0))
    published = []
    node.status_pub.publish = lambda m: published.append(json.loads(m.data))
    node.publish_status("EXPL")
    d = published[0]
    assert d["state"] == "EXPL"
    assert d["reached"] == 1
    assert d["goal_num"] == 2
    assert d["no_frontier_ticks"] == 3
    assert "goal_xy" not in d
    assert "dist_m" not in d


def test_publish_status_exploring_with_goal_fields(node):
    node.current_goal_xy = (3.0, 4.0)
    node.goals_reached = 2
    node.goals_failed = 0
    node.goal_count = 3
    node.goal_start_time = time.monotonic() - 5.0
    node.blacklist = {(1.0, 0.0), (2.0, 0.0)}
    node.no_target_count = 0
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    published = []
    node.status_pub.publish = lambda m: published.append(json.loads(m.data))
    node.publish_status("EXPL")
    d = published[0]
    assert d["state"] == "EXPL"
    assert d["reached"] == 2
    assert d["failed"] == 0
    assert d["goal_num"] == 3
    assert d["goal_xy"] == [3.0, 4.0]
    assert d["blacklisted"] == 2
    assert d["no_frontier_ticks"] == 0
    assert abs(d["dist_m"] - round(math.sqrt(9 + 16), 2)) < 1e-6


def test_publish_status_dist_correct(node):
    node.current_goal_xy = (3.0, 0.0)
    node.goals_reached = 0
    node.goals_failed = 0
    node.goal_count = 1
    node.goal_start_time = time.monotonic()
    node.blacklist = set()
    node.no_target_count = 0
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    published = []
    node.status_pub.publish = lambda m: published.append(json.loads(m.data))
    node.publish_status("EXPL")
    assert published[0]["dist_m"] == 3.0


# --- shared ExploreParams wiring (owned by the node) ---


def test_shared_params_default_from_explore_params(node):
    # The node's shared params default to the ExploreParams dataclass values.
    defaults = ExploreParams()
    assert node.params.max_explore_radius == defaults.max_explore_radius
    assert node.params.blacklist_radius == defaults.blacklist_radius


def test_blacklist_radius_is_a_ros_param(node):
    # Declared on the node itself (shared param), so it is yaml/launch-settable
    # regardless of which algorithm plugin runs.
    assert node.has_parameter("blacklist_radius")


def test_blacklist_radius_override_reaches_explore_params(ros):
    # Injected at construction (declare-time), mirroring a yaml/launch override.
    from rclpy.node import Node

    from dome_nav.explorer_manager_node import ExplorerManagerNode

    real_declare = Node.declare_parameter

    def declare_with_radius_override(self, name, value=None, *args, **kwargs):
        if name == "blacklist_radius":
            value = 0.7
        return real_declare(self, name, value, *args, **kwargs)

    with (
        patch("tf2_ros.TransformListener"),
        patch("rclpy.action.ActionClient"),
        patch(
            "dome_nav.explorer_manager_node.TelemetryWriter",
            return_value=MagicMock(source="explore", path="/fake.jsonl"),
        ),
        patch.object(Node, "declare_parameter", declare_with_radius_override),
    ):
        n = ExplorerManagerNode(algorithm=MockAlgorithm())
    assert n.params.blacklist_radius == 0.7
    n.destroy_node()


# --- FrontierAlgorithm self-declares its frontier ROS params (F23 T03) ---


def test_frontier_params_defaults_match_dataclass(frontier_node):
    # The frontier ROS params the algorithm declares default to the FrontierParams
    # dataclass values, so yaml/launch overrides layer on a consistent baseline.
    fp = frontier_node.algorithm.frontier_params
    defaults = FrontierParams()
    assert fp.min_frontier_size == defaults.min_frontier_size
    assert fp.min_frontier_dist == defaults.min_frontier_dist
    assert fp.max_frontier_dist == defaults.max_frontier_dist
    assert fp.frontier_buffer_cells == defaults.frontier_buffer_cells
    assert fp.goal_inset_m == defaults.goal_inset_m


def test_frontier_params_declared_as_ros_params(frontier_node):
    # Declared in the node's namespace so they stay yaml/launch settable.
    for name in (
        "min_frontier_size",
        "min_frontier_dist",
        "max_frontier_dist",
        "frontier_buffer_cells",
        "goal_inset_m",
    ):
        assert frontier_node.has_parameter(name)


# --- a shared-only plugin runs without the frontier params declared (F23 T03) ---


def test_shared_only_plugin_declares_no_frontier_params(node):
    # MockAlgorithm needs only the shared params; the node must NOT have declared
    # any frontier ROS param on its behalf.
    for name in (
        "min_frontier_size",
        "min_frontier_dist",
        "max_frontier_dist",
        "frontier_buffer_cells",
        "goal_inset_m",
    ):
        assert not node.has_parameter(name)


def test_shared_only_plugin_ticks_without_frontier_params(node):
    # A find-and-send tick must run cleanly for a plugin carrying no frontier
    # tuning (frontier_params is None) — no frontier param lookups blow up.
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.send_nav_goal = MagicMock()
    node.algorithm = MockAlgorithm(GoalDecision.new_goal((1.0, 2.0)))
    node.publish_markers()  # no marker_spec hook -> must not raise
    node.find_and_send_goal()
    node.send_nav_goal.assert_called_once()


# --- goal_within_costmap_bounds bounds check (worldToMap guard) ---


def costmap_2m(resolution=0.05):
    # 40x40 cell costmap (2m x 2m) with origin at (0,0), all free.
    cm = OccupancyGrid()
    cm.info.resolution = resolution
    cm.info.width = 40
    cm.info.height = 40
    cm.info.origin.position.x = 0.0
    cm.info.origin.position.y = 0.0
    cm.data = [0] * (40 * 40)
    return cm


def test_goal_in_costmap_true_when_no_costmap_yet(node):
    # Startup must not be blocked before the first costmap arrives.
    node.latest_global_costmap = None
    assert node.goal_within_costmap_bounds((5.0, 5.0)) is True


def test_goal_in_costmap_true_for_interior_goal(node):
    node.latest_global_costmap = costmap_2m()
    assert node.goal_within_costmap_bounds((1.0, 1.0)) is True


def test_goal_in_costmap_false_for_goal_past_edge(node):
    # 2m-wide costmap; a goal at x=2.05m maps one cell past the east edge, the
    # exact worldToMap failure that aborted planning with PLAN/NO_VALID_PATH.
    node.latest_global_costmap = costmap_2m()
    assert node.goal_within_costmap_bounds((2.05, 1.0)) is False
    assert node.goal_within_costmap_bounds((1.0, -0.1)) is False


# --- goal_is_lethal guard (F27 T02) ---


def set_cell(cm, xy, cost):
    info = cm.info
    col = int((xy[0] - info.origin.position.x) / info.resolution)
    row = int((xy[1] - info.origin.position.y) / info.resolution)
    cm.data[row * info.width + col] = cost


class SequenceAlgorithm:
    # Yields a fixed sequence of decisions, one per next_goal call, so a test can
    # exercise the reselect loop across multiple candidates.
    frontier_params = None

    def __init__(self, decisions):
        self.decisions = list(decisions)

    def next_goal(self, ctx):
        return self.decisions.pop(0) if self.decisions else GoalDecision.blocked()


def test_goal_is_lethal_false_when_no_costmap(node):
    # Startup stays permissive before the first costmap arrives.
    node.latest_global_costmap = None
    assert node.goal_is_lethal((1.0, 1.0)) is False


def test_goal_is_lethal_false_for_free_cell(node):
    node.latest_global_costmap = costmap_2m()
    assert node.goal_is_lethal((1.0, 1.0)) is False


def test_goal_is_lethal_true_for_lethal_cell(node):
    cm = costmap_2m()
    set_cell(cm, (1.0, 1.0), 100)  # scaled OccupancyGrid lethal
    node.latest_global_costmap = cm
    assert node.goal_is_lethal((1.0, 1.0)) is True


def test_goal_is_lethal_true_for_inscribed_cell(node):
    # Inscribed (99) = footprint guaranteed in collision -> treated as lethal.
    cm = costmap_2m()
    set_cell(cm, (1.0, 1.0), 99)
    node.latest_global_costmap = cm
    assert node.goal_is_lethal((1.0, 1.0)) is True


def test_goal_is_lethal_false_for_inflation_below_threshold(node):
    cm = costmap_2m()
    set_cell(cm, (1.0, 1.0), 98)  # high inflation but not lethal/inscribed
    node.latest_global_costmap = cm
    assert node.goal_is_lethal((1.0, 1.0)) is False


def test_goal_is_lethal_false_out_of_bounds(node):
    # None cost (out of bounds) is not lethal; bounds are the bounds guard's job.
    node.latest_global_costmap = costmap_2m()
    assert node.goal_is_lethal((2.05, 1.0)) is False


def test_find_and_send_goal_skips_lethal_candidate(node):
    # A lethal (post-nudge) candidate is excluded and next_goal is re-asked; the
    # next free candidate is dispatched instead of aborting on a lethal goal.
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.send_nav_goal = MagicMock()
    cm = costmap_2m()
    set_cell(cm, (1.0, 1.0), 100)  # first candidate lands on lethal
    node.latest_global_costmap = cm
    node.algorithm = SequenceAlgorithm(
        [
            GoalDecision.new_goal((1.0, 1.0)),  # lethal -> skipped
            GoalDecision.new_goal((0.5, 0.5)),  # free  -> sent
        ]
    )
    node.find_and_send_goal()
    node.send_nav_goal.assert_called_once_with((0.5, 0.5), (0.0, 0.0))


# --- F22 T03: runtime algorithm selector ---


def test_explore_algorithm_param_declared(node):
    assert node.has_parameter("explore_algorithm")
    assert node.get_parameter("explore_algorithm").value == "frontier"


def test_default_algorithm_is_frontier(frontier_node):
    assert isinstance(frontier_node.algorithm, FrontierAlgorithm)


def test_unknown_explore_algorithm_param_falls_back_to_frontier(ros):
    # An unknown explore_algorithm param value must fall back to the default
    # FrontierAlgorithm and log a warning. The node reads the param during
    # __init__, so the bogus value is injected by patching declare_parameter —
    # a post-construction set_parameter would be too late.
    from rclpy.node import Node

    from dome_nav.explorer_manager_node import ExplorerManagerNode

    real_declare = Node.declare_parameter

    def declare_with_bogus_algorithm(self, name, value=None, *args, **kwargs):
        if name == "explore_algorithm":
            value = "not_a_real_algorithm"
        return real_declare(self, name, value, *args, **kwargs)

    with (
        patch("tf2_ros.TransformListener"),
        patch("rclpy.action.ActionClient"),
        patch(
            "dome_nav.explorer_manager_node.TelemetryWriter",
            return_value=MagicMock(source="explore", path="/fake.jsonl"),
        ),
        patch.object(Node, "declare_parameter", declare_with_bogus_algorithm),
        patch.object(ExplorerManagerNode, "get_logger") as mock_get_logger,
    ):
        n = ExplorerManagerNode()
    assert isinstance(n.algorithm, FrontierAlgorithm)
    mock_get_logger.return_value.warning.assert_called_once()
    n.destroy_node()


# --- failure counter covers watchdog paths (telemetry honesty regression) ---


def test_timeout_increments_goals_failed(node):
    begin_goal(node)
    node.goal_start_time = 0.0
    node.goal_timeout_s = 30.0
    node.current_goal_xy = (4.7, 5.0)
    node.goals_failed = 0
    node.check_goal_timeout()
    assert node.goals_failed == 1


def test_stuck_increments_goals_failed(node):
    begin_goal(node)
    node.goal_start_time = 0.0
    node.goal_timeout_s = 30.0
    node.current_goal_xy = (5.0, 0.0)
    node.robot_xy_in_map = lambda: (0.0, 0.0)
    node.best_dist_to_goal = 5.0
    node.last_progress_xy = (0.0, 0.0)
    node.last_progress_time = 0.0  # ancient → stuck window expired
    node.goals_failed = 0
    node.check_stuck()
    assert node.goals_failed == 1


# --- wedge detector: consecutive same-pose stucks stop the session ---


def make_stuck(node, goal_xy, robot_xy):
    begin_goal(node)
    node.goal_start_time = 0.0
    node.goal_timeout_s = 30.0
    node.current_goal_xy = goal_xy
    node.robot_xy_in_map = lambda: robot_xy
    node.best_dist_to_goal = math.dist(robot_xy, goal_xy)  # no progress made
    node.last_progress_xy = robot_xy
    node.last_progress_time = 0.0
    node.check_stuck()


def test_wedge_same_pose_stucks_stop_session(node):
    node.state = "EXPL"
    for i in range(node.WEDGED_STUCK_LIMIT):
        make_stuck(node, (5.0 + i, 0.0), (1.0, 1.0))
    assert node.state == "IDLE"
    assert node.stuck_streak == node.WEDGED_STUCK_LIMIT
    # Regression (I14): a wedge used to leave the default EXPLORED_DONE outcome.
    assert node.session_outcome == ExploreArea.Result.NO_TARGETS_BLOCKED


def test_wedge_streak_resets_when_pose_changes(node):
    node.state = "EXPL"
    make_stuck(node, (5.0, 0.0), (1.0, 1.0))
    make_stuck(node, (6.0, 0.0), (2.0, 2.0))  # moved — streak restarts
    make_stuck(node, (7.0, 0.0), (2.0, 2.0))
    assert node.state == "EXPL"
    assert node.stuck_streak == 2


def test_wedge_streak_resets_on_reached_goal(node):
    node.state = "EXPL"
    make_stuck(node, (5.0, 0.0), (1.0, 1.0))
    make_stuck(node, (6.0, 0.0), (1.0, 1.0))
    assert node.stuck_streak == 2
    begin_goal(node)
    node.current_goal_xy = (2.0, 2.0)
    node.goal_start_time = time.monotonic()
    node.on_goal_result(
        (2.0, 2.0), time.monotonic(), goal_result(GoalStatus.STATUS_SUCCEEDED)
    )
    assert node.stuck_streak == 0
    assert node.state == "EXPL"


# --- goal rejection clears full active-goal state (stale status regression) ---


def test_rejected_goal_clears_all_active_state(node):
    send_goal_at(node, (3.0, 4.0))
    node.nav_goal.cancel()
    node.latest_global_costmap = None
    node.robot_xy_in_map = lambda: None
    response = node.nav_client.send_goal_async.return_value
    response.result.return_value.accepted = False
    node.send_nav_goal((3.0, 4.0), (0.0, 0.0))
    assert node.nav_goal.is_active is False
    assert node.current_goal_xy is None
    assert node.goal_start_time is None
    assert (3.0, 4.0) in node.blacklist


# --- I46: a goal must not outlive the stop that should cancel it ---


def test_no_goal_is_sent_when_the_session_ends_while_choosing(node):
    class SlowAlgorithm(MockAlgorithm):
        def next_goal(self, ctx):
            node.stop_exploring("IDLE")  # arrives on another thread meanwhile
            return GoalDecision.new_goal((1.0, 2.0))

    accept_goals(node)
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.algorithm = SlowAlgorithm()
    node.find_and_send_goal()
    node.nav_client.send_goal_async.assert_not_called()
    assert node.nav_goal.is_active is False


def test_stop_before_nav2_accepts_cancels_the_goal_once_accepted(node):
    send_goal_at(node, (1.0, 2.0))
    node.nav_goal.cancel()
    response = MagicMock()
    node.nav_client.send_goal_async = MagicMock(return_value=response)
    node.send_nav_goal((1.0, 2.0), (0.0, 0.0))
    node.stop_exploring("IDLE")
    handle = response.result.return_value
    handle.accepted = True
    on_response = response.add_done_callback.call_args.args[0]
    on_response(response)
    handle.cancel_goal_async.assert_called_once()


def test_late_result_of_a_cancelled_goal_leaves_the_same_spot_alone(node):
    send_goal_at(node, (1.0, 2.0))
    old = node.nav_goal.handle.get_result_async.return_value
    late_result = old.add_done_callback.call_args.args[0]
    node.cancel_active_goal()
    send_goal_at(node, (1.0, 2.0))
    old.result.return_value = goal_result(GoalStatus.STATUS_CANCELED)
    late_result(old)
    assert node.nav_goal.is_active is True
    assert node.current_goal_xy == (1.0, 2.0)
    assert node.blacklist == set()
    assert node.goals_failed == 0


def goal_result(status: int) -> MagicMock:
    return MagicMock(status=status)


def test_on_goal_result_reached_not_blacklisted(node):
    # Regression: successes were blacklisted too, and the blacklist_radius circle
    # around every reached goal killed live frontier cells — over-accumulation
    # ended sessions prematurely. Only failures blacklist.
    begin_goal(node)
    node.current_goal_xy = (1.0, 2.0)
    node.goal_start_time = time.monotonic()
    node.blacklist = set()
    node.on_goal_result(
        (1.0, 2.0), time.monotonic(), goal_result(GoalStatus.STATUS_SUCCEEDED)
    )
    assert node.goals_reached == 1
    assert node.blacklist == set()


def test_on_goal_result_failure_still_blacklisted(node):
    begin_goal(node)
    node.current_goal_xy = (1.0, 2.0)
    node.goal_start_time = time.monotonic()
    node.blacklist = set()
    node.on_goal_result(
        (1.0, 2.0), time.monotonic(), goal_result(GoalStatus.STATUS_CANCELED)
    )
    assert node.goals_failed == 1
    assert (1.0, 2.0) in node.blacklist


# --- I14: START_OCCUPIED blames the robot's pose, not the goal ---


def aborted_result(error_code: int) -> MagicMock:
    result = goal_result(GoalStatus.STATUS_ABORTED)
    result.result.error_code = error_code
    result.result.error_msg = "planner failed"
    return result


def fail_active_goal(node, goal_xy, robot_xy, error_code):
    node.state = "EXPL"
    node.current_goal_xy = goal_xy
    node.goal_start_time = time.monotonic()
    node.latest_global_costmap = None
    node.latest_local_costmap = None
    node.robot_xy_in_map = lambda: robot_xy
    node.on_goal_result(goal_xy, time.monotonic(), aborted_result(error_code))


START_OCCUPIED = ComputePathToPose.Result.START_OCCUPIED


def test_start_occupied_does_not_blacklist_the_goal(node):
    # Regression (I14, live 2026-11-23): a phantom cell under the robot made every
    # plan fail with START_OCCUPIED, and the explorer blacklisted 25 good
    # frontiers in 25 s.
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), START_OCCUPIED)
    assert (2.0, 2.0) not in node.blacklist
    assert node.goals_failed == 1
    assert node.state == "EXPL"


def test_repeated_start_occupied_stops_as_blocked(node):
    for i in range(node.WEDGED_STUCK_LIMIT):
        fail_active_goal(node, (2.0 + i, 2.0), (0.32, -0.53), START_OCCUPIED)
    assert node.state == "IDLE"
    assert node.blacklist == set()
    assert node.session_outcome == ExploreArea.Result.NO_TARGETS_BLOCKED


def test_other_planner_failures_still_blacklist(node):
    no_path = ComputePathToPose.Result.NO_VALID_PATH
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), no_path)
    assert (2.0, 2.0) in node.blacklist
    assert node.stuck_streak == 0


# --- I15: aborting the ExploreArea goal after shutdown must not raise ---


def test_execute_explore_survives_abort_after_shutdown(node):
    # Regression (I15, live 2026-11-23): on SIGTERM the context shuts down first,
    # so abort()'s status broadcast raised RCLError and printed a traceback.
    goal_handle = MagicMock()
    goal_handle.request.map_name = ""
    goal_handle.is_cancel_requested = False
    goal_handle.abort.side_effect = RCLError("feedback publisher is invalid")
    with (
        patch("dome_nav.explorer_manager_node.rclpy.ok", return_value=False),
        patch.object(node, "start_session"),
    ):
        result = node.execute_explore(goal_handle)
    goal_handle.abort.assert_called_once()
    assert result.outcome == node.session_outcome
    assert node.active_goal_handle is None


# --- I01 (dome_mission issue tracker): explore_tick's on-demand grid fetch
# races a concurrently spinning executor. `fetch_grid` (via rclpy's
# `wait_for_message`) creates a subscription, blocks on a private WaitSet
# outside the executor, then destroys the subscription — mutating the node's
# entity list from whatever thread calls it. `explore_tick` (a real 1Hz timer
# callback) calls it whenever there's no active goal, from a worker thread
# under the MultiThreadedExecutor + ReentrantCallbackGroup this node runs
# under (see main()), concurrently with the main thread's own wait-set-rebuild
# loop. When a destroy lands mid-rebuild, rclpy raises
# `InvalidHandle: cannot use Destroyable because destruction was requested`,
# which is exactly what crashed explorer_manager_node live (dome_mission
# process/05-issues/open/I01-explore-manager-crash-on-completion.md).
#
# This test never calls fetch_grid (or explore_tick) directly — it only ever
# calls the real public start_session(), the same entry point
# execute_explore uses, then lets the node's own real timer drive
# explore_tick -> find_and_send_goal -> fetch_grid exactly as production
# does. The one liberty taken for test speed: EXPLORE_HZ is patched higher
# before construction (the timer period is fixed at __init__ time), so many
# real ticks happen per second instead of one. With MockAlgorithm's default
# "always blocked" decision, no nav goal is ever sent, so nav_goal
# stays inactive and every tick re-enters the fetch_grid branch — the session
# naturally ends after NO_TARGET_PATIENCE-driven ticks, so the test restarts
# it via start_session() in a loop to keep generating fresh fetch_grid calls
# for the whole test window.
#
# Timing-dependent by nature: it fails on the buggy fetch_grid most runs
# within the time budget below, but a race is never 100% guaranteed on any
# given run. Not part of the plain fast suite; marked manual.
#
# Catching it: the InvalidHandle exception doesn't reliably propagate out of
# executor.spin() itself — the MultiThreadedExecutor dispatches ready-waitable
# handling through its own rclpy.task.Future/Task machinery, and a raise
# inside that gets stashed via Future.set_exception() rather than raised
# synchronously. If nothing calls .result()/.exception() on that Future, it
# is silently dropped except for a stderr print from Future.__del__ at GC
# time ("The following exception was never retrieved: ...") — easy to miss
# and not something a bare try/except around spin() catches. So this test
# patches rclpy.task.Future.set_exception for its duration to capture every
# exception the executor's internal task machinery records, in addition to
# the try/except around spin() itself (belt and suspenders: some failures
# may still raise synchronously on the spin thread).


@pytest.mark.manual
def test_explore_tick_survives_concurrent_executor_spin(ros):
    from dome_nav.explorer_manager_node import ExplorerManagerNode

    with (
        patch("tf2_ros.TransformListener"),
        patch("rclpy.action.ActionClient"),
        patch(
            "dome_nav.explorer_manager_node.TelemetryWriter",
            return_value=MagicMock(source="explore", path="/fake.jsonl"),
        ),
        patch.object(ExplorerManagerNode, "EXPLORE_HZ", 200.0),
    ):
        node = ExplorerManagerNode(algorithm=MockAlgorithm())

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    errors: queue.Queue = queue.Queue()

    def spin():
        try:
            executor.spin()
        except Exception as exc:  # noqa: BLE001 — re-raised on the main thread
            errors.put(exc)

    original_set_exception = rclpy.task.Future.set_exception

    def capturing_set_exception(self, exception):
        errors.put(exception)
        original_set_exception(self, exception)

    spin_thread = threading.Thread(target=spin, daemon=True)
    with patch.object(rclpy.task.Future, "set_exception", capturing_set_exception):
        spin_thread.start()
        try:
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and errors.empty():
                if node.state in ("IDLE", "DONE"):
                    node.start_session()
                time.sleep(0.02)
        finally:
            # Executor.shutdown destroys its guard condition before callbacks
            # already queued have run, so an error raised during teardown is
            # rclpy's, not the node's. Count only what the window raised.
            window_errors = [errors.get() for _ in range(errors.qsize())]
            executor.shutdown()
            spin_thread.join(timeout=5.0)
            node.destroy_node()

    assert not window_errors, f"executor thread crashed: {window_errors[0]!r}"


def test_cancel_records_stopped_outcome_in_session_end(node):
    # Regression (F38): cancel used to log session_end with the default
    # EXPLORED_DONE outcome, so "stopped" was indistinguishable from "done".
    node.events_pub.publisher.publish = MagicMock()
    goal_handle = MagicMock()
    goal_handle.request.map_name = ""
    goal_handle.is_cancel_requested = True
    with patch.object(node, "start_session", side_effect=lambda _name: None):
        node.state = "EXPL"
        node.execute_explore(goal_handle)
    row = json.loads(node.events_pub.publisher.publish.call_args.args[0].data)
    assert row["outcome"] == "STOPPED"


def test_blacklist_clear_is_an_important_event(node):
    node.state = "EXPL"
    node.events_pub.publisher.publish = MagicMock()
    node.blacklist = {(1.0, 1.0)}
    node.blacklist_cleared_once = False
    node.no_target_count = node.NO_TARGET_PATIENCE - 1
    node.handle_no_target((0.0, 0.0), False)
    assert published_events(node)[-1] == "blacklist_cleared"
    assert node.blacklist == set()


# --- I18: a session end asks slam_manager to save the map ---


def test_stop_exploring_requests_a_map_save(node):
    node.save_map_client.service_is_ready = MagicMock(return_value=True)
    node.save_map_client.call_async = MagicMock()
    node.state = "EXPL"
    node.stop_exploring("DONE")
    node.save_map_client.call_async.assert_called_once()


def test_stop_exploring_warns_when_save_service_is_absent(node):
    node.save_map_client.service_is_ready = MagicMock(return_value=False)
    node.save_map_client.call_async = MagicMock()
    warning = MagicMock()
    node.get_logger = MagicMock(return_value=MagicMock(warning=warning))
    node.state = "EXPL"
    node.stop_exploring("DONE")
    node.save_map_client.call_async.assert_not_called()
    assert "map not saved" in warning.call_args.args[0]


# --- F45: a session ends once (I29) ---


def test_session_ends_once_when_stopped_twice(node):
    node.save_map_client.service_is_ready = MagicMock(return_value=True)
    node.save_map_client.call_async = MagicMock()
    node.telemetry.write_row = MagicMock()
    node.state = "EXPL"
    node.stop_exploring("DONE")
    node.stop_exploring("DONE")
    events = [c.args[0]["event"] for c in node.telemetry.write_row.call_args_list]
    assert events.count("session_end") == 1
    node.save_map_client.call_async.assert_called_once()


def test_tick_does_not_overlap_itself(node):
    # Regression (I29): a tick slower than the 1Hz timer ran again on another
    # thread, and each overlapping tick ended the session.
    entered = threading.Event()
    release = threading.Event()
    calls = []

    def slow_advance():
        calls.append(1)
        entered.set()
        release.wait(timeout=5.0)

    node.advance_session = slow_advance
    first = threading.Thread(target=node.explore_tick)
    first.start()
    assert entered.wait(timeout=5.0)
    node.explore_tick()  # the timer fires again while the first tick runs
    release.set()
    first.join(timeout=5.0)
    assert len(calls) == 1
    node.explore_tick()  # and ticks run again once it has finished
    assert len(calls) == 2


def test_tick_after_session_end_does_nothing(node):
    node.state = "DONE"
    node.find_and_send_goal = MagicMock()
    node.telemetry.write_row = MagicMock()
    node.explore_tick()
    node.find_and_send_goal.assert_not_called()
    node.telemetry.write_row.assert_not_called()


# --- F45: rejected candidates on telemetry rows ---


def ready_to_pick(node, decisions):
    node.state = "EXPL"
    node.latest_map = make_map()
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.nav_client.server_is_ready = MagicMock(return_value=True)
    node.nav_client.send_goal_async = MagicMock()
    node.decisions = MagicMock()
    node.telemetry.write_row = MagicMock()
    node.algorithm = SequenceAlgorithm(decisions)


def rows_of(node, event):
    return [
        c.args[0]
        for c in node.telemetry.write_row.call_args_list
        if c.args[0]["event"] == event
    ]


def test_goal_sent_lists_rejected_candidates_with_reason_and_cost(node):
    costmap = costmap_2m()
    set_cell(costmap, (1.0, 1.0), 100)
    node.latest_global_costmap = costmap
    ready_to_pick(
        node,
        [
            GoalDecision.new_goal((1.0, 1.0)),  # lethal
            GoalDecision.new_goal((5.0, 5.0)),  # outside the 2 m costmap
            GoalDecision.new_goal((0.5, 0.5)),
        ],
    )
    node.find_and_send_goal()
    row = rows_of(node, "goal_sent")[0]
    assert row["goal_xy"] == [0.5, 0.5]
    assert row["rejected"] == [
        {"xy": [1.0, 1.0], "why": "lethal", "cost": 100},
        {"xy": [5.0, 5.0], "why": "outside_costmap", "cost": None},
    ]


def test_rejected_is_empty_not_absent_when_nothing_was_dropped(node):
    ready_to_pick(node, [GoalDecision.new_goal((0.5, 0.5))])
    node.find_and_send_goal()
    assert rows_of(node, "goal_sent")[0]["rejected"] == []


def test_no_frontier_row_lists_rejected_candidates(node):
    costmap = costmap_2m()
    set_cell(costmap, (1.0, 1.0), 99)
    node.latest_global_costmap = costmap
    ready_to_pick(node, [GoalDecision.new_goal((1.0, 1.0))])
    node.find_and_send_goal()
    row = rows_of(node, "no_frontier")[0]
    assert row["rejected"] == [{"xy": [1.0, 1.0], "why": "lethal", "cost": 99}]


def test_rejected_list_is_per_tick(node):
    costmap = costmap_2m()
    set_cell(costmap, (1.0, 1.0), 99)
    node.latest_global_costmap = costmap
    ready_to_pick(node, [GoalDecision.new_goal((1.0, 1.0))])
    node.find_and_send_goal()
    node.find_and_send_goal()  # the algorithm now offers nothing
    assert rows_of(node, "no_frontier")[1]["rejected"] == []


# --- F45: snapshots of the map and global costmap ---


def snapshot_triggers(node):
    return [c.args[0]["trigger"] for c in node.snapshots.write.call_args_list]


@pytest.mark.parametrize("status", ["stuck", "timeout", "ABORTED"])
def test_snapshot_written_for_a_goal_not_reached(node, status):
    node.write_goal_result((1.0, 0.0), (0.2, 0.0), status, 20.0, "blacklisting")
    assert snapshot_triggers(node) == [f"goal_result:{status}"]
    record = node.snapshots.write.call_args.args[0]
    assert record["goal_xy"] == [1.0, 0.0]
    assert record["robot_xy"] == [0.2, 0.0]


def test_no_snapshot_for_a_reached_goal(node):
    node.write_goal_result((1.0, 0.0), (1.0, 0.0), "reached", 3.0)
    node.snapshots.write.assert_not_called()


def test_snapshot_on_first_and_last_tick_of_a_no_target_streak(node):
    node.state = "EXPL"
    node.no_target_count = 0
    node.blacklist_cleared_once = True
    node.dump_exhaustion = MagicMock()
    for _ in range(node.NO_TARGET_PATIENCE):
        node.handle_no_target((0.0, 0.0), False)
    assert snapshot_triggers(node) == ["no_target_first", "no_target_last"]


def test_snapshot_mode_all_adds_one_per_goal_sent(node):
    node.snapshot_mode = "all"
    ready_to_pick(node, [GoalDecision.new_goal((0.5, 0.5))])
    node.find_and_send_goal()
    assert snapshot_triggers(node) == ["goal_sent"]


def test_failures_mode_writes_no_snapshot_for_a_goal_sent(node):
    ready_to_pick(node, [GoalDecision.new_goal((0.5, 0.5))])
    node.find_and_send_goal()
    node.snapshots.write.assert_not_called()


def test_snapshot_mode_off_writes_nothing(node):
    node.snapshot_mode = "off"
    node.write_goal_result((1.0, 0.0), (0.2, 0.0), "stuck", 20.0, "blacklisting")
    node.snapshots.write.assert_not_called()


def test_snapshot_holds_map_and_costmap(node):
    node.latest_map = costmap_2m()
    node.latest_global_costmap = costmap_2m()
    node.write_goal_result((1.0, 0.0), (0.2, 0.0), "stuck", 20.0, "blacklisting")
    record = node.snapshots.write.call_args.args[0]
    assert record["map_info"]["width"] == 40
    assert record["costmap_zlib_b64"]


def test_snapshot_records_a_missing_costmap_as_null(node):
    node.latest_map = costmap_2m()
    node.latest_global_costmap = None
    node.write_goal_result((1.0, 0.0), (0.2, 0.0), "stuck", 20.0, "blacklisting")
    record = node.snapshots.write.call_args.args[0]
    assert record["costmap_info"] is None
    assert record["costmap_zlib_b64"] is None


def test_failed_snapshot_write_does_not_stop_the_run(node):
    node.snapshots.write.side_effect = OSError("disk full")
    warning = MagicMock()
    node.get_logger = MagicMock(return_value=MagicMock(warning=warning))
    node.write_snapshot("goal_result:stuck", (1.0, 0.0), (0.2, 0.0))
    assert "Snapshot not written" in warning.call_args.args[0]


# --- F46: after "Start occupied", wait for a new map before the next goal ---

OTHER_PLANNER_ERROR = ComputePathToPose.Result.NO_VALID_PATH


def tick_ready(node):
    node.find_and_send_goal = MagicMock()
    node.publish_status = MagicMock()
    node.publish_markers = MagicMock()
    node.start_xy = (0.0, 0.0)


def test_start_occupied_begins_a_wait_for_a_fresh_map(node):
    node.telemetry.write_row = MagicMock()
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), START_OCCUPIED)
    assert node.fresh_map_wait is not None
    assert len(rows_of(node, "start_occupied_wait")) == 1


def test_other_planner_failures_begin_no_wait(node):
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), OTHER_PLANNER_ERROR)
    assert node.fresh_map_wait is None


def test_no_goal_is_sent_while_waiting_for_a_fresh_map(node):
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), START_OCCUPIED)
    tick_ready(node)
    node.explore_tick()
    node.find_and_send_goal.assert_not_called()


def test_goal_is_sent_once_a_new_map_has_settled(node):
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), START_OCCUPIED)
    tick_ready(node)
    node.on_map(make_map())
    node.last_map_time -= node.FRESH_MAP_SETTLE_S
    node.explore_tick()
    node.find_and_send_goal.assert_called_once()
    assert node.fresh_map_wait is None


def test_a_new_map_is_given_time_to_reach_the_costmap(node):
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), START_OCCUPIED)
    tick_ready(node)
    node.on_map(make_map())  # arrived this instant: the costmap has not used it
    node.explore_tick()
    node.find_and_send_goal.assert_not_called()


def test_a_map_from_before_the_abort_does_not_end_the_wait(node):
    node.on_map(make_map())
    node.last_map_time -= 60.0
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), START_OCCUPIED)
    tick_ready(node)
    node.explore_tick()
    node.find_and_send_goal.assert_not_called()


def test_wait_gives_up_when_no_map_comes(node):
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), START_OCCUPIED)
    tick_ready(node)
    seq, started = node.fresh_map_wait
    node.fresh_map_wait = (seq, started - node.FRESH_MAP_WAIT_MAX_S)
    warning = MagicMock()
    node.get_logger = MagicMock(return_value=MagicMock(warning=warning))
    node.explore_tick()
    node.find_and_send_goal.assert_called_once()
    assert "retrying anyway" in warning.call_args.args[0]


def test_wedge_stop_begins_no_wait(node):
    for i in range(node.WEDGED_STUCK_LIMIT):
        fail_active_goal(node, (2.0 + i, 2.0), (0.32, -0.53), START_OCCUPIED)
        if i < node.WEDGED_STUCK_LIMIT - 1:
            node.fresh_map_wait = None
    assert node.state != "EXPL"
    assert node.fresh_map_wait is None


def test_new_session_clears_a_pending_wait(node):
    fail_active_goal(node, (2.0, 2.0), (0.32, -0.53), START_OCCUPIED)
    node.reset_session()
    assert node.fresh_map_wait is None


# --- TF46.14: patience running out ends done when nothing could change ---


def run_out_of_patience(node, is_settled: bool):
    node.state = "EXPL"
    node.no_target_count = 0
    node.blacklist = {(1.0, 1.0)}
    node.dump_exhaustion = MagicMock()
    for _ in range(node.NO_TARGET_PATIENCE):
        node.handle_no_target((0.0, 0.0), is_settled)


def test_settled_no_target_streak_ends_explored_done(node):
    run_out_of_patience(node, is_settled=True)
    assert node.state == "DONE"
    assert node.session_outcome == ExploreArea.Result.EXPLORED_DONE
    assert not node.blacklist_cleared_once


def test_unsettled_no_target_streak_clears_the_blacklist_and_goes_on(node):
    run_out_of_patience(node, is_settled=False)
    assert node.state == "EXPL"
    assert node.blacklist_cleared_once
    assert node.blacklist == set()


def test_session_started_during_teardown_keeps_its_subscriptions(node):
    # Regression for I34: a session started while the last one is still tearing
    # down must not lose its TF listener and grid subscriptions to that teardown.
    node.state = "IDLE"
    assert node.start_session() is True
    in_teardown = threading.Event()
    release_teardown = threading.Event()
    original_stop_tf = node.stop_tf

    def held_stop_tf():
        in_teardown.set()
        release_teardown.wait(timeout=5.0)
        original_stop_tf()

    node.stop_tf = held_stop_tf
    stopper = threading.Thread(target=node.stop_exploring, args=("DONE",))
    starter = threading.Thread(target=node.start_session)
    stopper.start()
    assert in_teardown.wait(timeout=5.0)
    starter.start()
    starter.join(timeout=0.3)
    release_teardown.set()
    stopper.join(timeout=5.0)
    starter.join(timeout=5.0)
    assert not stopper.is_alive() and not starter.is_alive()
    assert node.state == "EXPL"
    assert node.tf_listener is not None
    assert node.map_sub is not None


def test_call_hook_rejects_a_misspelt_hook_name(node):
    with pytest.raises(ValueError, match="failure_reprot"):
        node.call_hook("failure_reprot")


def test_call_hook_returns_default_when_algorithm_lacks_a_known_hook(node):
    # MockAlgorithm implements no optional hooks.
    assert node.call_hook("telemetry_extra", default={"absent": True}) == {
        "absent": True
    }


def test_every_hook_name_the_node_calls_is_a_known_hook():
    # Some hooks fire only on rare paths (a nav failure), so check the source
    # rather than wait for a run to reach them.
    from dome_nav import explorer_manager_node

    source = inspect.getsource(explorer_manager_node)
    called = set(re.findall(r'call_hook\(\s*"(\w+)"', source))
    assert called
    assert called <= OPTIONAL_HOOKS


# --- the active goal's route is rechecked on each new map (I38) ---


class RouteAlgorithm(MockAlgorithm):
    def __init__(self, is_reachable):
        super().__init__()
        self.is_reachable = is_reachable
        self.checked_goals = []

    def is_goal_reachable(self, ctx, goal_xy):
        self.checked_goals.append(goal_xy)
        return self.is_reachable

    def frontiers_left(self):
        return 6


def driving_node(node, algorithm):
    node.algorithm = algorithm
    node.robot_xy_in_map = MagicMock(return_value=(0.0, 0.0))
    node.state = "EXPL"
    send_goal_at(node, (3.0, 0.0))
    return node


def test_goal_with_no_route_on_a_new_map_is_dropped_but_not_blacklisted(node):
    driving_node(node, RouteAlgorithm(is_reachable=False))
    handle = node.nav_goal.handle
    node.on_map(make_map())
    node.advance_session()
    handle.cancel_goal_async.assert_called_once()
    assert node.nav_goal.is_active is False
    assert node.blacklist == set()
    assert node.goals_failed == 1
    row = node.telemetry.write_row.call_args.args[0]
    assert (row["event"], row["status"]) == ("goal_result", "unreachable")


def test_route_is_checked_once_per_map_and_not_on_the_goals_own_map(node):
    algorithm = RouteAlgorithm(is_reachable=True)
    driving_node(node, algorithm)
    node.advance_session()
    assert algorithm.checked_goals == []
    node.on_map(make_map())
    node.advance_session()
    node.advance_session()
    assert algorithm.checked_goals == [(3.0, 0.0)]
    assert node.nav_goal.is_active is True


def test_goal_is_kept_when_the_algorithm_has_no_route_check(node):
    driving_node(node, MockAlgorithm())
    node.on_map(make_map())
    node.advance_session()
    assert node.nav_goal.is_active is True


def test_goal_that_ends_during_the_route_check_is_not_failed(node):
    algorithm = RouteAlgorithm(is_reachable=False)
    driving_node(node, algorithm)

    def finish_goal(ctx, goal_xy):
        node.cancel_active_goal()
        return False

    algorithm.is_goal_reachable = finish_goal
    node.on_map(make_map())
    node.advance_session()
    assert node.goals_failed == 0


def test_session_end_carries_the_frontiers_left(node):
    driving_node(node, RouteAlgorithm(is_reachable=True))
    node.stop_exploring("DONE")
    row = node.telemetry.write_row.call_args.args[0]
    assert row["event"] == "session_end"
    assert row["frontiers_left"] == 6
