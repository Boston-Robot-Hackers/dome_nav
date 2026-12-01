#!/usr/bin/env python3
# test_explore_report.py — per-goal report from exploration telemetry (F41)
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-11-30
# Updated: 2026-12-01
# Open Source Under MIT license

from pathlib import Path

import pytest

from dome_nav.explore_report import build_report, format_report, read_rows

FIXTURE = Path(__file__).parent / "fixtures" / "explore-2026-11-24-f38demo.jsonl"


def sent(num, goal_xy, robot_xy=(0.0, 0.0), dist_m=1.0):
    return {
        "event": "goal_sent",
        "goal_num": num,
        "goal_xy": list(goal_xy),
        "dist_m": dist_m,
        "robot_xy": list(robot_xy) if robot_xy is not None else None,
    }


def result(num, status="reached", elapsed_s=10.0, robot_xy=(1.0, 0.0)):
    return {
        "event": "goal_result",
        "goal_num": num,
        "status": status,
        "elapsed_s": elapsed_s,
        "robot_xy": list(robot_xy) if robot_xy is not None else None,
    }


def record(num, nearest_m):
    return {"goal_num": num, "algorithm": {"nearest_candidate_m": nearest_m}}


def test_11_24_run_counts():
    goals, summary = build_report(read_rows(str(FIXTURE)), [])
    assert len(goals) == 17
    assert summary.status_counts == {
        "reached": 4,
        "timeout": 8,
        "aborted": 2,
        "stuck": 3,
    }
    assert summary.outcome == "NO_TARGETS_BLOCKED"
    assert summary.jumps == 0
    reached_speeds = [g.speed_mps for g in goals if g.status == "reached"]
    assert reached_speeds == pytest.approx([0.10, 0.05, 0.09, 0.15], abs=0.01)


def test_11_24_timeouts_have_no_speed_and_no_jump_flag():
    goals, _ = build_report(read_rows(str(FIXTURE)), [])
    timeouts = [g for g in goals if g.status == "timeout"]
    assert all(g.speed_mps is None for g in timeouts)
    assert all(g.is_jump is None for g in goals)


def test_speed_is_distance_moved_over_elapsed():
    rows = [sent(1, (3.0, 0.0)), result(1, elapsed_s=10.0, robot_xy=(2.0, 0.0))]
    goals, _ = build_report(rows, [])
    assert goals[0].speed_mps == pytest.approx(0.2)


def test_goal_without_result_has_status_none():
    goals, summary = build_report([sent(1, (1.0, 0.0))], [])
    assert goals[0].status == "none"
    assert goals[0].speed_mps is None
    assert summary.duration_s is None


def test_revisit_needs_two_goals_back():
    rows = [
        sent(1, (0.0, 0.0)),
        sent(2, (0.5, 0.0)),  # next to goal 1, but goal 1 is the previous goal
        sent(3, (5.0, 0.0)),
        sent(4, (0.3, 0.0)),  # within 1 m of goals 1 and 2, two or more back
    ]
    goals, summary = build_report(rows, [])
    assert [g.is_revisit for g in goals] == [False, False, False, True]
    assert summary.revisits == 1


def test_jump_needs_far_goal_and_near_candidate():
    rows = [sent(1, (0.0, 0.0)), sent(2, (5.0, 0.0)), sent(3, (10.0, 0.0))]
    decisions = [record(1, 1.0), record(2, 1.5), record(3, 3.0)]
    goals, summary = build_report(rows, decisions)
    assert goals[0].is_jump is None  # no previous goal
    assert goals[1].is_jump is True  # 5 m away, candidate at 1.5 m
    assert goals[2].is_jump is False  # 5 m away, nearest candidate 3 m
    assert summary.jumps == 1


def test_null_positions_are_tolerated():
    rows = [sent(1, (1.0, 0.0), robot_xy=None), result(1, robot_xy=None)]
    goals, _ = build_report(rows, [])
    assert goals[0].speed_mps is None


def test_path_length_is_read_when_the_row_has_it():
    with_path = {**sent(1, (1.0, 0.0)), "path_m": 3.2}
    goals, _ = build_report([with_path, sent(2, (2.0, 0.0))], [])
    assert goals[0].path_m == 3.2
    assert goals[1].path_m is None
    assert len(format_report(goals, build_report([with_path], [])[1]).splitlines()) > 2


def test_format_report_has_a_row_per_goal():
    goals, summary = build_report(read_rows(str(FIXTURE)), [])
    assert len(format_report(goals, summary).splitlines()) == 1 + 17 + 4
