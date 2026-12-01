#!/usr/bin/env python3
# explore_report.py — per-goal report of an exploration session from telemetry
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-11-30
# Updated: 2026-12-01
# Open Source Under MIT license
"""Turn an ``explore-*.jsonl`` telemetry file into one row per goal.

Each ``goal_sent`` is paired with its ``goal_result`` by ``goal_num``; a goal
whose session was cut short has no result and status ``"none"``. Speed is the
distance the robot moved between the two rows divided by the elapsed time,
when both positions are known.

Two flags point at wasted travel (design-pass1-scorer.md, A1):

- **revisit:** the goal is within REVISIT_M of an earlier goal two or more
  goals back (the previous goal is excluded: a retry next door is normal).
- **jump:** the goal is over JUMP_M from the previous goal while a candidate
  within NEAR_M was available. Needs the decision record's
  ``nearest_candidate_m``; ``None`` when there is no record for the goal.
"""

import json
import math
from collections import Counter
from dataclasses import dataclass

REVISIT_M = 1.0
JUMP_M = 4.0
NEAR_M = 2.0

XY = tuple[float, float]


@dataclass
class GoalRow:
    goal_num: int
    goal_xy: XY
    dist_m: float
    status: str
    elapsed_s: float | None
    start_robot_xy: XY | None
    end_robot_xy: XY | None
    path_m: float | None = None  # only on goals picked by path length (F30)
    speed_mps: float | None = None
    is_revisit: bool = False
    is_jump: bool | None = None


@dataclass
class SessionSummary:
    duration_s: float | None
    outcome: str | None
    status_counts: Counter
    jumps: int
    revisits: int


def as_xy(value: list | None) -> XY | None:
    return (value[0], value[1]) if value is not None else None


def read_rows(path: str) -> list[dict]:
    with open(path) as telemetry_file:
        return [json.loads(line) for line in telemetry_file if line.strip()]


def goal_rows(rows: list[dict]) -> list[GoalRow]:
    """Pair goal_sent with goal_result rows, in the order the goals were sent."""
    results = {r["goal_num"]: r for r in rows if r["event"] == "goal_result"}
    goals = []
    for sent in (r for r in rows if r["event"] == "goal_sent"):
        result = results.get(sent["goal_num"], {})
        goals.append(
            GoalRow(
                goal_num=sent["goal_num"],
                goal_xy=as_xy(sent["goal_xy"]),
                dist_m=sent["dist_m"],
                status=result.get("status", "none"),
                elapsed_s=result.get("elapsed_s"),
                start_robot_xy=as_xy(sent["robot_xy"]),
                end_robot_xy=as_xy(result.get("robot_xy")),
                path_m=sent.get("path_m"),
            )
        )
    return goals


def add_speeds(goals: list[GoalRow]):
    for goal in goals:
        has_positions = None not in (goal.start_robot_xy, goal.end_robot_xy)
        if has_positions and goal.elapsed_s:
            moved_m = math.dist(goal.start_robot_xy, goal.end_robot_xy)
            goal.speed_mps = moved_m / goal.elapsed_s


def add_flags(goals: list[GoalRow], nearest_candidate_m: dict[int, float]):
    """Set revisit and jump flags; nearest_candidate_m is keyed by goal_num."""
    for i, goal in enumerate(goals):
        goal.is_revisit = any(
            math.dist(goal.goal_xy, earlier.goal_xy) < REVISIT_M
            for earlier in goals[: max(0, i - 1)]
        )
        nearest_m = nearest_candidate_m.get(goal.goal_num)
        if nearest_m is None or i == 0:
            continue
        is_far = math.dist(goal.goal_xy, goals[i - 1].goal_xy) > JUMP_M
        goal.is_jump = is_far and nearest_m <= NEAR_M


def summarize(rows: list[dict], goals: list[GoalRow]) -> SessionSummary:
    start = next((r for r in rows if r["event"] == "session_start"), None)
    end = next((r for r in rows if r["event"] == "session_end"), None)
    has_both = start is not None and end is not None
    return SessionSummary(
        duration_s=end["ts"] - start["ts"] if has_both else None,
        outcome=end["outcome"] if end is not None else None,
        status_counts=Counter(goal.status for goal in goals),
        jumps=sum(1 for goal in goals if goal.is_jump),
        revisits=sum(1 for goal in goals if goal.is_revisit),
    )


def nearest_candidates(decision_records: list[dict]) -> dict[int, float]:
    """goal_num -> nearest surviving candidate distance, from decision records."""
    return {
        record["goal_num"]: record["algorithm"]["nearest_candidate_m"]
        for record in decision_records
        if "nearest_candidate_m" in record["algorithm"]
    }


def build_report(
    rows: list[dict], decision_records: list[dict]
) -> tuple[list[GoalRow], SessionSummary]:
    goals = goal_rows(rows)
    add_speeds(goals)
    add_flags(goals, nearest_candidates(decision_records))
    return goals, summarize(rows, goals)


def format_value(value, digits: int = 2) -> str:
    if value is None:
        return "-"
    if isinstance(value, bool):
        return "yes" if value else ""
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return str(value)


def format_report(goals: list[GoalRow], summary: SessionSummary) -> str:
    header = (
        f"{'goal':>4} {'dist_m':>6} {'path_m':>6} {'status':>8} {'elapsed':>7} "
        f"{'speed':>5} {'revisit':>7} {'jump':>4}"
    )
    lines = [header]
    for goal in goals:
        lines.append(
            f"{goal.goal_num:>4} {goal.dist_m:>6.2f} "
            f"{format_value(goal.path_m):>6} {goal.status:>8} "
            f"{format_value(goal.elapsed_s, 1):>7} "
            f"{format_value(goal.speed_mps):>5} "
            f"{format_value(goal.is_revisit):>7} {format_value(goal.is_jump):>4}"
        )
    counts = ", ".join(f"{n} {s}" for s, n in sorted(summary.status_counts.items()))
    lines += [
        "",
        (
            f"duration: {format_value(summary.duration_s, 0)} s   "
            f"outcome: {format_value(summary.outcome)}"
        ),
        f"goals: {len(goals)} ({counts})",
        f"revisits: {summary.revisits}   jumps: {summary.jumps}",
    ]
    return "\n".join(lines)
