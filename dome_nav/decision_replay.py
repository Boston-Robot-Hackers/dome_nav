#!/usr/bin/env python3
# decision_replay.py — re-run goal scorers on recorded exploration decisions
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-11-30
# Updated: 2026-12-01
# Open Source Under MIT license
"""Replay decision records (decision_record.py) through alternative scorers.

Each record is rebuilt into the ExplorationContext the live pick was made from,
then run through a scorer that returns a goal. The scorers
(design-pass1-scorer.md, A3 and B1):

- ``live``: the frontier algorithm with the recorded tuning. It must reproduce
  the recorded goal; a mismatch means the record or replay is wrong.
- ``no_clearance``: the same with ``w_clearance`` 0. That also drops the
  clearance floor filter, which is only active with a clearance weight.
- ``no_clearance_bonus``: the live pipeline without the clearance scorer but
  with the floor filter kept, so it never picks a cell too near a wall.
- ``path_distance``: the live algorithm with ``use_path_distance`` on (F30).
  Its summary also counts recorded picks no path reaches (``no_path``).
- ``metre_cost``: stage B2's cost, ``J = L + W_C * max(0, C_REF_M - c) -
  W_G * min(g, G_CAP_M)``, with straight-line distance for ``L`` (no path
  distance until F30). It uses the live filters and is never wired into the
  explorer.

A pick counts as changed when it lands more than SAME_GOAL_M from the recorded
goal. ``dist_change_m`` is how much nearer (negative) or farther the replayed
goal is from the robot.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass, replace

from dome_nav.decision_record import decode_context
from dome_nav.explore_context import ExplorationContext
from dome_nav.frontier_algorithm import FrontierAlgorithm
from dome_nav.frontier_explorer import (
    CellCtx,
    build_registry,
    cell_contexts,
    clearance_field,
    find_frontier_clusters,
    nudge_toward_robot,
    score_cells,
    score_clearance_bonus,
    world_to_cell,
)
from dome_nav.frontier_params import FrontierParams, FrontierTuning, merge_tuning
from dome_nav.path_distance import path_distance_field

XY = tuple[float, float]
GoalScorer = Callable[[ExplorationContext, FrontierParams], XY | None]

SAME_GOAL_M = 0.05

# Stage B2 starting constants (design-pass1-scorer.md): clearance is a
# tie-breaker worth at most ~0.2 m, a big opening at most 1 m of travel.
C_REF_M = 0.4
W_C = 1.0
G_CAP_M = 2.0
W_G = 0.5


@dataclass
class ReplayResult:
    goal_num: int
    recorded_xy: XY
    replayed_xy: XY | None
    is_changed: bool
    dist_change_m: float | None


@dataclass
class ReplaySummary:
    scorer: str
    decisions: int
    changed: int
    mean_dist_change_m: float | None
    no_path: int | None = None  # recorded picks no path reaches; path_distance only


def live_goal(ctx: ExplorationContext, frontier: FrontierParams) -> XY | None:
    return FrontierAlgorithm(frontier).next_goal(ctx).xy


def no_clearance_goal(ctx: ExplorationContext, frontier: FrontierParams) -> XY | None:
    return live_goal(ctx, replace(frontier, w_clearance=0.0))


def no_clearance_bonus_goal(
    ctx: ExplorationContext, frontier: FrontierParams
) -> XY | None:
    tuning = merge_tuning(ctx.params, frontier)
    registry = build_registry(tuning, ctx.map_info, ctx.start_xy)
    scorers = [
        (weight, scorer)
        for weight, scorer in registry.scorers
        if scorer is not score_clearance_bonus
    ]
    cells = cell_contexts(
        find_frontier_clusters(
            ctx.map_data, ctx.map_info, tuning.frontier_buffer_cells
        ),
        ctx.map_data,
        ctx.map_info,
        ctx.robot_xy,
        tuning,
        ctx.blacklist,
        ctx.start_xy,
        registry.cluster_filters,
        clearance_field(ctx.map_data, ctx.map_info),
    )
    target = score_cells(cells, registry.cell_filters, scorers).best_xy()
    if target is None:
        return None
    return nudge_toward_robot(target, ctx.robot_xy, tuning.goal_inset_m)


def path_distance_goal(ctx: ExplorationContext, frontier: FrontierParams) -> XY | None:
    return live_goal(ctx, replace(frontier, use_path_distance=True))


def has_no_path(record: dict) -> bool:
    """True when no drivable path reaches the frontier cell the record picked."""
    ctx = decode_context(record)
    frontier = FrontierParams(**record["algorithm"]["tuning"])
    path_field = path_distance_field(
        ctx.map_data,
        ctx.map_info,
        world_to_cell(ctx.robot_xy, ctx.map_info),
        clearance_field(ctx.map_data, ctx.map_info),
        frontier.robot_radius / ctx.map_info.resolution,
    )
    if path_field is None:
        return True
    row, col = world_to_cell(
        record["algorithm"]["candidates"][0]["cell_xy"], ctx.map_info
    )
    return path_field.length_m(row * ctx.map_info.width + col) is None


def metre_cost(cell: CellCtx, cluster_length_m: float) -> float:
    clearance_m = cell.clearance_cells * cell.map_info.resolution
    return (
        cell.dist_to_robot_m
        + W_C * max(0.0, C_REF_M - clearance_m)
        - W_G * min(cluster_length_m, G_CAP_M)
    )


def metre_cost_cells(
    ctx: ExplorationContext, tuning: FrontierTuning
) -> list[tuple[CellCtx, float]]:
    """Every cell passing the live filters, with its B2 cost."""
    registry = build_registry(tuning, ctx.map_info, ctx.start_xy)
    clearance = clearance_field(ctx.map_data, ctx.map_info)
    clusters = find_frontier_clusters(
        ctx.map_data, ctx.map_info, tuning.frontier_buffer_cells
    )
    costed = []
    for cluster in clusters:
        cluster_length_m = len(cluster) * ctx.map_info.resolution
        cells = cell_contexts(
            [cluster],
            ctx.map_data,
            ctx.map_info,
            ctx.robot_xy,
            tuning,
            ctx.blacklist,
            ctx.start_xy,
            registry.cluster_filters,
            clearance,
        )
        costed += [
            (cell, metre_cost(cell, cluster_length_m))
            for cell in cells
            if all(keep(cell) for keep in registry.cell_filters)
        ]
    return costed


def metre_cost_goal(ctx: ExplorationContext, frontier: FrontierParams) -> XY | None:
    tuning = merge_tuning(ctx.params, frontier)
    costed = metre_cost_cells(ctx, tuning)
    if not costed:
        return None
    best_cell, _ = min(costed, key=lambda pair: pair[1])
    return nudge_toward_robot(best_cell.world_xy, ctx.robot_xy, tuning.goal_inset_m)


SCORERS: dict[str, GoalScorer] = {
    "live": live_goal,
    "no_clearance": no_clearance_goal,
    "no_clearance_bonus": no_clearance_bonus_goal,
    "metre_cost": metre_cost_goal,
    "path_distance": path_distance_goal,
}


def replay_record(record: dict, scorer: GoalScorer) -> ReplayResult:
    ctx = decode_context(record)
    frontier = FrontierParams(**record["algorithm"]["tuning"])
    recorded_xy = tuple(record["goal_xy"])
    replayed_xy = scorer(ctx, frontier)
    if replayed_xy is None:
        return ReplayResult(record["goal_num"], recorded_xy, None, True, None)
    dist_change_m = math.dist(replayed_xy, ctx.robot_xy) - math.dist(
        recorded_xy, ctx.robot_xy
    )
    return ReplayResult(
        goal_num=record["goal_num"],
        recorded_xy=recorded_xy,
        replayed_xy=replayed_xy,
        is_changed=math.dist(replayed_xy, recorded_xy) > SAME_GOAL_M,
        dist_change_m=dist_change_m,
    )


def summarize_replay(name: str, results: list[ReplayResult]) -> ReplaySummary:
    changes = [r.dist_change_m for r in results if r.dist_change_m is not None]
    return ReplaySummary(
        scorer=name,
        decisions=len(results),
        changed=sum(1 for r in results if r.is_changed),
        mean_dist_change_m=sum(changes) / len(changes) if changes else None,
    )


def replay_all(records: list[dict]) -> list[ReplaySummary]:
    """Replay every record that carries frontier tuning through every scorer."""
    replayable = [r for r in records if "tuning" in r["algorithm"]]
    summaries = [
        summarize_replay(name, [replay_record(r, scorer) for r in replayable])
        for name, scorer in SCORERS.items()
    ]
    for summary in summaries:
        if summary.scorer == "path_distance":
            summary.no_path = sum(1 for r in replayable if has_no_path(r))
    return summaries


def format_replay(summaries: list[ReplaySummary]) -> str:
    header = (
        f"{'scorer':>18} {'decisions':>9} {'changed':>7} "
        f"{'mean_dist_change_m':>18} {'no_path':>7}"
    )
    lines = [header]
    for s in summaries:
        mean = (
            f"{s.mean_dist_change_m:+.2f}" if s.mean_dist_change_m is not None else "-"
        )
        no_path = s.no_path if s.no_path is not None else "-"
        lines.append(
            f"{s.scorer:>18} {s.decisions:>9} {s.changed:>7} {mean:>18} {no_path:>7}"
        )
    return "\n".join(lines)
