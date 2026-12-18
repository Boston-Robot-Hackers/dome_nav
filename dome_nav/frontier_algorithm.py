#!/usr/bin/env python3
# frontier_algorithm.py — default frontier exploration algorithm
# Author: Pito Salas and Claude Code
# Version: 11
# Created: 2026-11-26
# Updated: 2026-12-18
# Open Source Under MIT license
"""The default algorithm: frontier_explorer's pick, then F47's looks.

next_goal runs the normal pick first, every tick. A look goal (look_pass.py)
replaces it in two cases: the pick is empty and every refusal is settled (the
last pass), or look_on_the_way_m is set and a look point is that near by path.
Only when neither gives a goal does the tick report blocked or done, so a
session cannot end EXPLORED_DONE while a look is still owed.
"""

import math
from dataclasses import asdict
from typing import TYPE_CHECKING

from dome_nav.explore_context import (
    ExploreContext,
    GoalDecision,
    MarkerSpec,
    RenderContext,
)
from dome_nav.explore_diagnostics import (
    format_cluster_summary,
    format_frontier_exhaustion,
)
from dome_nav.frontier_explorer import (
    ScoredCells,
    cell_to_world,
    clearance_field,
    find_frontier_clusters,
    frontier_diag,
    path_novelty_score,
    robot_path_field,
    score_frontiers,
    world_to_cell,
)
from dome_nav.frontier_params import (
    FrontierParams,
    merge_tuning,
)
from dome_nav.look_pass import LookPass, LookRequest
from dome_nav.look_points import LookPoint

if TYPE_CHECKING:
    from dome_nav.frontier_params import FrontierTuning

# A goal counts as reachable while a path reaches this near it. On one recorded map a
# goal the robot then reached was 5 cm off the drivable floor; one behind a shut
# door was 50 cm off.
GOAL_REACH_M = 0.3


class FrontierAlgorithm:
    """Default algorithm: wraps frontier_explorer's pure functions behind the
    ExploreAlgorithm protocol.

    Owns its own FrontierParams and its latest_clusters/latest_diag state (for the
    viz/diag hooks); neither is protocol surface. next_goal merges shared ctx.params
    with the frontier tuning.
    """

    tuning_cls = FrontierParams

    def __init__(self, frontier_params: FrontierParams | None = None):
        self.latest_clusters: list[list[int]] = []
        self.latest_diag: dict | None = None
        self.latest_novelty: int | None = None
        self.latest_scored: ScoredCells | None = None
        self.latest_path_m: float | None = None
        self.latest_look: LookPoint | None = None  # set when the last goal is a look
        self.look_pass = LookPass()
        self.frontier_params = frontier_params or FrontierParams()

    def apply_params(self, params: FrontierParams):
        self.frontier_params = params

    def start_session(self):
        self.look_pass.reset()
        self.latest_scored = None

    def next_goal(self, ctx: ExploreContext) -> GoalDecision:
        tuning = merge_tuning(ctx.params, self.frontier_params)
        clusters = find_frontier_clusters(
            ctx.map_data, ctx.map_info, tuning.frontier_buffer_cells
        )
        self.latest_clusters = clusters
        target = self.select_target(clusters, ctx, tuning)
        self.latest_look = self.select_look(clusters, ctx, tuning, target is None)
        if self.latest_look is not None:
            self.latest_diag = None
            self.latest_path_m = self.look_pass.latest_path_m
            return GoalDecision.new_goal(self.latest_look.world_xy)
        if target is None:
            self.latest_diag = frontier_diag(
                clusters,
                ctx.map_info,
                ctx.robot_xy,
                tuning.min_frontier_size,
                tuning.min_frontier_dist,
                tuning.max_frontier_dist,
                self.latest_scored.path_field,
            )
            self.latest_diag["dropped"] = self.latest_scored.dropped
            # No clusters -> done; clusters but all filtered -> blocked, not done.
            if not clusters:
                return GoalDecision.done()
            return GoalDecision.blocked(self.latest_scored.is_settled())
        self.latest_diag = None
        return GoalDecision.new_goal(self.inset_goal(ctx))

    def select_look(
        self,
        clusters: list[list[int]],
        ctx: ExploreContext,
        tuning: "FrontierTuning",
        is_pick_empty: bool,
    ) -> LookPoint | None:
        """The look to take in place of the normal pick, or None.

        With no normal goal, a look needs every refusal settled and may be any
        distance away. With one, it must be within look_on_the_way_m by path.
        """
        if is_pick_empty and not self.latest_scored.is_settled():
            return None
        if not is_pick_empty and tuning.look_on_the_way_m <= 0.0:
            return None
        max_path_m = None if is_pick_empty else tuning.look_on_the_way_m
        return self.look_pass.next_look(
            LookRequest(ctx, tuning, clusters, self.latest_scored, max_path_m)
        )

    def inset_goal(self, ctx: ExploreContext) -> tuple[float, float]:
        """The picked cell's goal (inset_goal_xy); stash its path length if any."""
        scored = self.latest_scored
        goal_xy = scored.survivors[scored.best_index()].goal_world_xy
        if scored.path_field is None:
            self.latest_path_m = None
            return goal_xy
        goal_row, goal_col = world_to_cell(goal_xy, ctx.map_info)
        goal_cell = goal_row * ctx.map_info.width + goal_col
        self.latest_path_m = scored.path_field.length_m(goal_cell)
        return goal_xy

    def goal_path_m(self) -> float | None:
        """Path length to the last goal returned; None when it had none."""
        return self.latest_path_m

    def is_goal_reachable(
        self, ctx: ExploreContext, goal_xy: tuple[float, float]
    ) -> bool:
        """False when no path on ctx's map ends within GOAL_REACH_M of goal_xy.

        True when path length is off, since the pick then ignores paths too and
        would choose the same goal again, and when the robot has no start cell.
        """
        if not self.frontier_params.use_path_distance:
            return True
        info = ctx.map_info
        path_field = robot_path_field(
            ctx.map_data,
            info,
            ctx.robot_xy,
            clearance_field(ctx.map_data, info),
            self.frontier_params.robot_radius,
        )
        if path_field is None:
            return True
        return path_field.is_near_reached(world_to_cell(goal_xy, info), GOAL_REACH_M)

    def frontiers_left(self) -> int | None:
        """Usable frontiers inside the radius at the last pick; None before one."""
        if self.latest_scored is None:
            return None
        return self.latest_scored.usable_cluster_count

    def select_target(
        self,
        clusters: list[list[int]],
        ctx: ExploreContext,
        tuning: "FrontierTuning",
    ) -> tuple[float, float] | None:
        """One F31 pipeline pick; stash the winner's raw novelty for telemetry.

        The registry adds the novelty scorer when use_novelty_scoring is on;
        latest_novelty holds the winner's unknown-cell count (None otherwise).
        """
        self.latest_scored = score_frontiers(
            clusters,
            ctx.map_info,
            ctx.robot_xy,
            tuning,
            blacklist=ctx.blacklist,
            start_xy=ctx.start_xy,
            data=ctx.map_data,
        )
        target = self.latest_scored.best_xy()
        if tuning.use_novelty_scoring and target is not None:
            self.latest_novelty = path_novelty_score(
                ctx.robot_xy, target, ctx.map_data, ctx.map_info
            )
        else:
            self.latest_novelty = None
        return target

    def marker_spec(self, rc: RenderContext) -> MarkerSpec:
        frontier_points = []
        if rc.is_exploring and rc.map_info is not None:
            frontier_points = [
                cell_to_world(idx, rc.map_info)
                for cluster in self.usable_clusters()
                for idx in cluster
            ]
        return MarkerSpec(
            is_exploring=rc.is_exploring,
            frontier_points=frontier_points,
            blacklist_points=list(rc.blacklist),
            goal_xy=rc.goal_xy,
        )

    def usable_clusters(self) -> list[list[int]]:
        """Latest clusters big enough to be candidates (size filter only)."""
        min_size = self.frontier_params.min_frontier_size
        return [c for c in self.latest_clusters if len(c) >= min_size]

    def frontier_count(self, rc: RenderContext) -> int:
        return len(self.usable_clusters())

    def exhaustion_report(self, rc: RenderContext) -> str:
        tuning = merge_tuning(rc.params, self.frontier_params)
        return format_frontier_exhaustion(
            self.latest_clusters,
            rc.map_info,
            rc.robot_xy,
            tuning,
            rc.blacklist,
            rc.patience,
        )

    def failure_report(self, rc: RenderContext) -> str:
        return format_cluster_summary(self.latest_clusters, rc.map_info)

    def telemetry_extra(self) -> dict:
        diag = self.latest_diag or {}
        extra = {"raw_clusters": len(self.latest_clusters), **diag}
        if self.latest_novelty is not None:
            extra["novelty_score"] = self.latest_novelty
        return extra

    def decision_record(self) -> dict:
        """Why the last goal was picked: tuning, and the best spaced-out cells.

        A look goal records the look alone; with no tuning the replay skips it.
        """
        if self.latest_look is not None:
            return {"look": look_row(self.latest_look, self.latest_path_m)}
        scored = self.latest_scored
        record = {
            "tuning": asdict(self.frontier_params),
            "candidates": top_candidates(scored, CANDIDATE_COUNT, CANDIDATE_SPACING_M),
            "nearest_candidate_m": round(
                min(cell.dist_to_robot_m for cell in scored.survivors), 3
            ),
            "dropped": scored.dropped,
        }
        if self.latest_path_m is not None:
            record["path_m"] = round(self.latest_path_m, 3)
        return record

    def session_params(self) -> dict:
        # Frontier tuning logged at session start, merged blindly by the node.
        fp = self.frontier_params
        return {
            "min_frontier_dist": fp.min_frontier_dist,
            "max_frontier_dist": fp.max_frontier_dist,
            "goal_inset": fp.goal_inset_m,
            "min_goal_dist_m": fp.min_goal_dist_m,
            "robot_radius": fp.robot_radius,
            "clearance_margin_m": fp.clearance_margin_m,
            "min_frontier_size": fp.min_frontier_size,
            "use_novelty_scoring": fp.use_novelty_scoring,
            "use_path_distance": fp.use_path_distance,
            "preferred_goal_distance": fp.preferred_goal_distance,
            "look_pass": fp.look_pass,
            "near_frontier_m": fp.near_frontier_m,
            "look_max_count": fp.look_max_count,
            "look_max_s": fp.look_max_s,
            "look_on_the_way_m": fp.look_on_the_way_m,
        }


# Decision-record candidates: how many, and how far apart, so the list shows
# distinct frontiers and not five neighbouring cells of the winner.
CANDIDATE_COUNT = 5
CANDIDATE_SPACING_M = 0.5


def top_candidates(scored: ScoredCells, count: int, spacing_m: float) -> list[dict]:
    """Lowest-cost surviving cells, each at least spacing_m from those before it.

    The first entry is always the pick. Positions are pre-nudge frontier cells.
    """
    order = sorted(range(len(scored.totals)), key=scored.totals.__getitem__)
    chosen: list[int] = []
    for index in order:
        if len(chosen) == count:
            break
        x, y = scored.survivors[index].world_xy
        is_spaced = all(
            math.hypot(x - other_x, y - other_y) >= spacing_m
            for other_x, other_y in (scored.survivors[i].world_xy for i in chosen)
        )
        if is_spaced:
            chosen.append(index)
    return [candidate_row(scored, index) for index in chosen]


def look_row(look: LookPoint, path_m: float | None) -> dict:
    return {
        "xy": [round(v, 3) for v in look.world_xy],
        "path_m": round(path_m, 3),
        "dist_to_edge_m": round(look.dist_to_edge_m, 3),
        "seen_cells": look.seen_cells,
    }


def candidate_row(scored: ScoredCells, index: int) -> dict:
    """One candidate for the decision record; path_m only on path-length picks."""
    cell = scored.survivors[index]
    row = {
        "cell_xy": [round(v, 3) for v in cell.world_xy],
        "dist_m": round(math.dist(cell.world_xy, cell.robot_world_xy), 3),
        "clearance_m": round(cell.clearance_cells * cell.map_info.resolution, 3),
        "opening_m": round(cell.cluster_length_m, 3),
        "cost": round(scored.totals[index], 4),
        "components": scored.components(index),
    }
    if scored.path_field is not None:
        row["path_m"] = round(cell.dist_to_robot_m, 3)
    return row
