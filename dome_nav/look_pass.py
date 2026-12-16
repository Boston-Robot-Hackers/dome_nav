#!/usr/bin/env python3
# look_pass.py — choose the next look at a settled frontier edge, once per edge (F47)
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-12-07
# Updated: 2026-12-15
# Open Source Under MIT license
"""The session side of F47: which settled edge to look at next, and when to stop.

An edge is *settled* when no later tick could make it a goal: it is under
min_frontier_size, no path reaches it, or every one of its cells is refused for
a settled reason (frontier_explorer.SETTLED_REFUSALS). Settled edges are where a
run used to end without looking.

LookPass is asked for a look in two places:

- the last pass, once every edge left is settled (max_path_m None);
- on the way, while normal goals remain, for a look point within
  look_on_the_way_m of path (max_path_m set).

Of the qualifying look points the one with the shortest path wins. Choosing it
marks as looked at every edge it sees enough of, so one stop can cover several
edges. Edges are matched across ticks by centroid, since clusters are rebuilt
from each new map. Marking happens when the look is chosen; a look whose goal
then fails is not retried (its point is blacklisted by the node).

look_rules says which edges count. look_pass takes every edge of a few cells, from
up to 3 m; near_frontier_m alone takes only edges as big as a usable frontier, from
that near.

Caps: look_max_count looks, and none started more than look_max_s after the
first. The clock is injected so tests need no real time.
"""

import math
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass

from dome_nav.explore_context import ExploreContext
from dome_nav.frontier_explorer import (
    SETTLED_REFUSALS,
    ScoredCells,
    build_registry,
    cell_contexts,
    cell_to_world,
    clearance_field,
    cluster_outside_radius,
    robot_path_field,
)
from dome_nav.frontier_params import FrontierTuning
from dome_nav.look_points import (
    LookGrid,
    LookPoint,
    LookRules,
    find_look_point,
    sees_edge,
)

SAME_EDGE_M = 0.5  # a re-clustered edge whose centroid moved less is the same edge

XY = tuple[float, float]


@dataclass(frozen=True)
class LookRequest:
    """One tick's inputs: the map, its clusters, and the normal pick's scoring."""

    ctx: ExploreContext
    tuning: FrontierTuning
    clusters: list[list[int]]
    scored: ScoredCells
    max_path_m: float | None  # None: last pass, any distance; else on the way


def centroid(edge: Sequence[int], ctx: ExploreContext) -> XY:
    points = [cell_to_world(cell, ctx.map_info) for cell in edge]
    return (
        sum(x for x, _ in points) / len(points),
        sum(y for _, y in points) / len(points),
    )


class LookPass:
    def __init__(self, clock: Callable[[], float] = time.monotonic):
        self.clock = clock
        self.reset()

    def reset(self):
        """Forget the session's looks; called at each session start."""
        self.looked: list[XY] = []
        self.look_count = 0
        self.first_look_s: float | None = None
        self.latest_path_m: float | None = None  # path length to the last look

    def is_capped(self, tuning: FrontierTuning) -> bool:
        if self.look_count >= tuning.look_max_count:
            return True
        if self.first_look_s is None:
            return False
        return self.clock() - self.first_look_s > tuning.look_max_s

    def next_look(self, request: LookRequest) -> LookPoint | None:
        """The look to take now, or None; marks the edges it covers as looked at."""
        rules = look_rules(request.tuning)
        if rules is None or self.is_capped(request.tuning):
            return None
        grid = look_grid(request)
        if grid is None:
            return None
        edges = [
            edge
            for edge in request.clusters
            if len(edge) >= rules.min_edge_cells
            and not self.was_looked_at(centroid(edge, request.ctx))
            and is_near_enough(edge, request, rules)
            and is_settled_edge(edge, request, grid)
        ]
        best = self.best_look(edges, request, grid, rules)
        if best is None:
            return None
        self.latest_path_m, look = best
        self.mark_covered(look, edges, request.ctx, grid, rules)
        return look

    def was_looked_at(self, edge_xy: XY) -> bool:
        return any(math.dist(edge_xy, seen) < SAME_EDGE_M for seen in self.looked)

    def best_look(
        self,
        edges: list[list[int]],
        request: LookRequest,
        grid: LookGrid,
        rules: LookRules,
    ) -> tuple[float, LookPoint] | None:
        """The qualifying look point with the shortest path, and that path's length."""
        best: tuple[float, LookPoint] | None = None
        for edge in edges:
            look = find_look_point(grid, edge, rules)
            if look is None or is_blacklisted(look.world_xy, request):
                continue
            path_m = grid.path_field.length_m(look.cell_index)
            if request.max_path_m is not None and path_m > request.max_path_m:
                continue
            if best is None or path_m < best[0]:
                best = (path_m, look)
        return best

    def mark_covered(
        self,
        look: LookPoint,
        edges: list[list[int]],
        ctx: ExploreContext,
        grid: LookGrid,
        rules: LookRules,
    ):
        for edge in edges:
            if sees_edge(grid, look.cell_index, edge, rules):
                self.looked.append(centroid(edge, ctx))
        self.look_count += 1
        if self.first_look_s is None:
            self.first_look_s = self.clock()


def look_rules(tuning: FrontierTuning) -> LookRules | None:
    """Which edges get a look and from how far; None when looks are off."""
    if tuning.look_pass:
        return LookRules()
    if tuning.near_frontier_m > 0.0:
        return LookRules(
            min_edge_cells=tuning.min_frontier_size,
            max_look_dist_m=tuning.near_frontier_m,
        )
    return None


def look_grid(request: LookRequest) -> LookGrid | None:
    """The tick's fields, reusing the normal pick's; None when the robot has no path."""
    ctx, tuning, scored = request.ctx, request.tuning, request.scored
    clearance = scored.clearance
    if clearance is None:
        clearance = clearance_field(ctx.map_data, ctx.map_info)
    path_field = scored.path_field
    if path_field is None:
        path_field = robot_path_field(
            ctx.map_data, ctx.map_info, ctx.robot_xy, clearance, tuning.robot_radius
        )
    if path_field is None:
        return None
    floor_m = tuning.robot_radius + tuning.clearance_margin_m
    return LookGrid(ctx.map_data, ctx.map_info, clearance, path_field, floor_m)


def is_near_enough(edge: list[int], request: LookRequest, rules: LookRules) -> bool:
    """On the way, skip edges whose look point can't be within reach; cheap prefilter."""
    if request.max_path_m is None:
        return True
    limit_m = request.max_path_m + rules.max_look_dist_m
    return any(
        math.dist(cell_to_world(cell, request.ctx.map_info), request.ctx.robot_xy)
        <= limit_m
        for cell in edge
    )


def is_blacklisted(look_xy: XY, request: LookRequest) -> bool:
    radius_m = request.tuning.blacklist_radius
    return any(math.dist(look_xy, bad) < radius_m for bad in request.ctx.blacklist)


def is_settled_edge(edge: list[int], request: LookRequest, grid: LookGrid) -> bool:
    """True when no later tick could make any of the edge's cells a goal.

    Too small or no path counts as settled; an edge outside max_explore_radius
    or with a cell refused for an unsettled reason (blacklist, max distance)
    does not. Matches score_cells: a cell is refused by its first failing filter.
    """
    ctx, tuning = request.ctx, request.tuning
    if cluster_outside_radius(
        edge, ctx.map_info, ctx.start_xy, tuning.max_explore_radius
    ):
        return False
    if len(edge) < tuning.min_frontier_size:
        return True
    registry = build_registry(tuning, ctx.map_info, ctx.start_xy)
    cells = cell_contexts(
        [edge],
        ctx.map_data,
        ctx.map_info,
        ctx.robot_xy,
        tuning,
        ctx.blacklist,
        ctx.start_xy,
        [],
        grid.clearance_cells,
        grid.path_field,
    )
    for cell in cells:
        refused_by = next(
            (f.__name__ for f in registry.cell_filters if not f(cell)), None
        )
        if refused_by not in SETTLED_REFUSALS:
            return False
    return True
