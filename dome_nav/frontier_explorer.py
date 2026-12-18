#!/usr/bin/env python3
# frontier_explorer.py — pure Python frontier detection from OccupancyGrid data
# Author: Pito Salas and Claude Code
# Version: 12
# Created: 2026-11-23
# Updated: 2026-12-18
# Open Source Under MIT license

import math
from collections import Counter
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from dome_nav.explore_context import MapInfo
from dome_nav.path_distance import (
    OCCUPIED_THRESHOLD,
    PathField,
    path_distance_field,
)

if TYPE_CHECKING:
    from dome_nav.frontier_params import FrontierTuning

# A wall's surface is half a cell nearer than the centre of its cell.
WALL_FACE_CELLS = 0.5


def find_frontier_clusters(
    data: Sequence[int], info: MapInfo, buffer_cells: int = 2
) -> list[list[int]]:
    """Cluster frontier cells, `buffer_cells` known-cell rings inside the unknown
    boundary. Returns flat cell indices per cluster (see process/01-literate/06 for the
    buffer-ring rationale and the worldToMap-seam reason the default is 2)."""
    width, height = info.width, info.height

    def neighbors4(idx: int):
        r, c = divmod(idx, width)
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < height and 0 <= nc < width:
                yield nr * width + nc

    def neighbors8(idx: int):
        r, c = divmod(idx, width)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                nr, nc = r + dr, c + dc
                if 0 <= nr < height and 0 <= nc < width:
                    yield nr * width + nc

    # Boundary ring (depth 0): free cells directly adjacent to unknown.
    boundary: set[int] = set()
    for idx in range(width * height):
        if data[idx] != 0:
            continue
        for nb in neighbors4(idx):
            if data[nb] == -1:
                boundary.add(idx)
                break

    # Walk buffer_cells free-cell rings inward; last ring reached is the frontier.
    claimed: set[int] = set(boundary)
    ring: set[int] = boundary
    is_frontier: set[int] = boundary
    for _ in range(buffer_cells):
        next_ring: set[int] = set()
        for idx in ring:
            for nb in neighbors4(idx):
                if data[nb] == 0 and nb not in claimed:
                    next_ring.add(nb)
        claimed |= next_ring
        ring = next_ring
        is_frontier = next_ring

    visited: set[int] = set()
    clusters: list[list[int]] = []
    for seed in is_frontier:
        if seed in visited:
            continue
        cluster: list[int] = []
        stack = [seed]
        while stack:
            cell = stack.pop()
            if cell in visited or cell not in is_frontier:
                continue
            visited.add(cell)
            cluster.append(cell)
            for nb in neighbors8(cell):
                if nb not in visited and nb in is_frontier:
                    stack.append(nb)
        clusters.append(cluster)
    return clusters


def cell_to_world(idx: int, info: MapInfo) -> tuple[float, float]:
    r, c = divmod(idx, info.width)
    x = info.origin_x + (c + 0.5) * info.resolution
    y = info.origin_y + (r + 0.5) * info.resolution
    return (x, y)


def world_to_cell(xy: tuple[float, float], info: MapInfo) -> tuple[int, int]:
    """Inverse of cell_to_world: world meters -> (row, col) grid indices."""
    # math.floor, not int(): int() truncates toward zero, so a point just left
    # of the origin would land in cell 0 (in-bounds) instead of -1.
    col = math.floor((xy[0] - info.origin_x) / info.resolution)
    row = math.floor((xy[1] - info.origin_y) / info.resolution)
    return (row, col)


def bresenham_cells(r0: int, c0: int, r1: int, c1: int):
    """Yield integer (row, col) cells on the raster line (r0,c0)->(r1,c1), inclusive."""
    dc = abs(c1 - c0)
    dr = -abs(r1 - r0)
    sc = 1 if c0 < c1 else -1
    sr = 1 if r0 < r1 else -1
    err = dc + dr
    while True:
        yield (r0, c0)
        if r0 == r1 and c0 == c1:
            return
        e2 = 2 * err
        if e2 >= dr:
            err += dr
            c0 += sc
        if e2 <= dc:
            err += dc
            r0 += sr


def path_novelty_score(
    start_xy: tuple[float, float],
    end_xy: tuple[float, float],
    data: Sequence[int],
    info: MapInfo,
) -> int:
    """Count unknown cells on the straight line start_xy -> end_xy.

    More unknown cells crossed = more new territory revealed by travelling there.
    Out-of-bounds cells are skipped, not counted. Pure integer-cell arithmetic.
    """
    r0, c0 = world_to_cell(start_xy, info)
    r1, c1 = world_to_cell(end_xy, info)
    score = 0
    for row, col in bresenham_cells(r0, c0, r1, c1):
        is_in_grid = 0 <= row < info.height and 0 <= col < info.width
        if is_in_grid and data[row * info.width + col] == -1:
            score += 1
    return score


def squared_distance_1d(squared: list[float]) -> list[float]:
    """Lower envelope of the parabolas (i - k)**2 + squared[k], sampled at each i.

    One pass of the Felzenszwalb-Huttenlocher exact distance transform: applied to
    every row and then to every column of a 0-at-walls grid, it yields the squared
    straight-line distance to the nearest wall cell.
    """
    count = len(squared)
    sites = [0] * count
    starts = [0.0] * (count + 1)
    starts[0], starts[1] = -math.inf, math.inf
    last = 0
    for i in range(1, count):
        while True:
            site = sites[last]
            crossing = ((squared[i] + i * i) - (squared[site] + site * site)) / (
                2 * (i - site)
            )
            if crossing > starts[last]:
                break
            last -= 1
        last += 1
        sites[last] = i
        starts[last], starts[last + 1] = crossing, math.inf
    result = [0.0] * count
    last = 0
    for i in range(count):
        while starts[last + 1] < i:
            last += 1
        site = sites[last]
        result[i] = (i - site) ** 2 + squared[site]
    return result


def clearance_field(data: Sequence[int], info: MapInfo) -> list[float]:
    """Cells from each cell's centre to the face of the nearest occupied cell.

    Exact straight-line distance to the nearest wall cell's centre (data >=
    OCCUPIED_THRESHOLD), less WALL_FACE_CELLS because the wall's surface is half a
    cell nearer than its centre. Occupied cells are 0.0. Every cell is inf when
    the map has no occupied cell; callers treat inf as "maximally open". Returns
    one distance per flat cell index.
    """
    width, height = info.width, info.height
    unreached = float((width + height) ** 2)
    squared = [0.0 if value >= OCCUPIED_THRESHOLD else unreached for value in data]
    if 0.0 not in squared:
        return [float("inf")] * (width * height)
    for row in range(height):
        squared[row * width : (row + 1) * width] = squared_distance_1d(
            squared[row * width : (row + 1) * width]
        )
    for col in range(width):
        squared[col::width] = squared_distance_1d(squared[col::width])
    return [max(math.sqrt(value) - WALL_FACE_CELLS, 0.0) for value in squared]


# --- F31 goal-scoring pipeline (design rationale: process/01-literate/06) ---


@dataclass
class CellCtx:
    """One candidate cell's inputs for filters/scorers; shared fields are per-tick."""

    world_xy: tuple[float, float]  # goal point in world meters
    cell_index: int  # flat offset into map_data
    dist_to_robot_m: float  # path length with use_path_distance, else straight
    cluster_length_m: float  # the cell's frontier cluster: cell count x resolution
    clearance_cells: float  # to nearest occupied cell; inf when clearance is off
    goal_world_xy: tuple[float, float]  # where the robot is sent: world_xy inset
    goal_clearance_cells: float  # clearance_cells measured at goal_world_xy
    map_data: Sequence[int]  # OccupancyGrid: -1 unknown, 0 free, >=lethal occupied
    map_info: MapInfo
    robot_world_xy: tuple[float, float]
    start_world_xy: tuple[float, float] | None
    tuning: "FrontierTuning"
    blacklist: set[tuple[float, float]]  # excluded goal points (post-nudge world xy)


Filter = Callable[[CellCtx], bool]  # True = keep
Scorer = Callable[[CellCtx], float]  # raw cost, lower = better
WeightedScorer = tuple[float, Scorer]  # weight 0.0 disables in place


@dataclass
class Registry:
    """Filters and scorers driving selection; populated per tick by build_registry."""

    cluster_filters: list[Callable[[list[int]], bool]] = field(default_factory=list)
    cell_filters: list[Filter] = field(default_factory=list)
    scorers: list[WeightedScorer] = field(default_factory=list)
    is_metres: bool = False  # scorers return metres, summed as they are (F57)


def minmax_normalize(values: list[float]) -> list[float]:
    """Scale values to [0, 1]; all-equal input returns zeros.

    All-equal (incl. a single survivor, or an all-inf clearance column when the map
    has no walls) means the scorer does not discriminate, so it must not sway the
    weighted sum -> zeros. Compares lo == hi rather than the span so inf stays
    finite-safe.
    """
    lo, hi = min(values), max(values)
    if lo == hi:
        return [0.0] * len(values)
    return [(v - lo) / (hi - lo) for v in values]


NO_PATH = "no_path"  # counted in dropped: cells no path reaches
# Refusals that stand for the rest of the session.
SETTLED_REFUSALS = frozenset(
    {
        "keep_beyond_min_dist",
        "keep_goal_outside_tolerance",
        "keep_clearance_floor",
        NO_PATH,
    }
)


@dataclass
class ScoredCells:
    """Every surviving cell with its cost, kept so a pick can be explained.

    columns holds one (scorer name, weight, raw costs, normalised costs) entry
    per scorer; totals[i] is the weighted sum for survivors[i]. Under the metre
    cost (F57) nothing is normalised: the normalised costs are the raw ones, in
    metres, and so is the total.
    """

    survivors: list[CellCtx]
    columns: list[tuple[str, float, list[float], list[float]]]
    totals: list[float]
    path_field: PathField | None = None  # set when distances are path lengths
    dropped: dict[str, int] = field(default_factory=dict)  # filter name -> cells
    clearance: Sequence[float] | None = None  # the tick's clearance field, if built
    usable_cluster_count: int = 0  # clusters the size and radius filters kept

    def is_settled(self) -> bool:
        """True when no cell survived and no later tick could free one.

        Every refusal must be a settled one: the robot is already at the cell,
        its goal is under the clearance floor, or no path reaches it. A
        blacklisted or too-distant cell is not settled.
        """
        return not self.survivors and set(self.dropped) <= SETTLED_REFUSALS

    def best_index(self) -> int | None:
        """Index of the lowest-cost survivor (first on ties), None when empty."""
        if not self.survivors:
            return None
        return min(range(len(self.totals)), key=self.totals.__getitem__)

    def best_xy(self) -> tuple[float, float] | None:
        best = self.best_index()
        return self.survivors[best].world_xy if best is not None else None

    def components(self, index: int) -> dict[str, dict[str, float]]:
        """One survivor's raw, normalised and weighted cost per scorer."""
        return {
            name: {
                "raw": raw[index],
                "normalised": normalised[index],
                "weighted": weight * normalised[index],
            }
            for name, weight, raw, normalised in self.columns
        }


def score_cells(
    cells: list[CellCtx],
    cell_filters: list[Filter],
    scorers: list[WeightedScorer],
    is_metres: bool = False,
) -> ScoredCells:
    """Filter cells, then cost each survivor as a weighted sum of scorers.

    Applies every cell filter (keep on all True), then for each scorer normalizes
    its raw costs across the survivors and sums the weighted normalized columns.
    Normalization is per-scorer across survivors (cross-cell) so it lives here,
    not in the scorers. With is_metres the scorers already share a unit, and the
    raw costs are summed as they are. A dropped cell is counted under the first
    filter that refused it.
    """
    survivors = []
    dropped: Counter[str] = Counter()
    for cell in cells:
        refused_by = next((f.__name__ for f in cell_filters if not f(cell)), None)
        if refused_by is None:
            survivors.append(cell)
        else:
            dropped[refused_by] += 1
    columns = []
    for weight, scorer in scorers if survivors else []:
        raw = [scorer(c) for c in survivors]
        scaled = raw if is_metres else minmax_normalize(raw)
        columns.append((scorer.__name__, weight, raw, scaled))
    totals = [
        sum(weight * normalised[i] for _, weight, _, normalised in columns)
        for i in range(len(survivors))
    ]
    return ScoredCells(survivors, columns, totals, dropped=dict(dropped))


def select_cell(
    cells: list[CellCtx],
    cell_filters: list[Filter],
    scorers: list[WeightedScorer],
) -> tuple[float, float] | None:
    """Return the world_xy of the min weighted-cost cell that passes all filters."""
    return score_cells(cells, cell_filters, scorers).best_xy()


def keep_off_blacklist(ctx: CellCtx) -> bool:
    """Keep cells whose goal is clear of every failed goal."""
    # The blacklist holds sent goals, so compare the goal, not the raw cell.
    radius_sq = ctx.tuning.blacklist_radius**2
    goal_x, goal_y = ctx.goal_world_xy
    return not any(
        (goal_x - bx) ** 2 + (goal_y - by) ** 2 < radius_sq for bx, by in ctx.blacklist
    )


def keep_beyond_min_dist(ctx: CellCtx) -> bool:
    return ctx.dist_to_robot_m >= ctx.tuning.min_frontier_dist


def keep_within_max_dist(ctx: CellCtx) -> bool:
    max_dist_m = ctx.tuning.max_frontier_dist
    return max_dist_m <= 0.0 or ctx.dist_to_robot_m <= max_dist_m


def keep_goal_outside_tolerance(ctx: CellCtx) -> bool:
    """Keep cells whose goal is at least min_goal_dist_m from the robot."""
    # Nav2 reports a goal inside its xy tolerance as reached without moving.
    goal_dist_m = math.dist(ctx.goal_world_xy, ctx.robot_world_xy)
    return goal_dist_m >= ctx.tuning.min_goal_dist_m


def score_distance_to_preferred(ctx: CellCtx) -> float:
    """Cost = distance of the post-nudge goal from preferred_goal_distance."""
    # The nudge pulls the goal goal_inset_m closer, so score d - inset, not raw d.
    reach = ctx.dist_to_robot_m - ctx.tuning.goal_inset_m
    return abs(reach - ctx.tuning.preferred_goal_distance)


def score_novelty(ctx: CellCtx) -> float:
    """Cost rewarding paths that cross more unknown cells (more new territory)."""
    # Negate the unknown-cell count so higher novelty = lower cost.
    return -float(
        path_novelty_score(ctx.robot_world_xy, ctx.world_xy, ctx.map_data, ctx.map_info)
    )


def score_clearance_bonus(ctx: CellCtx) -> float:
    """Cost rewarding open cells (more clearance = lower cost)."""
    # Negate clearance so more-open = lower cost. inf (no walls) normalizes to 0
    # alongside its peers, so it never dominates.
    return -ctx.clearance_cells


def score_path_m(ctx: CellCtx) -> float:
    return ctx.dist_to_robot_m


def score_short_reach_m(ctx: CellCtx) -> float:
    """Metres by which the cell is nearer than metre_min_reach_m, else 0.

    A goal Nav2 counts as reached after a short move may add no scan to the map.
    """
    return max(0.0, ctx.tuning.metre_min_reach_m - ctx.dist_to_robot_m)


def score_opening_m(ctx: CellCtx) -> float:
    """Negated length of the cell's frontier, capped, so a big opening costs less."""
    return -min(ctx.cluster_length_m, ctx.tuning.metre_opening_cap_m)


def metre_scorers(tuning: "FrontierTuning") -> list[WeightedScorer]:
    """The metre cost (F57): path length, a short-reach penalty, an opening bonus.

    J = L + metre_w_reach * max(0, metre_min_reach_m - L)
          - metre_w_opening * min(opening, metre_opening_cap_m)
    Every term is in metres, so a term keeps its meaning however large the map is.
    """
    return [
        (1.0, score_path_m),
        (tuning.metre_w_reach, score_short_reach_m),
        (tuning.metre_w_opening, score_opening_m),
    ]


def keep_clearance_floor(ctx: CellCtx) -> bool:
    """Keep cells whose goal has clearance >= inscribed radius + margin.

    Measured at the goal, not the frontier cell: the inset can move the goal
    closer to a wall than its frontier cell is.
    """
    # Kept low so corridors (max clearance ~ half the width) still yield goals; the
    # bonus does the "prefer open" work, not this.
    floor_m = ctx.tuning.robot_radius + ctx.tuning.clearance_margin_m
    return ctx.goal_clearance_cells * ctx.map_info.resolution >= floor_m


def make_min_size_filter(tuning: "FrontierTuning") -> Callable[[list[int]], bool]:
    return lambda cluster: len(cluster) >= tuning.min_frontier_size


def make_max_radius_filter(
    tuning: "FrontierTuning", info: MapInfo, start_xy: tuple[float, float] | None
) -> Callable[[list[int]], bool]:
    return lambda cluster: (
        not cluster_outside_radius(cluster, info, start_xy, tuning.max_explore_radius)
    )


def build_registry(
    tuning: "FrontierTuning", info: MapInfo, start_xy: tuple[float, float] | None
) -> Registry:
    """Build the per-tick filter/scorer Registry that drives selection.

    Cell filters and scorers read CellCtx; cluster filters close over the per-tick
    tuning/info/start. Novelty and clearance tenants are added only when enabled.
    With use_metre_cost the filters are the same and the scorers are metre_scorers;
    w_clearance then only switches the clearance floor filter.
    """
    scorers: list[WeightedScorer] = [(tuning.w_distance, score_distance_to_preferred)]
    if tuning.use_novelty_scoring:
        scorers.append((tuning.w_novelty, score_novelty))
    cell_filters: list[Filter] = [
        keep_off_blacklist,
        keep_beyond_min_dist,
        keep_within_max_dist,
    ]
    if tuning.min_goal_dist_m > 0.0:
        cell_filters.append(keep_goal_outside_tolerance)
    if tuning.w_clearance > 0.0:
        cell_filters.append(keep_clearance_floor)
        scorers.append((tuning.w_clearance, score_clearance_bonus))
    if tuning.use_metre_cost:
        scorers = metre_scorers(tuning)
    return Registry(
        cluster_filters=[
            make_min_size_filter(tuning),
            make_max_radius_filter(tuning, info, start_xy),
        ],
        cell_filters=cell_filters,
        scorers=scorers,
        is_metres=tuning.use_metre_cost,
    )


def cell_contexts(
    clusters: list[list[int]],
    data: Sequence[int],
    info: MapInfo,
    robot_xy: tuple[float, float],
    tuning: "FrontierTuning",
    blacklist: set[tuple[float, float]],
    start_xy: tuple[float, float] | None,
    cluster_filters: list[Callable[[list[int]], bool]],
    clearance: Sequence[float] | None = None,
    path_field: PathField | None = None,
) -> list[CellCtx]:
    """Flatten clusters passing cluster_filters into per-cell CellCtx (order preserved).

    clearance is the per-tick field, or None when clearance scoring is off, in which
    case each cell's clearance_cells is inf. With a path_field, dist_to_robot_m is
    the path length and cells no path reaches are left out. Each cell carries the
    goal it would be sent as (inset_goal_xy) and the clearance there.
    """
    contexts: list[CellCtx] = []
    for cluster in clusters:
        if not all(f(cluster) for f in cluster_filters):
            continue
        for idx in cluster:
            wx, wy = cell_to_world(idx, info)
            if path_field is None:
                dist_m = math.dist((wx, wy), robot_xy)
            else:
                dist_m = path_field.length_m(idx)
            if dist_m is None:
                continue
            goal_xy = inset_goal_xy(
                idx, robot_xy, info, tuning.goal_inset_m, path_field
            )
            goal_row, goal_col = world_to_cell(goal_xy, info)
            goal_idx = goal_row * info.width + goal_col
            no_field = clearance is None
            contexts.append(
                CellCtx(
                    world_xy=(wx, wy),
                    cell_index=idx,
                    dist_to_robot_m=dist_m,
                    cluster_length_m=len(cluster) * info.resolution,
                    clearance_cells=float("inf") if no_field else clearance[idx],
                    goal_world_xy=goal_xy,
                    goal_clearance_cells=(
                        float("inf") if no_field else clearance[goal_idx]
                    ),
                    map_data=data,
                    map_info=info,
                    robot_world_xy=robot_xy,
                    start_world_xy=start_xy,
                    tuning=tuning,
                    blacklist=blacklist,
                )
            )
    return contexts


def robot_path_field(
    data: Sequence[int],
    info: MapInfo,
    robot_xy: tuple[float, float],
    clearance: Sequence[float],
    robot_radius_m: float,
) -> PathField | None:
    """Path lengths from the robot over data; None with no passable start cell."""
    return path_distance_field(
        data,
        info,
        world_to_cell(robot_xy, info),
        clearance,
        robot_radius_m / info.resolution,
    )


# Per-cell (not centroid) selection avoids the ring-cluster problem; blacklist
# is per-cell. See process/01-literate/06.


def score_frontiers(
    clusters: list[list[int]],
    info: MapInfo,
    robot_xy: tuple[float, float],
    params: "FrontierTuning",
    blacklist: set[tuple[float, float]] | None = None,
    start_xy: tuple[float, float] | None = None,
    data: Sequence[int] = (),
) -> ScoredCells:
    """Run the F31 pipeline and return every surviving cell with its cost.

    Builds the per-tick registry, computes the clearance field only when clearance
    scoring or path distance is active, and flattens surviving clusters into
    per-cell contexts. data is read only by the grid-based parts (novelty,
    clearance, path distance); pass () when none are enabled.

    With use_path_distance the result carries the path field, and dropped counts
    the cells no path reaches under NO_PATH. It carries none when
    the robot has no passable start cell; distances are then straight-line.
    """
    registry = build_registry(params, info, start_xy)
    use_path = params.use_path_distance and bool(data)
    use_clearance = (params.w_clearance > 0.0 or use_path) and bool(data)
    clearance = clearance_field(data, info) if use_clearance else None
    path_field = None
    if use_path:
        path_field = robot_path_field(
            data, info, robot_xy, clearance, params.robot_radius
        )
    usable_clusters = [
        cluster
        for cluster in clusters
        if all(keep(cluster) for keep in registry.cluster_filters)
    ]
    cells = cell_contexts(
        usable_clusters,
        data,
        info,
        robot_xy,
        params,
        blacklist or set(),
        start_xy,
        [],
        clearance,
        path_field,
    )
    scored = score_cells(
        cells, registry.cell_filters, registry.scorers, registry.is_metres
    )
    scored.path_field = path_field
    scored.clearance = clearance
    scored.usable_cluster_count = len(usable_clusters)
    if path_field is not None:
        unreached = sum(
            path_field.length_m(idx) is None
            for cluster in usable_clusters
            for idx in cluster
        )
        if unreached:
            scored.dropped[NO_PATH] = unreached
    return scored


def pick_best_frontier(
    clusters: list[list[int]],
    info: MapInfo,
    robot_xy: tuple[float, float],
    params: "FrontierTuning",
    blacklist: set[tuple[float, float]] | None = None,
    start_xy: tuple[float, float] | None = None,
    data: Sequence[int] = (),
) -> tuple[float, float] | None:
    """Pick the best frontier goal world_xy via the F31 pipeline, or None.

    With only the distance scorer this reproduces the pre-F31 preferred-distance
    selection.
    """
    scored = score_frontiers(
        clusters, info, robot_xy, params, blacklist, start_xy, data
    )
    return scored.best_xy()


def cluster_outside_radius(
    cluster: list[int],
    info: MapInfo,
    start_xy: tuple[float, float] | None,
    max_radius: float,
) -> bool:
    if max_radius <= 0.0 or start_xy is None:
        return False
    cx = sum(cell_to_world(i, info)[0] for i in cluster) / len(cluster)
    cy = sum(cell_to_world(i, info)[1] for i in cluster) / len(cluster)
    return math.sqrt((cx - start_xy[0]) ** 2 + (cy - start_xy[1]) ** 2) > max_radius


def frontier_diag(
    clusters: list[list[int]],
    info: MapInfo,
    robot_xy: tuple[float, float],
    min_size: int,
    min_dist: float,
    max_dist: float = 0.0,
    path_field: PathField | None = None,
) -> dict:
    """Return filter-stage cluster counts for telemetry (too_small/large/out-of-range).

    A cheap extra pass, only called when pick_best_frontier returns None, so
    normal-path performance is unaffected. With a path_field it also counts the
    large clusters no path reaches (all_cells_unreached).
    """
    too_small = sum(1 for c in clusters if len(c) < min_size)
    large = [c for c in clusters if len(c) >= min_size]
    all_out_of_range = 0
    for cluster in large:
        if all(
            cell_out_of_range(cell_to_world(i, info), robot_xy, min_dist, max_dist)
            for i in cluster
        ):
            all_out_of_range += 1
    diag = {
        "too_small": too_small,
        "large_clusters": len(large),
        "all_cells_out_of_range": all_out_of_range,
    }
    if path_field is not None:
        diag["all_cells_unreached"] = sum(
            1
            for cluster in large
            if all(path_field.length_m(i) is None for i in cluster)
        )
    return diag


def cell_out_of_range(
    cell_xy: tuple[float, float],
    robot_xy: tuple[float, float],
    min_dist: float,
    max_dist: float,
) -> bool:
    dist_m = math.sqrt(
        (cell_xy[0] - robot_xy[0]) ** 2 + (cell_xy[1] - robot_xy[1]) ** 2
    )
    return (min_dist > 0.0 and dist_m < min_dist) or (
        max_dist > 0.0 and dist_m > max_dist
    )


def inset_goal_xy(
    cell_index: int,
    robot_xy: tuple[float, float],
    info: MapInfo,
    inset_m: float,
    path_field: PathField | None,
) -> tuple[float, float]:
    """The goal for a frontier cell: the point inset_m back from it.

    Along the path when there is a path field, so the goal stays on the
    frontier's side of a wall; else straight toward the robot.
    """
    if path_field is None:
        return nudge_toward_robot(cell_to_world(cell_index, info), robot_xy, inset_m)
    return cell_to_world(path_field.goal_cell(cell_index, inset_m), info)


def nudge_toward_robot(
    xy: tuple[float, float], robot_xy: tuple[float, float], inset_m: float
) -> tuple[float, float]:
    """Pull xy toward robot_xy by inset_m; returns xy unchanged if closer than inset_m.

    Keeps the nav goal inside the costmap boundary rather than on the unknown-cell
    edge, which avoids Nav2 worldToMap errors.
    """
    dx = robot_xy[0] - xy[0]
    dy = robot_xy[1] - xy[1]
    dist = math.sqrt(dx * dx + dy * dy)
    if dist < inset_m:
        return xy
    scale = inset_m / dist
    return (xy[0] + dx * scale, xy[1] + dy * scale)
