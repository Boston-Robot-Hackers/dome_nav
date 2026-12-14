---
version: "1.5"
generated: "2026-12-13"
---

# Frontier Detection and Goal Scoring — `frontier_explorer.py`

This is the algorithmic heart of the package: the pure-Python machinery that
turns an occupancy grid into "where should the robot go next to see the most new
world?" It has no ROS dependencies and no class hierarchy — just a family of
functions over grids and coordinates, which makes every one of them directly
testable (see `test/test_frontier_explorer.py`). `frontier_algorithm.py` wraps
these functions behind the exploration protocol; here we study the ideas.

Frontier-based exploration is a classic robotics technique (Yamauchi, 1997): the
*frontier* is the boundary between known-free space and the unknown beyond it.
Drive to a frontier and your sensors reveal what lies past it, pushing the
boundary outward. Repeat until no frontiers remain and the space is mapped. The
file breaks the problem into four stages.

```mermaid
flowchart TD
    A["OccupancyGrid data"] --> B["1. find_frontier_clusters<br/>where is the unknown edge?"]
    B --> C["2. build_registry<br/>which filters + scorers apply?"]
    C --> D["3. cell_contexts<br/>flatten clusters to candidate cells"]
    D --> E["4. select_cell<br/>normalize, weight, pick the min-cost cell"]
    E --> F["goal world_xy"]
```

## Algorithmic background and complexity

A few classic techniques hide behind these functions; naming them makes the code
easier to reason about and to cost.

- **Frontier-based exploration** (Yamauchi, 1997) rests on one insight: the most
  information-rich place to go is the boundary of what you know, because that is
  where a sensor sweep converts unknown cells to known ones fastest. Everything
  here serves that idea.
- **An exact Euclidean distance transform.** `clearance_field` gives, for every
  cell, the straight-line distance to the nearest wall. It uses the
  Felzenszwalb–Huttenlocher method: a one-dimensional pass over every row and
  then over every column of the grid, each pass taking the *lower envelope of
  parabolas*. It replaced a multi-source breadth-first relaxation, whose
  8-connected steps only approximated Euclidean distance.
- **Dijkstra for path length.** With `use_path_distance`, `path_distance.py`
  runs one Dijkstra pass over the free cells from the robot, so a goal behind a
  wall is as far as the way round, not as far as the crow flies.
- **Bresenham line rasterization** (novelty, and line-of-sight in the demo) walks
  a grid line using only integer additions — no floating point, no per-step
  `sqrt` — which is why novelty scoring is cheap enough to run per candidate.
- **Min-max feature normalization** is the standard fix for combining
  incommensurable scores (meters vs cell-counts vs clearance) into one weighted
  sum; without it the largest-magnitude term silently dominates.

Rough per-tick cost, for a grid of `N = width·height` cells with `F` frontier
cells and `C` surviving candidates and `S` scorers:

| Stage | Work | Cost |
|-------|------|------|
| `find_frontier_clusters` | full-grid scan + ring walk + flood fill | `O(N)` |
| `clearance_field` | two 1-D lower-envelope passes (rows, then columns) | `O(N)` |
| `path_distance_field` | one Dijkstra pass, only with `use_path_distance` | `O(N log N)` |
| `path_novelty_score` | Bresenham per candidate | `O(C · max(w,h))` |
| `select_cell` | normalize + weighted sum | `O(S · C)` |

The dominant terms on a large map are the `O(N)` grid sweeps
(`find_frontier_clusters` and `clearance_field`) and, when it is on, the
Dijkstra pass, which is why the improvements at the end target *avoiding
recomputation* rather than shaving constants.

## Grid conventions

The SLAM `/map` uses the standard occupancy encoding: `-1` unknown, `0` free,
`100` occupied. We treat anything at or above a threshold as a wall. The
constant, `OCCUPIED_THRESHOLD = 65`, now lives in `path_distance.py` and is
imported here, so the clearance field and the path field agree on what a wall is.

Cells are stored as a flat row-major array; index `idx` is row `idx // width`,
column `idx % width`. Two conversions bridge grid and world space:

```python
def cell_to_world(idx: int, info: MapInfo) -> tuple[float, float]:
    r, c = divmod(idx, info.width)
    x = info.origin_x + (c + 0.5) * info.resolution   # +0.5 → cell center
    y = info.origin_y + (r + 0.5) * info.resolution
    return (x, y)


def world_to_cell(xy: tuple[float, float], info: MapInfo) -> tuple[int, int]:
    # math.floor, not int(): int() truncates toward zero, so a point just left
    # of the origin would land in cell 0 (in-bounds) instead of -1.
    col = math.floor((xy[0] - info.origin_x) / info.resolution)
    row = math.floor((xy[1] - info.origin_y) / info.resolution)
    return (row, col)
```

The `math.floor` vs `int()` note is a genuine correctness bug waiting to happen:
`int(-0.3)` is `0`, silently placing an out-of-bounds point *inside* the grid.

## Stage 1 — finding frontier clusters (with a buffer)

The naive frontier is any free cell touching an unknown cell. This code does
something more deliberate: it walks *`buffer_cells` rings inward* from that raw
boundary and treats the innermost ring as the frontier. Why? A goal placed right
on the unknown edge tends to fail Nav2's `worldToMap` (it can fall just outside
the costmap), and cells right at the seam are noisy. Backing off a couple of
cells gives goals that sit safely in known-free space while still adjacent to the
unknown.

The algorithm proceeds in three moves:

**Find the depth-0 boundary** — free cells 4-adjacent to any unknown:

```python
boundary: set[int] = set()
for idx in range(width * height):
    if data[idx] != 0:
        continue
    for nb in neighbors4(idx):
        if data[nb] == -1:
            boundary.add(idx)
            break
```

**Walk `buffer_cells` free-cell rings inward** — each ring is the set of
unclaimed free cells adjacent to the previous ring. The *last* ring reached
becomes the frontier:

```python
claimed: set[int] = set(boundary)
ring: set[int] = boundary
is_frontier: set[int] = boundary
for _ in range(buffer_cells):
    next_ring = set()
    for idx in ring:
        for nb in neighbors4(idx):
            if data[nb] == 0 and nb not in claimed:
                next_ring.add(nb)
    claimed |= next_ring
    ring = next_ring
    is_frontier = next_ring
```

**Cluster the frontier cells** with a flood fill (8-connected), so each connected
patch of frontier becomes one candidate region:

```python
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
```

The default `buffer_cells = 2` is the empirically chosen compromise between
"close enough to the unknown to be worth visiting" and "far enough in to be a
valid, reachable goal."

## The clearance field — a distance transform

Some scorers want to know how *open* a cell is: a goal in the middle of a room is
easier to reach than one wedged against a wall. `clearance_field` computes, for
every cell, the distance (in cells) from its centre to the *face* of the nearest
wall. The distance is exact, and it is computed one dimension at a time.

```python
def clearance_field(data: Sequence[int], info: MapInfo) -> list[float]:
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
```

The trick is that squared Euclidean distance *separates*: the squared distance to
the nearest wall is the minimum, over wall cells, of a sum of a squared
horizontal gap and a squared vertical gap. So a pass along each row followed by a
pass along each column is enough. `squared_distance_1d` does one such pass: every
cell contributes a parabola `(i - k)² + squared[k]`, and the answer at each `i` is
the *lower envelope* of those parabolas, built with a stack of sites and the
points where one parabola overtakes the next.

- **Wall cells start at 0; everything else starts at a large stand-in**, `(width + height)²`,
  which no real distance can reach. A map with no wall at all returns `inf`
  for every cell, which callers read as "maximally open."
- **`WALL_FACE_CELLS = 0.5`** is subtracted at the end, because a wall's surface
  is half a cell nearer than the centre of its cell. The result is floored at 0.

## The novelty score — Bresenham through the unknown

The other information-hungry scorer asks: *how much new territory does travelling
to this goal reveal?* We approximate that by counting unknown cells on the
straight line from robot to goal, using Bresenham's line algorithm to walk the
raster:

```python
def path_novelty_score(
    start_xy: tuple[float, float], end_xy: tuple[float, float],
    data: Sequence[int], info: MapInfo,
) -> int:
    r0, c0 = world_to_cell(start_xy, info)
    r1, c1 = world_to_cell(end_xy, info)
    score = 0
    for row, col in bresenham_cells(r0, c0, r1, c1):
        is_in_grid = 0 <= row < info.height and 0 <= col < info.width
        if is_in_grid and data[row * info.width + col] == -1:
            score += 1
    return score
```

More unknown cells crossed = more new map revealed by going there. It is pure
integer arithmetic, out-of-bounds cells simply skipped.

## Stages 2–4 — the F31 scoring pipeline

Older versions picked frontiers by a single criterion (nearest, or farthest).
The **F31 pipeline** generalizes this into a small, composable scoring engine.
The vocabulary:

```python
Filter = Callable[[CellCtx], bool]        # True = keep
Scorer = Callable[[CellCtx], float]       # raw cost, lower = better
WeightedScorer = tuple[float, Scorer]     # weight 0.0 disables in place
```

Each candidate cell is described by a `CellCtx` bundle (its world position,
distance to robot, clearance, the map, tuning, blacklist…). Two fields describe
the goal the cell would *become*: `goal_world_xy`, where the robot would be sent
(the cell pulled back by the inset), and `goal_clearance_cells`, the clearance
measured there. `dist_to_robot_m` is the path length when path distance is on,
else the straight-line distance. `build_registry`
assembles the active filters and weighted scorers for this tick, adding the
novelty and clearance tenants only when enabled:

```python
def build_registry(
    tuning: "FrontierTuning", info: MapInfo, start_xy: tuple[float, float] | None
) -> Registry:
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
    return Registry(
        cluster_filters=[
            make_min_size_filter(tuning),
            make_max_radius_filter(tuning, info, start_xy),
        ],
        cell_filters=cell_filters,
        scorers=scorers,
    )
```

The scorers are small and each expresses one preference. Note the sign
convention — everything is a *cost*, lower is better, so "more is better"
quantities are negated:

```python
def score_distance_to_preferred(ctx: CellCtx) -> float:
    reach = ctx.dist_to_robot_m - ctx.tuning.goal_inset_m  # account for the nudge
    return abs(reach - ctx.tuning.preferred_goal_distance)


def score_novelty(ctx: CellCtx) -> float:
    return -float(path_novelty_score(
        ctx.robot_world_xy, ctx.world_xy, ctx.map_data, ctx.map_info
    ))


def score_clearance_bonus(ctx: CellCtx) -> float:
    return -ctx.clearance_cells   # more open = lower cost
```

> **F15 migration note:** Path novelty used to be a two-stage
> short-list-then-re-rank special case in `FrontierAlgorithm.select_target`. With
> the F31 pipeline it is simply one weighted scorer among others; `novelty_top_n`
> has been removed outright (2026-07-30).

### The key trick: per-scorer normalization

Distance-to-preferred is in meters, novelty is a cell count, clearance is in
cells — utterly different scales. Summing them raw would let whichever happens to
have the biggest numbers dominate. So `select_cell` **min-max normalizes each
scorer's column to [0, 1] across the surviving cells** before taking the weighted
sum. Normalization is inherently cross-cell, so it lives in the selector, not in
the scorers:

```python
def score_cells(
    cells: list[CellCtx],
    cell_filters: list[Filter],
    scorers: list[WeightedScorer],
) -> ScoredCells:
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
        columns.append((scorer.__name__, weight, raw, minmax_normalize(raw)))
    totals = [
        sum(weight * normalised[i] for _, weight, _, normalised in columns)
        for i in range(len(survivors))
    ]
    return ScoredCells(survivors, columns, totals, dropped=dict(dropped))
```

A cell that fails is counted under the **first** filter that refused it, so
`dropped` is a tally of refusals by filter name. That tally is what lets the
node say *why* no goal was found.

### Keeping the whole table, not just the winner

`score_cells` returns a **`ScoredCells`**: every survivor, one column per
scorer (name, weight, raw costs, normalised costs), and the totals. The pick is
then just `best_xy()`, the lowest total, first on ties.

Keeping the table is what lets a pick be *explained* afterwards (F41):

- `components(index)` gives one cell's raw, normalised and weighted cost per
  scorer, so a decision record can show why a cell won or lost.
- The frontier algorithm ranks the totals to list the runner-up candidates.

`ScoredCells` also carries `dropped` (above), the tick's `path_field` and
`clearance` field when they were built, and an `is_settled()` test: **no cell
survived, and every refusal was a settled one.** The settled refusals
(`SETTLED_REFUSALS`) are `keep_beyond_min_dist` (the robot is already at the
cell), `keep_goal_outside_tolerance` (the goal is inside Nav2's tolerance),
`keep_clearance_floor`, and `no_path`. A blacklisted or too-distant cell is not
settled, because a later tick could free it. `GoalDecision.blocked(is_settled=...)`
passes that answer on (chapter 4).

`select_cell` survives as a one-line wrapper, `score_cells(...).best_xy()`,
for callers that only want the answer.

`minmax_normalize` has a carefully chosen degenerate case: when all values are
equal (including a lone survivor, or an all-`inf` clearance column on a wall-less
map), it returns **zeros** — a scorer that cannot discriminate must not sway the
weighted sum. It compares `lo == hi` rather than the span so `inf` stays
finite-safe:

```python
def minmax_normalize(values: list[float]) -> list[float]:
    lo, hi = min(values), max(values)
    if lo == hi:
        return [0.0] * len(values)
    return [(v - lo) / (hi - lo) for v in values]
```

### Per-cell, not per-centroid

A crucial subtlety: selection is over individual *cells*, not cluster centroids.
A ring-shaped frontier's centroid can land in the middle of the ring — an
unknown or occupied cell that is not itself a frontier. Scoring every cell avoids
that "hollow centroid" trap, and the blacklist is likewise per-cell.

`score_frontiers` is the front door that runs all four stages. It computes the
clearance field when clearance scoring *or path distance* is on, because the path
pass needs it to keep clear of walls. With `use_path_distance` it then builds a
`PathField` from the robot's cell, and cells no path reaches are dropped under
`no_path`. It returns the full `ScoredCells`; `pick_best_frontier` is the same
call followed by `.best_xy()`:

```python
def score_frontiers(
    clusters: list[list[int]],
    info: MapInfo,
    robot_xy: tuple[float, float],
    params: "FrontierTuning",
    blacklist: set[tuple[float, float]] | None = None,
    start_xy: tuple[float, float] | None = None,
    data: Sequence[int] = (),
) -> ScoredCells:
    registry = build_registry(params, info, start_xy)
    use_path = params.use_path_distance and bool(data)
    use_clearance = (params.w_clearance > 0.0 or use_path) and bool(data)
    clearance = clearance_field(data, info) if use_clearance else None
    path_field = None
    if use_path:
        path_field = path_distance_field(
            data, info, world_to_cell(robot_xy, info), clearance,
            params.robot_radius / info.resolution,
        )
    cells = cell_contexts(
        clusters, data, info, robot_xy, params, blacklist or set(), start_xy,
        registry.cluster_filters, clearance, path_field,
    )
    scored = score_cells(cells, registry.cell_filters, registry.scorers)
    scored.path_field = path_field
    scored.clearance = clearance
    ...  # then: the cells no path reached are counted under NO_PATH
    return scored
```

If the robot's own cell is not passable and no passable cell is within 0.3 m,
`path_distance_field` returns no field and distances fall back to straight lines
for that decision (`path_distance.py`).

## The filters

Cluster-level filters run first and cheaply (min size, max radius from start).
Cell-level filters cull individual candidates. The set grew with the path and
tolerance work:

- **`keep_off_blacklist`** compares the cell's *goal* to each failed goal, not the
  raw cell, because the blacklist stores goals that were actually sent.
- **`keep_beyond_min_dist`** and **`keep_within_max_dist`** replace the old single
  range filter, split so each refusal has its own name in `dropped`. A max of 0
  means unlimited.
- **`keep_goal_outside_tolerance`** (only when `min_goal_dist_m > 0`) refuses a
  cell whose goal is within that distance of the robot, because Nav2 reports a
  goal inside its xy tolerance as reached without moving.
- **`keep_clearance_floor`** (only when the clearance weight is on) measures at
  the *goal*, since the inset can put the goal closer to a wall than its frontier
  cell was.

```python
def keep_clearance_floor(ctx: CellCtx) -> bool:
    floor_m = ctx.tuning.robot_radius + ctx.tuning.clearance_margin_m
    return ctx.goal_clearance_cells * ctx.map_info.resolution >= floor_m
```

The clearance *floor* is a reachability guarantee (a goal the robot's body cannot
fit into is worthless), kept deliberately low so corridors — whose maximum
clearance is only half their width — still yield goals. The clearance *bonus*
does the "prefer open space" work; the floor only rejects the impossible.

## The final nudge

The winning cell is a frontier point, close to the unknown edge. Before it
becomes a Nav2 goal it is pulled `inset_m` back, keeping it inside the costmap
and off the unknown boundary. `inset_goal_xy` chooses how:

```python
def inset_goal_xy(cell_index, robot_xy, info, inset_m, path_field):
    if path_field is None:
        return nudge_toward_robot(cell_to_world(cell_index, info), robot_xy, inset_m)
    return cell_to_world(path_field.goal_cell(cell_index, inset_m), info)
```

- **Without a path field**, `nudge_toward_robot` moves the point `inset_m` along
  the straight line to the robot, and leaves it alone if it is already closer
  than that.
- **With one**, the goal is the cell `inset_m` back *along the path*
  (`PathField.goal_cell` follows the parent links), so it stays on the
  frontier's side of a wall instead of cutting through it.

`cell_contexts` computes this goal for every candidate, up front, which is how
`goal_world_xy` and `goal_clearance_cells` get onto the `CellCtx`. This is why
`score_distance_to_preferred` subtracts `goal_inset_m`: the score must reflect
where the goal will actually *end up* after the nudge, not the raw cell.

## Diagnostics

When `pick_best_frontier` returns `None`, the node wants to know *why* — too many
small clusters? all out of range? `frontier_diag` re-scans to bucket the
clusters, and it is only called on the no-goal path so it never taxes the normal
tick. With a path field it also counts the large clusters none of whose cells a
path reaches (`all_cells_unreached`).

## Observations and possible improvements

- **Straight-line novelty ignores walls.** `path_novelty_score` counts unknown
  cells on the raster line even if a wall blocks the path — the robot could never
  travel it. A line-of-sight cutoff (stop counting at the first wall) would make
  novelty honest; the `algo_demo` tool already has a `has_line_of_sight` helper
  that does exactly this.
- **Path distance is opt-in in the algorithm.** `use_path_distance` defaults to
  `False` in `FrontierParams`; without it a goal behind a wall looks closer than
  it is. Chapter 7 covers where it is switched on.
- **`clearance_field` recomputes the whole grid every tick** it is enabled. For a
  large map that is the tick's dominant cost. Caching it against the map's version
  stamp, or computing it only near candidate cells, would cut that.
- **`path_novelty_score` is still a straight line, but distance may not be.**
  With path distance on, the two scorers can disagree about the same goal: one
  counts unknown cells along the raster line, the other measures the way round.
- **`find_frontier_clusters` scans every cell** to find the boundary. Tracking the
  known/unknown boundary incrementally as the map grows would avoid the full sweep.
