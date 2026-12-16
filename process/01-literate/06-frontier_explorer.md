---
version: "1.9"
generated: "2026-12-15"
covers:
  - dome_nav/frontier_explorer.py
  - dome_nav/path_distance.py
---

# Frontier Detection and Goal Scoring — `frontier_explorer.py`

This is the algorithmic heart of the package: the pure-Python machinery that
turns an occupancy grid into "where should the robot go next to see the most new
world?" It has no ROS dependencies and no class hierarchy — just a family of
functions over grids and coordinates, which makes every one of them directly
testable (see `test/test_frontier_explorer.py`). `frontier_algorithm.py` wraps
these functions behind the exploration protocol; here we study the ideas.

This is frontier-based exploration (Yamauchi, 1997): the *frontier* is the boundary
between known-free space and the unknown. Drive to it and the sensors push it
outward; repeat until none remains. The file breaks the problem into four stages.

```mermaid
flowchart TD
    A["OccupancyGrid data"] --> B["1. find_frontier_clusters<br/>where is the unknown edge?"]
    B --> C["2. build_registry<br/>which filters + scorers apply?"]
    C --> D["3. cell_contexts<br/>flatten clusters to candidate cells"]
    D --> E["4. select_cell<br/>normalize, weight, pick the min-cost cell"]
    E --> F["goal world_xy"]
```

## Algorithmic background and complexity

- **An exact Euclidean distance transform.** `clearance_field` gives, for every
  cell, the straight-line distance to the nearest wall. It uses the
  Felzenszwalb–Huttenlocher method: a one-dimensional pass over every row and
  then over every column of the grid, each pass taking the *lower envelope of
  parabolas*. A breadth-first relaxation would be simpler, but its 8-connected
  steps only approximate Euclidean distance.

Rough per-tick cost, for a grid of `N = width·height` cells with `F` frontier
cells and `C` surviving candidates and `S` scorers:

| Stage | Work | Cost |
|-------|------|------|
| `find_frontier_clusters` | full-grid scan + ring walk + flood fill | `O(N)` |
| `clearance_field` | two 1-D lower-envelope passes (rows, then columns) | `O(N)` |
| `path_distance_field` | one Dijkstra pass, only with `use_path_distance` | `O(N log N)` |
| `path_novelty_score` | Bresenham per candidate | `O(C · max(w,h))` |
| `select_cell` | normalize + weighted sum | `O(S · C)` |

## Grid conventions

The SLAM `/map` uses the standard occupancy encoding: `-1` unknown, `0` free,
`100` occupied. We treat anything at or above a threshold as a wall. The
constant, `OCCUPIED_THRESHOLD = 65`, lives in `path_distance.py` and is
imported here, so the clearance field and the path field agree on what a wall is.

Cells are stored as a flat row-major array; index `idx` is row `idx // width`,
column `idx % width`. Two conversions bridge grid and world space.

```python
# In:  idx   a cell's index in the flat array
#      info  the map's width and height in cells, resolution (metres per cell),
#            and corner position (origin_x, origin_y)
# Out: (x, y) of the cell's centre, in metres
def cell_to_world(idx: int, info: MapInfo) -> tuple[float, float]:
    r, c = divmod(idx, info.width)
    x = info.origin_x + (c + 0.5) * info.resolution
    y = info.origin_y + (r + 0.5) * info.resolution
    return (x, y)


# In:  xy    a point in the map frame, in metres
#      info  as above
# Out: (row, col), which can lie outside the grid
def world_to_cell(xy: tuple[float, float], info: MapInfo) -> tuple[int, int]:
    # math.floor, not int(): int() truncates toward zero, so a point just left
    # of the origin would land in cell 0 (in-bounds) instead of -1.
    col = math.floor((xy[0] - info.origin_x) / info.resolution)
    row = math.floor((xy[1] - info.origin_y) / info.resolution)
    return (row, col)
```

The `+ 0.5` gives a cell's centre.

## Stage 1 — finding frontier clusters (with a buffer)

The naive frontier is any free cell touching an unknown cell. This code does
something more deliberate: it walks *`buffer_cells` rings inward* from that raw
boundary and treats the innermost ring as the frontier. Why? A goal placed right
on the unknown edge tends to fail Nav2's `worldToMap` (it can fall just outside
the costmap), and cells right at the seam are noisy. Backing off a couple of
cells gives goals that sit safely in known-free space while still adjacent to the
unknown.

The algorithm proceeds in three moves:

**Find the boundary**: the free cells that touch an unknown cell.

```python
# In:  data           the map, one value per cell
#      width, height  the map's size in cells
#      neighbors4     gives the cells above, below, left and right of a cell
# Out: boundary       the set of cell indices found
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
becomes the frontier.

```python
# In:  boundary          the set from the step above
#      buffer_cells      how many rings to step inward; 0 skips the loop
#      data, neighbors4  as above
# Out: is_frontier       the set of cell indices in the last ring (not a yes/no value)
#
# ring is the current layer. claimed is every cell in any layer so far, which
# keeps the walk from turning back.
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
```

**Cluster the frontier cells** with an 8-connected flood fill over a stack, so
each connected patch of frontier becomes one candidate region.

The default `buffer_cells = 2` is a compromise between
"close enough to the unknown to be worth visiting" and "far enough in to be a
valid, reachable goal."

## The clearance field — a distance transform

Some scorers want to know how *open* a cell is: a goal in the middle of a room is
easier to reach than one wedged against a wall. `clearance_field` computes, for
every cell, the distance (in cells) from its centre to the *face* of the nearest
wall. The distance is exact, and it is computed one dimension at a time.

```python
# In:  data  the map, one value per cell
#      info  the map's size; only width and height are used
# Out: one distance per cell, in cells, in the same order as data; 0 for a wall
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
raster.

More unknown cells crossed means more new map revealed. Cells off the grid are
skipped.

## Stages 2–4 — the scoring pipeline

A single criterion, such as the nearest frontier, makes poor choices: the nearest
may be wedged against a wall or reveal nothing. So picking is a small, composable
scoring engine. Three type names describe its parts.

```python
# In:  each function takes one candidate cell, a CellCtx (described below)
# Out: a Filter says whether to keep the cell; a Scorer gives its cost.
#      A WeightedScorer is not a function but a pair: a weight and a scorer.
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
novelty and clearance parts only when enabled.

```python
# In:  tuning    the algorithm's settings, including the three weights
#      info      the map's size, resolution and origin
#      start_xy  where the session began; None until it is known
# Out: a Registry with three lists: cluster_filters, cell_filters and scorers
def build_registry(
    tuning: "FrontierTuning", info: MapInfo, start_xy: tuple[float, float] | None
) -> Registry:
    scorers: list[WeightedScorer] = [(tuning.w_distance, score_distance_to_preferred)]
    if tuning.use_novelty_scoring:
        scorers.append((tuning.w_novelty, score_novelty))
    ...
    if tuning.w_clearance > 0.0:
        cell_filters.append(keep_clearance_floor)
        scorers.append((tuning.w_clearance, score_clearance_bonus))
    ...
```

The scorers are small and each expresses one preference. Note the sign
convention — everything is a *cost*, lower is better, so "more is better"
quantities are negated.

```python
# In:  ctx  the candidate cell, with its distance to the robot and the settings
# Out: a cost in metres: how far the goal is from the preferred distance; 0 is ideal
def score_distance_to_preferred(ctx: CellCtx) -> float:
    reach = ctx.dist_to_robot_m - ctx.tuning.goal_inset_m
    return abs(reach - ctx.tuning.preferred_goal_distance)
```

`score_novelty` returns minus the novelty count, and `score_clearance_bonus`
minus the clearance in cells.

### The key trick: per-scorer normalization

Distance-to-preferred is in meters, novelty is a cell count, clearance is in
cells — utterly different scales. Summing them raw would let whichever happens to
have the biggest numbers dominate. So `select_cell` **min-max normalizes each
scorer's column to [0, 1] across the surviving cells** before taking the weighted
sum. Normalization is inherently cross-cell, so it lives in the selector, not in
the scorers.

```python
# In:  cells         every candidate cell
#      cell_filters  the functions that can refuse a cell
#      scorers       pairs of a weight and a cost function
# Out: a ScoredCells: the cells that passed, their costs per scorer, their totals,
#      and a count of refusals per filter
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

Keeping the table is what lets a pick be *explained* afterwards:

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

`minmax_normalize` has a carefully chosen degenerate case: when all values are
equal (including a lone survivor, or an all-`inf` clearance column on a wall-less
map), it returns **zeros** — a scorer that cannot discriminate must not sway the
weighted sum. It compares `lo == hi` rather than the span, so a column
of `inf` is handled too.

### Per-cell, not per-centroid

A crucial subtlety: selection is over individual *cells*, not cluster centroids.
A ring-shaped frontier's centroid can land in the middle of the ring — an
unknown or occupied cell that is not itself a frontier. Scoring every cell avoids
that "hollow centroid" trap, and the blacklist is likewise per-cell.

`score_frontiers` is the front door to stages 2 to 4. It computes the
clearance field when clearance scoring *or path distance* is on, because the path
pass needs it to keep clear of walls. With `use_path_distance` it then builds a
`PathField` from the robot's cell, and cells no path reaches are dropped under
`no_path`. It returns the full `ScoredCells`; `pick_best_frontier` is the same
call followed by `.best_xy()`.

### Path distance: one Dijkstra pass

`path_distance_field` answers "how far is it to *every* cell?" with a single
Dijkstra pass from the robot over the passable cells, rather than one search per
candidate. It also keeps each cell's parent, which is how a goal can later be
pulled back along the path.

If the robot's own cell is not passable and no passable cell is within 0.3 m, it
returns no field and distances fall back to straight lines for that decision.

## The filters

Cluster-level filters run first and cheaply (min size, max radius from start).
Cell-level filters cull individual candidates:

- **`keep_off_blacklist`** compares the cell's *goal* to each failed goal, not the
  raw cell, because the blacklist stores goals that were actually sent.
- **`keep_beyond_min_dist`** and **`keep_within_max_dist`** are two filters, not
  one range filter, so each refusal has its own name in `dropped`. A max of 0
  means unlimited.
- **`keep_goal_outside_tolerance`** (only when `min_goal_dist_m > 0`) refuses a
  cell whose goal is within that distance of the robot, because Nav2 reports a
  goal inside its xy tolerance as reached without moving.
- **`keep_clearance_floor`** (only when the clearance weight is on) measures at
  the *goal*, since the inset can put the goal closer to a wall than its frontier
  cell was.

The floor only rejects goals the robot's body can't fit into. It is kept low, so
corridors, whose best clearance is half their width, still yield goals. The
clearance *bonus* is what prefers open space.

## The final nudge

The winning cell is a frontier point, close to the unknown edge. Before it
becomes a Nav2 goal it is pulled `inset_m` back, keeping it inside the costmap
and off the unknown boundary. `inset_goal_xy` chooses how.

```python
# In:  cell_index  the winning cell
#      robot_xy    the robot's position, in metres
#      info        the map's size, resolution and origin
#      inset_m     how far to pull the goal back, in metres
#      path_field  path lengths from the robot; None when they are not used
# Out: the goal's (x, y) in the map frame, in metres
def inset_goal_xy(...) -> tuple[float, float]:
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

When no goal is found, `frontier_diag` re-scans the clusters and counts why: too
small, out of range, or, with a path field, none of their cells reached
(`all_cells_unreached`). It runs only on the no-goal path, so it never taxes a
normal tick.

## Observations and possible improvements

- **Straight-line novelty ignores walls.** `path_novelty_score` counts unknown
  cells on the raster line even if a wall blocks the path — the robot could never
  travel it. A line-of-sight cutoff (stop counting at the first wall) would make
  novelty honest; the `algo_demo` tool already has a `has_line_of_sight` helper
  that does exactly this.
- **`clearance_field` recomputes the whole grid every tick** it is enabled. For a
  large map that is the tick's dominant cost. Caching it against the map's version
  stamp, or computing it only near candidate cells, would cut that.
- **Novelty is always a straight line, but distance may not be.** With path
  distance on, the two scorers can disagree about the same goal: one
  counts unknown cells along the raster line, the other measures the way round.
- **`find_frontier_clusters` scans every cell** to find the boundary. Tracking the
  known/unknown boundary incrementally as the map grows would avoid the full sweep.
