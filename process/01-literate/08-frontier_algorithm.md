---
version: "1.5"
generated: "2026-12-13"
---

# The Frontier Algorithm — wrapping the pure core in a protocol

`frontier_algorithm.py` is the adapter that makes the pure functions of
`frontier_explorer.py` usable by the exploration node. It satisfies the
`ExploreAlgorithm` protocol from `explore_context.py`: given an
`ExploreContext`, return a `GoalDecision`. Everything the node knows about
"frontier exploration" it knows *only* through this one small class — the node
itself never mentions frontiers, clusters, or novelty.

This file also owns the frontier-specific tuning defined in `frontier_params.py`,
so we cover both here: the algorithm, and the parameter plumbing that feeds it.

## Two kinds of state, and who owns them

The class holds a `FrontierParams` (its tuning) and some *latest-tick* state used
only by the optional viz/diagnostic hooks — `latest_clusters`, `latest_diag`,
`latest_novelty`, `latest_scored`, `latest_path_m` and `latest_look`. It also owns
a `LookPass` (F47, `look_pass.py`), the object that remembers which settled
edges have been looked at. None of that state is protocol surface; the node never touches
it directly. It exists so that `marker_spec` and `telemetry_extra` can report
on the decision `next_goal` just made.

```python
class FrontierAlgorithm:
    def __init__(self, frontier_params: FrontierParams | None = None):
        self.latest_clusters: list[list[int]] = []
        self.latest_diag: dict | None = None
        self.latest_novelty: int | None = None
        self.latest_scored: ScoredCells | None = None
        self.latest_path_m: float | None = None
        self.latest_look: LookPoint | None = None
        self.look_pass = LookPass()
        self.frontier_params = frontier_params or FrontierParams()
```

`start_session` is the protocol's new optional hook: the node calls it when a
session begins, and the algorithm forgets its looks (`look_pass.reset()`).

## The one required method

`next_goal` is the whole contract. It merges the node's shared params with the
frontier tuning, detects clusters, picks a target, optionally swaps in a *look*,
and translates the result into the node's vocabulary of `GoalDecision`s:

```python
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
            clusters, ctx.map_info, ctx.robot_xy,
            tuning.min_frontier_size, tuning.min_frontier_dist,
            tuning.max_frontier_dist, self.latest_scored.path_field,
        )
        self.latest_diag["dropped"] = self.latest_scored.dropped
        # No clusters -> done; clusters but all filtered -> blocked, not done.
        if not clusters:
            return GoalDecision.done()
        return GoalDecision.blocked(self.latest_scored.is_settled())
    self.latest_diag = None
    return GoalDecision.new_goal(self.inset_goal(ctx))
```

The most important line is the distinction the node depends on:

- **No clusters at all** → `GoalDecision.done()`. The map genuinely has no
  frontiers left; the session is complete.
- **Clusters exist but none survived filtering** → `GoalDecision.blocked(is_settled)`.
  Usually this is transient — the map is still growing, the blacklist may clear —
  so the node debounces rather than declaring victory. `is_settled` is
  `latest_scored.is_settled()` (chapter 6): when every refusal was one no later
  tick could undo, the node ends the session `EXPLORED_DONE` instead of retrying.

Collapsing these two into one "no goal" would rob the node of the ability to tell
"finished" from "temporarily stuck." This is exactly why `GoalOutcome` is an enum
and not a nullable coordinate.

```mermaid
flowchart TD
    A["next_goal(ctx)"] --> B["find_frontier_clusters"]
    B --> C["select_target<br/>(F31 pipeline)"]
    C --> L{"select_look:<br/>a look due?"}
    L -->|yes| M["GoalDecision.new_goal<br/>(the look point)"]
    L -->|no| D{"target?"}
    D -->|yes| E["inset_goal<br/>(the cell's own goal)"]
    E --> F["GoalDecision.new_goal"]
    D -->|no| G{"any clusters<br/>at all?"}
    G -->|no| H["GoalDecision.done"]
    G -->|yes| I["GoalDecision.blocked<br/>(is_settled)"]
```

### Looks: F47

Before F47 a run could end with settled edges it had only seen from afar: an
opening too narrow to drive through, or one no path reaches. `select_look` runs
after the normal pick, every tick, and replaces its result in two cases (the
module docstring says the same):

- **The last pass.** The pick is empty *and* `is_settled()` is true. Any look
  point may be chosen, however far.
- **On the way.** A normal goal exists, but `look_on_the_way_m` is above 0 and a
  look point is within that path length.

```python
if is_pick_empty and not self.latest_scored.is_settled():
    return None
if not is_pick_empty and tuning.look_on_the_way_m <= 0.0:
    return None
max_path_m = None if is_pick_empty else tuning.look_on_the_way_m
return self.look_pass.next_look(
    LookRequest(ctx, tuning, clusters, self.latest_scored, max_path_m)
)
```

The effect is that a session cannot end `EXPLORED_DONE` while a look is still
owed. The whole pass is **off by default** (`look_pass=False`), so with it off
`next_look` gives nothing. `look_pass.py` and `look_points.py`, which choose and
place the looks, have no chapter of their own yet.

`select_target` is a thin call into `score_frontiers`, plus two side effects.
It keeps the whole scored table in `latest_scored`, so the pick can be
explained later, and it stashes the winning goal's raw novelty count for
telemetry.

`inset_goal` then turns the winner into the goal that is sent. It no longer
calls `nudge_toward_robot` itself: each survivor already carries `goal_world_xy`
(chapter 6), so it reads that, and when a path field exists it also records the
path length to the goal as `latest_path_m` (exposed by the new `goal_path_m`
hook).

```python
def select_target(
    self, clusters: list[list[int]], ctx: ExploreContext,
    tuning: "FrontierTuning",
) -> tuple[float, float] | None:
    self.latest_scored = score_frontiers(
        clusters, ctx.map_info, ctx.robot_xy, tuning,
        blacklist=ctx.blacklist, start_xy=ctx.start_xy, data=ctx.map_data,
    )
    target = self.latest_scored.best_xy()
    if tuning.use_novelty_scoring and target is not None:
        self.latest_novelty = path_novelty_score(
            ctx.robot_xy, target, ctx.map_data, ctx.map_info
        )
    else:
        self.latest_novelty = None
    return target
```

> **F15 migration note:** The old two-stage short-list-then-re-rank branch is
> gone. Novelty is now just another scorer registered by `build_registry`; the
> only special handling left above is the telemetry stash.

## The optional hooks

The remaining methods are the hooks the node calls *if present* (via
`getattr`). All return plain data:

```python
def marker_spec(self, rc: RenderContext) -> MarkerSpec:            # points
    ...

def frontier_count(self, rc: RenderContext) -> int:                # feedback
    return len(self.usable_clusters())   # clusters >= min_frontier_size

def exhaustion_report(self, rc: RenderContext) -> str:             # why ended
    tuning = merge_tuning(rc.params, self.frontier_params)
    return format_frontier_exhaustion(...)

def failure_report(self, rc: RenderContext) -> str:                # cluster summary
    return format_cluster_summary(self.latest_clusters, rc.map_info)

def telemetry_extra(self) -> dict:                                 # merged into rows
    diag = self.latest_diag or {}
    extra = {"raw_clusters": len(self.latest_clusters), **diag}
    if self.latest_novelty is not None:
        extra["novelty_score"] = self.latest_novelty
    return extra

def session_params(self) -> dict:                                  # logged at start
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
        "look_max_count": fp.look_max_count,
        "look_max_s": fp.look_max_s,
        "look_on_the_way_m": fp.look_on_the_way_m,
    }
```

`telemetry_extra` is a good illustration of the pattern — it publishes the
algorithm's private latest-tick state as an opaque dict the node merges blindly.

### `decision_record`: why this goal

One more hook (F41) answers *why was this goal picked?* The node calls it
right after a goal is sent and stores the result in the decision record
(`X13-decision_record.md`):

```python
def decision_record(self) -> dict:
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
```

- **A look goal records the look alone** (`xy`, `path_m`, `dist_to_edge_m`,
  `seen_cells`). With no `tuning` in it, the replay tool skips it.
- **`dropped`** is the per-filter refusal tally from chapter 6, and **`path_m`**
  is the path length to the goal, present only when path distance was on.

- **`tuning`** is what the replay tool needs to re-run the pick.
- **`nearest_candidate_m`** feeds the report's *jump* flag: a far goal chosen
  while a near one was available.
- **`candidates`** are the five lowest-cost cells, with their cost components.

The candidates are **spaced out**. Neighbouring cells of one frontier have
almost the same cost, so the plain top five would be five cells of the winner.
`top_candidates` walks the cells in cost order and keeps one only if it is at
least 0.5 m from every cell already kept, a greedy pass much like non-maximum
suppression in object detection. The first entry is always the pick.

Positions are frontier cells *before* the inset, so the first candidate is close
to, but not exactly, the goal that was sent. In `candidate_row`, `dist_m` is the
straight-line distance to the cell, and `path_m` is added, when path distance is
on, because the cell's `dist_to_robot_m` is then the path length.

## The parameter plumbing (`frontier_params.py`)

> Note (2026-07-30): the plumbing described below was replaced by the
> `dataclasses.fields()`-driven single-source design (F34 T01) — see
> `07-frontier_params.md` for the current mechanism. The protocol and
> invariant discussion here still applies.

Frontier tuning is split into three pieces, and the split is deliberate:

- **`FrontierParams`** — the algorithm's own defaults, self-declared as ROS
  parameters. Keeping these names out of the node means the node has no idea what
  `min_frontier_size` or `w_novelty` are.
- **`FrontierTuning`** — the *merged, per-tick* view combining shared
  (`ExploreParams`) and frontier fields, which is what the pure functions and
  diagnostics actually consume.
- **`merge_tuning`** — the function that combines them, and enforces one
  invariant at the boundary.

That invariant is subtle and worth understanding. Blacklist coordinates are
goals that were sent, and the blacklist filter compares a candidate cell's *goal*
against them. A cell's goal lies `goal_inset_m` from the cell toward the robot, so
it shifts by about the inset as the robot moves. If the blacklist radius were no
larger than the inset, a failed cell could slip back in. So:

```python
def merge_tuning(shared: ExploreParams, frontier: FrontierParams) -> FrontierTuning:
    if shared.blacklist_radius <= frontier.goal_inset_m:
        raise ValueError(
            f"blacklist_radius ({shared.blacklist_radius}) must exceed "
            f"goal_inset_m ({frontier.goal_inset_m}): a cell's goal shifts by "
            "about the inset as the robot moves.")
    return FrontierTuning(...)
```

### The F31 scoring weights and clearance params

The scoring pipeline introduced in F31 adds a small family of weights and
clearance tuning. All scorer outputs are normalized to `[0, 1]` per cycle, so the
weights are directly comparable:

```python
@dataclass
class FrontierParams:
    # ... existing fields ...
    use_novelty_scoring: bool = False  # opt-in: adds the novelty scorer
    w_distance: float = 1.0            # distance-to-preferred scorer weight
    w_novelty: float = 1.0             # novelty weight (only when use_novelty_scoring)
    w_clearance: float = 1.0           # clearance scorer weight; 0 disables clearance
    robot_radius: float = 0.17         # R_inscribed for the clearance floor
    clearance_margin_m: float = 0.05   # floor = robot_radius + this; keep small
```

- `w_distance` weights the existing `preferred_goal_distance` preference.
- `w_novelty` is active only when `use_novelty_scoring` is true; setting the
  weight to 0 is equivalent to leaving the feature off.
- `w_clearance` controls obstacle-clearance scoring. Setting it to 0 disables
  both the clearance bonus scorer and the clearance floor filter, avoiding the
  cost of computing `clearance_field` entirely.
- `robot_radius` and `clearance_margin_m` set the floor: a candidate is rejected
  if its clearance is less than `robot_radius + clearance_margin_m`. The margin
  is deliberately small so corridors remain selectable.

### Declaring the params

The class sets `tuning_cls = FrontierParams`. The node declares those fields
and returns them through `apply_params`:

```python
def apply_params(self, params: FrontierParams):
    self.frontier_params = params
```

See [07-frontier_params.md](07-frontier_params.md) for the declaration loop.

## Observations and possible improvements

- **The deprecated `prefer_farthest` / `novelty_top_n` wires are gone**
  (2026-07-30) — the field, the `merge_tuning` mapping shim, and the
  telemetry echo were all removed once `preferred_goal_distance` and the F31
  pipeline fully superseded them.
- **The hand-listed declare/merge is gone** (F34 T01/T03). Declaration and
  read-back are a `fields()` loop; `merge_tuning` is a `fields()` pass-through
  plus a two-field shared overlay (`blacklist_radius`, `max_explore_radius`).
  `preferred_goal_distance` moved into `FrontierParams` (T03), so the algorithm
  now owns every knob its scorers read.
- **`latest_novelty`/`latest_diag`/`latest_clusters` are mutable per-tick state**
  on a shared object. Fine single-threaded, but if the node ever ran ticks
  concurrently these would race; the state properly belongs to the decision, not
  the algorithm instance.
