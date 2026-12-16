---
version: "1.6"
generated: "2026-12-15"
covers:
  - dome_nav/frontier_algorithm.py
---

# The Frontier Algorithm — wrapping the pure core in a protocol

`frontier_algorithm.py` is the adapter that makes the pure functions of
`frontier_explorer.py` usable by the exploration node. It satisfies the
`ExploreAlgorithm` protocol from `explore_context.py`: given an
`ExploreContext`, return a `GoalDecision`. Everything the node knows about
"frontier exploration" it knows *only* through this one small class — the node
itself never mentions frontiers, clusters, or novelty.

Its tuning is defined in `frontier_params.py` (chapter 7).

## Two kinds of state, and who owns them

The class holds a `FrontierParams` (its tuning) and some *latest-tick* state used
only by the optional viz/diagnostic hooks — `latest_clusters`, `latest_diag`,
`latest_novelty`, `latest_scored`, `latest_path_m` and `latest_look`. It also owns
a `LookPass` (`look_pass.py`, chapter 17), the object that remembers which settled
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

`start_session` is an optional hook of the protocol: the node calls it when a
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
    B --> C["select_target<br/>(scoring pipeline)"]
    C --> L{"select_look:<br/>a look due?"}
    L -->|yes| M["GoalDecision.new_goal<br/>(the look point)"]
    L -->|no| D{"target?"}
    D -->|yes| E["inset_goal<br/>(the cell's own goal)"]
    E --> F["GoalDecision.new_goal"]
    D -->|no| G{"any clusters<br/>at all?"}
    G -->|no| H["GoalDecision.done"]
    G -->|yes| I["GoalDecision.blocked<br/>(is_settled)"]
```

### Looks

Without looks, a run can end with settled edges it has only seen from afar: an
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
`next_look` gives nothing. `look_pass.py` and `look_points.py` choose and
place the looks (chapter 17).

`select_target` is a thin call into `score_frontiers`, plus two side effects.
It keeps the whole scored table in `latest_scored`, so the pick can be
explained later, and it stashes the winning goal's raw novelty count for
telemetry.

`inset_goal` then turns the winner into the goal that is sent. Each survivor
already carries `goal_world_xy`
(chapter 6), so it reads that, and when a path field exists it also records the
path length to the goal as `latest_path_m` (exposed by the `goal_path_m`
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

One more hook answers *why was this goal picked?* The node calls it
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

## Declaring the params

The class sets `tuning_cls = FrontierParams`. The node declares those fields
and returns them through `apply_params`:

```python
def apply_params(self, params: FrontierParams):
    self.frontier_params = params
```

See [07-frontier_params.md](07-frontier_params.md) for the declaration loop.

## Observations and possible improvements

- **`decision_record` assumes a pick was made.** It takes `min()` over the
  survivors, so it raises if there are none. The node only calls it after a goal
  was sent, but nothing in the hook says so.
- **`latest_novelty`/`latest_diag`/`latest_clusters` are mutable per-tick state**
  on a shared object. Fine single-threaded, but if the node ever ran ticks
  concurrently these would race; the state properly belongs to the decision, not
  the algorithm instance.
