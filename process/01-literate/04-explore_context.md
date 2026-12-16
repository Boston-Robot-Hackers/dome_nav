---
version: "1.5"
generated: "2026-12-15"
covers:
  - dome_nav/explore_context.py
---

# The Exploration Contract — `explore_context.py`

Before a single frontier is detected, the exploration subsystem has to answer a
design question: *how does the session manager talk to an exploration algorithm
without knowing which algorithm it is?* `explore_context.py` is that answer. Its
core is the **data types and the protocol** that define the seam between the node (`explorer_manager_node.py`) and
any pluggable strategy (`frontier_algorithm.py`, `hello_world_algorithm.py`).
The one helper it hosts is `tuning_field`, covered in
[07-frontier_params.md](07-frontier_params.md). The module imports **nothing
from ROS**: a guard test imports it, and every other pure module, with
ROS blocked. ROS-side param declaration lives in `ros_params.py`.

Reading this file first is like reading an interface header: everything
downstream makes sense once you know the shapes that cross the boundary. This is
the "define the contract, then implement against it" pattern, and it is why a new
exploration algorithm can be dropped in by satisfying one small protocol.

## The shapes that cross the boundary

Six dataclasses (`MapInfo`, `GoalDecision`, `ExploreParams`,
`ExploreContext`, `RenderContext`, `MarkerSpec`) and one enum carry all the
information. The organizing principle
is **who owns what**: geometry and session state the node owns; tuning is split
between shared (node-owned) and strategy-specific (algorithm-owned).

`MapInfo` is the occupancy grid's geometry, deliberately decoupled from any ROS
message so pure functions can take it directly:

```python
@dataclass
class MapInfo:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
```

`ExploreContext` is the *input* to a decision: everything an algorithm needs
to pick a goal this tick. The node passes the
`OccupancyGrid`'s `array.array` **uncopied**, because copying a full map every
tick is pure waste on the Pi.

```python
@dataclass
class ExploreContext:
    """Read-only view; the node passes the OccupancyGrid's array.array uncopied."""
    map_data: Sequence[int]
    map_info: MapInfo
    robot_xy: tuple[float, float]
    blacklist: set[tuple[float, float]]
    start_xy: tuple[float, float] | None
    params: ExploreParams
```

## The decision, made self-describing

An algorithm could return `None` to mean "no goal," but *why* there is no goal
matters to the node: did the map run out of frontiers (session is genuinely
done), or are there frontiers but all of them are filtered/blacklisted (blocked,
worth retrying)? Collapsing those two into `None` would force the node to peek at
the algorithm's internals to tell them apart. Instead, the outcome is named:

```python
class GoalOutcome(Enum):
    NEW_GOAL = auto()
    NO_TARGETS_BLOCKED = auto()  # targets exist but all filtered/blacklisted
    EXPLORED_DONE = auto()       # algorithm finished — end the session


@dataclass(frozen=True)
class GoalDecision:
    outcome: GoalOutcome
    xy: tuple[float, float] | None = None
    is_settled: bool = False  # blocked, and no later tick could free a goal

    @classmethod
    def new_goal(cls, xy: tuple[float, float]) -> "GoalDecision":
        return cls(GoalOutcome.NEW_GOAL, xy)

    @classmethod
    def blocked(cls, is_settled: bool = False) -> "GoalDecision":
        return cls(GoalOutcome.NO_TARGETS_BLOCKED, is_settled=is_settled)

    @classmethod
    def done(cls) -> "GoalDecision":
        return cls(GoalOutcome.EXPLORED_DONE)
```

`is_settled` refines the *blocked* outcome. A plain blocked decision means
"nothing usable right now": when the node's patience runs out, it clears the
blacklist once and retries, then ends the session `NO_TARGETS_BLOCKED`. A
*settled* blocked decision says every frontier left is one the explorer will
never send, so when patience runs out the session ends `EXPLORED_DONE` straight
away (`handle_no_target` in `explorer_manager_node.py`). The default is `False`, so an algorithm that never sets it gets the plain behaviour.

The three named constructors make call sites read like prose:
`return GoalDecision.done()`. `frozen=True` makes the decision an immutable
value — a returned decision cannot be mutated by the node before it is acted on.

```mermaid
flowchart TD
    A["algorithm.next_goal(ctx)"] --> B{"outcome?"}
    B -->|NEW_GOAL| C["node validates + sends goal"]
    B -->|NO_TARGETS_BLOCKED| D["node debounces (patience)"]
    B -->|EXPLORED_DONE| E["node ends session"]
```

## Splitting the tuning

There are two kinds of knobs. Some are *session-level* and the node itself uses
them (`blacklist_radius` drives the node's own reselection policy). Others are
*strategy-specific* and belong to the algorithm (frontier cluster size, novelty
weights — see `frontier_params.py`). The **ownership rule** is precise:
a field is shared iff the *node itself* reads it. Only two qualify:

```python
@dataclass
class ExploreParams:
    max_explore_radius: float = tuning_field(0.0, "...", important=True, dynamic=False)
    blacklist_radius: float = tuning_field(0.5, "...", important=True, dynamic=False)
```

(Descriptions elided; `tuning_field` is explained in `07-frontier_params.md`.)

Keeping strategy tuning *out* of this shared struct is what stops the contract
from bloating every time a new algorithm needs a new knob. `preferred_goal_distance`,
for example, lives in `FrontierParams`, because only algorithm scorers read it.

## The protocol, with optional hooks

The algorithm interface is a `typing.Protocol` — structural, not inherited. A
class *is* an `ExploreAlgorithm` if it has the right methods; it need not
import or subclass anything. Only `next_goal` is required. Everything else is
optional and called via `getattr`, so a minimal algorithm implements exactly one
method (see `hello_world_algorithm.py`).

```python
class ExploreAlgorithm(Protocol):
    def next_goal(self, ctx: ExploreContext) -> GoalDecision: ...
```

The optional hooks the node calls if present are named in one set,
`OPTIONAL_HOOKS`: `marker_spec`, `frontier_count`, `exhaustion_report`,
`failure_report`, `telemetry_extra`, `session_params`, `decision_record` (why
the last goal was picked; see `X13-decision_record.md`), `goal_path_m` (the
path length to the last goal) and `start_session` (forget per-session state).
The node calls hooks by name and **refuses any name not in the set**, so a
misspelt hook raises instead of silently doing nothing.

**Params are declared for the algorithm, not by it.** An algorithm with tuning
sets a `tuning_cls` dataclass attribute and implements `apply_params`. The node
does the ROS declaration, so the algorithm never touches a node object.

`RenderContext` is the read-only session snapshot handed to the
viz/diagnostic hooks. It carries no timestamp; the node stamps its own messages.

```python
@dataclass
class RenderContext:
    is_exploring: bool
    map_info: MapInfo | None
    robot_xy: tuple[float, float] | None
    blacklist: set[tuple[float, float]]
    goal_xy: tuple[float, float] | None
    params: ExploreParams
    patience: int  # node's no-target debounce threshold, for report labels
```

`MarkerSpec` is the visualization hook's answer: world points in metres, which
the node's adapter turns into RViz markers.

```python
@dataclass
class MarkerSpec:
    is_exploring: bool
    frontier_points: list[tuple[float, float]]
    blacklist_points: list[tuple[float, float]]
    goal_xy: tuple[float, float] | None
```

## Why this design pays off

The node never mentions "frontier." It builds an `ExploreContext`, calls
`next_goal`, switches on the `GoalOutcome`, and opportunistically calls hooks.
Swap `FrontierAlgorithm` for anything satisfying the protocol and the node is
unchanged. That is the entire payoff of putting the contract in its own,
behavior-free module.

## Observations and possible improvements

- **`RenderContext` and `ExploreContext` overlap** (map_info, robot_xy,
  blacklist, params). They serve different call sites (decision vs. reporting)
  and one is nullable where the other is not, so the duplication is defensible —
  but a shared base or a note explaining the split would save a reader from
  wondering.
- **Optional hooks are only checked by name.** `OPTIONAL_HOOKS` catches a
  misspelt hook name, but nothing checks that the signature matches. A set of
  `Protocol`s (one per hook) or `runtime_checkable` checks would catch that at
  load time rather than at first call.
- **`blacklist` as `set[tuple[float, float]]`** keys on exact float coordinates.
  That works because the node stores canonical post-nudge points, but float-exact
  set membership is fragile in general; the radius-based filtering in
  `frontier_explorer.keep_off_blacklist` is what actually does the work.
