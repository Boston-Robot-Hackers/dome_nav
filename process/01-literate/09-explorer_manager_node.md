---
version: "2.6"
generated: "2026-12-13"
---

# The Exploration Session Manager — `explorer_manager_node.py`

This is the orchestrator: the ROS node that runs an autonomous exploration
session from "start" to "done." It does not detect frontiers or score goals —
that is the pluggable algorithm's job (`frontier_algorithm.py`, via the
`ExploreAlgorithm` protocol). What this node owns is *everything around* the
decision: the tick loop, sending goals to Nav2, watching for stuck or timed-out
goals, blacklisting bad goals, knowing when to give up, writing telemetry, and —
a recurring theme — being frugal with the Raspberry Pi's CPU.

It is the largest file in the package because it is where all the messy real-world
concerns live. The reward for concentrating them here is that the algorithm and
the pure functions stay clean.

## The big picture

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> EXPL: ExploreArea goal
    EXPL --> EXPL: tick picks + sends goals
    EXPL --> DONE: frontiers exhausted / patience out
    EXPL --> IDLE: goal cancel / wedged
    DONE --> EXPL: ExploreArea goal
    note right of EXPL
        1 Hz tick:
        grid + TF subscriptions live
        one active goal at a time
        watchdogs: stuck + timeout
    end note
```

The node is a small state machine (`IDLE` / `EXPL` / `DONE`) driven by a
1 Hz timer and by the **`ExploreArea` action** (F35). It used to subscribe
`/intent` directly; now dome_mission owns `/intent` and calls this action, so the
explorer is a reusable navigation primitive that knows nothing about intents.

## Triggering a session — the `ExploreArea` action

A session is one action goal. The goal's `map_name` names the SLAM map (empty
keeps the current one); the result `outcome` mirrors the internal
`GoalDecision` (`EXPLORED_DONE` / `STOPPED` / `NO_TARGETS_BLOCKED`); feedback
carries `frontiers_remaining`, `explored_area_m2`, and the `current_goal`.
`frontiers_remaining` comes from the algorithm's optional `frontier_count`
hook, and is 0 for an algorithm without one.

The subtlety is that exploration is *timer-driven*, not a blocking loop, yet an
action `execute_callback` must block until the result is ready. The node
reconciles this with a `MultiThreadedExecutor` and a single
`ReentrantCallbackGroup` shared by the timer and the action server: the execute
callback blocks in its own thread — publishing feedback and watching for a
cancel — while the 1 Hz `explore_tick` runs concurrently and advances the state
machine. When the tick declares the session over it sets `session_outcome` and
flips the state; the execute loop observes `state != "EXPL"`, calls
`goal_handle.succeed()`, and returns the outcome. A cancel request maps to
`STOPPED`.

```python
def execute_explore(self, goal_handle):
    self.active_goal_handle = goal_handle
    self.start_session(goal_handle.request.map_name)
    try:
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.session_outcome = ExploreArea.Result.STOPPED
                self.stop_exploring("IDLE")
                goal_handle.canceled()
                return ExploreArea.Result(outcome=ExploreArea.Result.STOPPED)
            if self.state != "EXPL":        # the tick ended the session
                goal_handle.succeed()
                return ExploreArea.Result(outcome=self.session_outcome)
            goal_handle.publish_feedback(self.explore_feedback())
            time.sleep(0.5)
        self.abort_at_shutdown(goal_handle)  # rclpy.ok() went false
        return ExploreArea.Result(outcome=self.session_outcome)
    finally:
        self.active_goal_handle = None       # lets the next goal be accepted
```

**Shutdown is the awkward exit** (I15). On SIGTERM or Ctrl-C, rclpy's signal
handler shuts the context down *before* this loop notices. A plain
`goal_handle.abort()` then fails: its status broadcast needs the dead context
and raises `RCLError`, which printed a traceback on every stop mid-session.

Simply not aborting doesn't help — rclpy aborts any goal left active itself,
and hits the same error. The way out is an ordering detail inside rclpy:
`_update_state` marks the goal terminal *before* broadcasting. So
`abort_at_shutdown` calls `abort()` and catches only `RCLError`; the goal is
already aborted locally, rclpy has nothing left to do, and the stop is clean.

```python
def abort_at_shutdown(self, goal_handle):
    try:
        goal_handle.abort()
    except RCLError:
        self.get_logger().debug(
            "ExploreArea goal aborted at shutdown; status not broadcast."
        )
```

Session *start* is factored into `start_session(map_name)` — reset counters,
start the TF listener and grid subscriptions, flip to `EXPL` — so the same logic serves the action and unit tests
without a live graph.

## The CPU-frugality theme

Three design decisions exist purely to keep an *idle* node from burning the
Pi's CPU, and they shape the control flow:

1. **Grid subscriptions exist only during a session.** Standing subscriptions
   to `/map`, `/global_costmap/costmap` and `/local_costmap/costmap` deserialize
   every update even while idle — 10–20% CPU. `start_session` calls
   `start_grids`; `stop_exploring` calls `stop_grids`. Callbacks just cache the
   latest message (`latest_map`, `latest_global_costmap`, ...).
2. **The TF listener runs only while exploring.** `/tf` at ~40 Hz costs ~8% CPU
   to deserialize for a pose we only need at 1 Hz. `start_tf`/`stop_tf` create
   and tear it down around a session.
3. **The map array is passed uncopied.** A per-tick `list()` of the whole grid
   is pure waste when every consumer only reads it.

```python
def start_grids(self):
    if self.map_sub is not None:
        return
    self.map_sub = self.create_subscription(
        OccupancyGrid, "/map", self.on_map, qos_profile=self.map_qos)
    # ... same for the global and local costmaps
```

`map_qos` deliberately matches the latched publishers (`KEEP_LAST`, `RELIABLE`,
`TRANSIENT_LOCAL`) — otherwise a late subscriber would never receive the last
grid.

> **History (I01):** the grids were once fetched on demand with
> `wait_for_message`, creating and destroying a subscription per read. That
> raced the executor's own wait-set rebuild, so it was replaced by these
> session-scoped standing subscriptions. Subscriptions are created once per
> session, never per read.

## Choosing an algorithm at runtime

The node is algorithm-agnostic. A registry maps a param string to a class, and
tests can inject any `ExploreAlgorithm` directly through the constructor:

```python
ALGORITHM_REGISTRY = {"frontier": FrontierAlgorithm, "hello": HelloWorldAlgorithm}

if algorithm is not None:
    self.algorithm = algorithm
else:
    chosen = self.get_parameter("explore_algorithm").value
    if chosen not in ALGORITHM_REGISTRY:
        chosen = DEFAULT_ALGORITHM      # warn + fall back
    self.algorithm = ALGORITHM_REGISTRY[chosen]()
tuning_cls = getattr(self.algorithm, "tuning_cls", None)
if tuning_cls is not None:      # node declares the algorithm's params
    self.algorithm.apply_params(declare_dataclass_params(self, tuning_cls))
```

The node declares the shared params, then the algorithm's `tuning_cls` fields.
It never names an algorithm's field. Markers work the same way: the node turns
the `marker_spec` hook's plain points into a stamped `MarkerArray`.
 That is how `min_frontier_size` gets to be settable from YAML
without the node ever naming it.

## The tick loop

`explore_tick` fires at 1 Hz and is the spine of the whole node. Its structure
encodes an important rule: **only one goal is active at a time, and the next goal
is only chosen when the current one finishes** (reached, aborted, timed out, or
abandoned).

```python
def explore_tick(self):
    self.publish_status(self.state)
    self.publish_markers()
    if not self.tick_lock.acquire(blocking=False):
        return                                   # the previous tick is still running
    try:
        self.advance_session()
    finally:
        self.tick_lock.release()

def advance_session(self):
    if self.state != "EXPL":
        return
    if self.start_xy is None:
        self.start_xy = self.robot_xy_in_map()   # deferred capture, see below
    if self.has_active_goal:
        self.check_stuck()
        if self.has_active_goal:
            self.check_goal_timeout()
        return
    if self.waiting_for_fresh_map():
        return
    # No active goal → refresh the explored-area figure and pick one.
    self.explored_area_m2 = self.known_area_m2(self.latest_map)
    self.find_and_send_goal()
```

Status and markers are still published on every tick, but the work is wrapped in
a **non-blocking lock**. A tick slower than the 1 Hz timer used to overlap
itself in the reentrant callback group and end a session several times (I29);
now a tick that finds the previous one still running simply returns. The old
`paused_on_failure` flag, never set, is gone.

### Holding a goal back for a fresh map

After Nav2 aborts with `START_OCCUPIED`, the costmap frees the robot's own cells
only when a new `/map` arrives. `begin_fresh_map_wait` notes the map count at the
abort and emits a `start_occupied_wait` warning; `waiting_for_fresh_map` then
holds the next goal until a *newer* map has arrived and has had
`FRESH_MAP_SETTLE_S` (3 s) to be taken in, or `FRESH_MAP_WAIT_MAX_S` (15 s) have
passed, whichever is first. `on_map` counts maps (`map_seq`) and stamps their
arrival to make this possible.

Two details reward a second look. `start_xy` is captured on the first tick where
TF resolves, *not* when the session starts — at start time the freshly created TF
buffer is still empty. And `find_and_send_goal` reads the cached `latest_map` /
`latest_global_costmap`; if no map has arrived yet it emits a telemetry-only
`no_frontier` (`no_map`) and waits.

## Picking a goal, defensively

`find_and_send_goal` asks the algorithm for a goal but does not trust it blindly.
A candidate can be geometrically valid yet still be a goal Nav2 will reject — the
SLAM `/map` can extend past the global costmap (`worldToMap` failure), or the
candidate can land on a lethal/inscribed costmap cell. So the node loops up to
`MAX_GOAL_ATTEMPTS`, re-asking with rejected candidates folded into a per-tick
`rejected` set so the algorithm offers a different one next:

```python
for _ in range(self.MAX_GOAL_ATTEMPTS):
    ctx = ExploreContext(map_data=map_data, map_info=info, robot_xy=robot_xy,
        blacklist=self.blacklist | rejected, start_xy=self.start_xy, params=self.params)
    decision = self.algorithm.next_goal(ctx)
    if decision.outcome is not GoalOutcome.NEW_GOAL:
        break
    candidate = decision.xy
    if not self.goal_within_costmap_bounds(candidate):
        rejected.add(candidate); continue
    if self.goal_is_lethal(candidate):
        rejected.add(candidate); continue
    goal_xy = candidate
    break
```

The `rejected` set is per-tick on purpose: a costmap that grows or clears between
ticks should re-evaluate those candidates fresh rather than permanently condemn
them (that is what the persistent `blacklist` is for). If the loop yields a goal,
send it. Otherwise the outcome decides: `EXPLORED_DONE` ends the session;
anything else debounces through `handle_no_target`, which is also told whether
the blocked decision was *settled*.

Each candidate the node drops is recorded by `note_rejected` (its position, why
— `outside_costmap` or `lethal` — and its costmap cost) in `last_rejected`. That
list rides on the `goal_sent` and `no_frontier` rows, so a run can be read
afterwards for why nothing was chosen.

## Knowing when to stop

Three independent mechanisms decide the session is over, each guarding a
different failure mode:

**Patience (blocked, not done).** If the algorithm keeps returning "blocked" for
`NO_TARGET_PATIENCE` (14) consecutive ticks, the node gives up. What it does
first depends on whether the decision was *settled*:

```python
if self.no_target_count >= self.NO_TARGET_PATIENCE:
    if is_settled:
        self.end_session(robot_xy, ExploreArea.Result.EXPLORED_DONE)
        return
    if not self.blacklist_cleared_once:
        self.blacklist.clear()
        self.blacklist_cleared_once = True
        self.no_target_count = 0
        return
    self.end_session(robot_xy, ExploreArea.Result.NO_TARGETS_BLOCKED)
```

- **Settled:** every frontier left is one the explorer will never send, so the
  map is as explored as it will get and the outcome is `EXPLORED_DONE`.
- **Not settled:** the blacklist is cleared *once*, in case the growing map
  reopened stale entries, and the node retries. If it still has nothing, the
  state is `DONE` but the outcome is `NO_TARGETS_BLOCKED`, not `EXPLORED_DONE`:
  the map was not exhausted, only filtered out.

`end_session` is the shared tail: dump the exhaustion report, set
`session_outcome`, `stop_exploring("DONE")`. The first tick of a streak and the
tick its patience runs out on each write a costmap snapshot (below).

**Wedge detection.** If the robot suffers `WEDGED_STUCK_LIMIT` (3) consecutive
failures *from the same pose*, no amount of goal reselection will help — the
robot physically cannot move — so it stops cleanly rather than thrashing. Two
kinds of failure feed the streak: a goal abandoned for no progress, and a plan
that Nav2 rejects with `START_OCCUPIED` (see the goal lifecycle below).

```python
def note_stuck(self, robot_xy):
    same_pose = (self.stuck_streak_xy is not None
                 and dist(robot_xy, self.stuck_streak_xy) <= self.STUCK_MOVE_EPS)
    self.stuck_streak = self.stuck_streak + 1 if same_pose else 1
    self.stuck_streak_xy = robot_xy
    if self.stuck_streak < self.WEDGED_STUCK_LIMIT:
        return
    ...   # emit "wedged" (ERROR), dump the exhaustion report
    self.session_outcome = ExploreArea.Result.NO_TARGETS_BLOCKED
    self.stop_exploring("IDLE")
```

Not every wedge stops the session at once: a `START_OCCUPIED` failure that has
not yet reached the limit goes on to the fresh-map wait above.

Setting `session_outcome` matters: until I14 a wedge left the default
`EXPLORED_DONE`, so a robot that couldn't move told dome_mission the space was
fully explored. "Blocked" is the closest truthful outcome the action offers.

**Genuine exhaustion.** `EXPLORED_DONE` from the algorithm — no frontiers
remain. This is the only path that reports `EXPLORED_DONE` (the default
`session_outcome` set by `reset_session`, then set explicitly here).

## The two watchdogs

While a goal is active, two timers guard against Nav2 getting stuck. Their
thresholds are tuned *relative to Nav2's own behavior*:

- **`check_stuck`** abandons a goal after `STUCK_T_S` (20s) of no progress, where
  "progress" means the distance-to-goal dropped by `STUCK_PROGRESS_EPS` or the
  robot moved `STUCK_MOVE_EPS`. It is set *above* Nav2's 10s progress_checker so
  Nav2's own behavior-tree recovery runs first.
- **`check_goal_timeout`** cancels a goal once it passes its own timeout, to
  break Nav2 BT recovery loops that would otherwise spin forever.

**The timeout is a ceiling that grows with distance** (F41). A fixed 25 s cut
off goals that were still making progress: on the 2026-11-24 run, 8 of 17
goals timed out. `send_nav_goal` now sets the limit per goal:

```python
self.goal_timeout_s = (
    self.GOAL_TIMEOUT_BASE_S + goal_dist / self.GOAL_TIMEOUT_SPEED_MPS
)
```

With a 30 s base and 0.1 m/s, a 2 m goal gets 50 s and a 5 m goal 80 s. The
speed is deliberately slow, so `check_stuck` remains the main way a hopeless
goal ends and the timeout only catches a goal that keeps "progressing"
without arriving. The limit is logged as `timeout_s` on `goal_sent`, and a
timeout's `goal_result` now carries the robot position.

Both funnel into `abandon_active_goal` (a *stuck* abandonment also feeds
`note_stuck`; a timeout does not), which cancels the goal *and* blacklists
it — and blacklisting suppresses the whole `blacklist_radius` neighborhood, so
reselection avoids the wall the robot got stuck against.

```python
def abandon_active_goal(self):
    if self.goal_handle is not None:
        self.goal_handle.cancel_goal_async()
    if self.current_goal_xy is not None:
        self.blacklist.add(self.current_goal_xy)
    self.clear_active_goal()
```

## The goal lifecycle and stale callbacks

Sending a goal is async, so results arrive via callbacks. The critical
correctness concern is **stale callbacks**: a goal the watchdog already canceled
can still deliver a late result, which must not run against `None` state or
against a superseding goal. `on_goal_result` guards against exactly that:

```python
def on_goal_result(self, future, xy):
    if (not self.has_active_goal or xy != self.current_goal_xy
            or self.goal_start_time is None):
        return   # stale — this goal was already superseded/canceled
    ...
```

The success/failure branching also encodes two hard-won lessons:

- **Only failures are blacklisted, never reached goals.** Blacklisting a reached
  goal killed the live frontier cells around each success and ended sessions
  early.
- **Not every failure is the goal's fault** (I14). When Nav2 aborts with
  `ComputePathToPose.Result.START_OCCUPIED` (205), the robot's *own* cell is
  lethal in the global costmap; any goal would fail. Blacklisting the goal
  there burned 25 good frontiers in 25 s on a live run. Such a failure feeds
  the wedge streak instead:

```python
is_start_occupied = self.report_goal_failure(result, xy, robot_xy, status_name, elapsed)
self.write_goal_result(xy, robot_xy, status_name, elapsed)
if not is_start_occupied:
    self.blacklist.add(xy)
else:
    if robot_xy is not None:
        self.note_stuck(robot_xy)
    if self.state == "EXPL":          # not already ended as wedged
        self.begin_fresh_map_wait()
```

### Ending a session once, and saving the map

The tick and the action's cancel path run on different threads and can both
reach `stop_exploring`. It therefore takes a `session_lock`, checks that the
state is still `EXPL` (a second caller returns), and does its whole teardown
inside the lock, so a session started meanwhile waits for it (I29, I34).
`start_session` takes the same lock, and calls the algorithm's `start_session`
hook (chapter 8) after `reset_session`.

The last step of `stop_exploring` is `request_map_save`: it calls slam_manager's
`/dome_nav/save_map` service. The comment gives the reason: the save at
shutdown races slam_toolbox's own exit, so the node asks for the save *while the
stack is still up*. If the service is not ready it logs a warning and carries
on. How the save ended is reported by slam_manager's `map_saved` or
`map_save_failed` event (chapter 2).

```mermaid
sequenceDiagram
    participant T as tick
    participant N as ExplorerManagerNode
    participant Nav2
    T->>N: find_and_send_goal
    N->>Nav2: send_goal_async
    Nav2-->>N: on_goal_accepted
    alt rejected
        N->>N: blacklist + diagnostics
    else accepted
        Nav2-->>N: on_goal_result
        alt SUCCEEDED
            N->>N: reached++, reset stuck streak
        else START_OCCUPIED
            N->>N: failed++, wedge streak, diagnostics
        else other aborted/canceled
            N->>N: failed++, blacklist, diagnostics
        end
    end
```

## Events, telemetry and diagnostics

Every meaningful moment goes through **one call**, `self.events.emit(...)`
(`EventEmitter`, see `X09-explore_events.md`). Each call writes the telemetry
row, and when it carries a **summary** it also logs that line once and
publishes the row on `/dome_nav/events` for `event_announcer` to speak.

| Event | Important? | Level |
|---|---|---|
| `session_start`, `goal_sent`, reached `goal_result` | always | INFO |
| failed/stuck/timeout `goal_result` | always | WARN |
| `wedged` | always | ERROR |
| `no_frontier` (filtered) | **first tick of a streak only** | INFO |
| `no_frontier` (`no_map`, `no_tf`) | never — telemetry only | — |
| `blacklist_cleared`, `session_end` | always | INFO |

A few consequences worth knowing:

- **INFO means "event".** No other INFO call is left in the package; a test
  (`test_info_logging_only_through_the_emitter`) keeps it that way. Chatty
  lines moved to DEBUG, and per-tick warnings (`TF unavailable`, `server not
  ready`) use `throttle_duration_sec=10.0`.
- **One line per goal result.** The failure consequence ("blacklisting", "start
  occupied, not blacklisting") is folded into the `goal_result` summary by
  `write_goal_result`, rather than logged separately.
- **`session_end` carries `outcome`.** `write_session_end` maps
  `session_outcome` to its name via `OUTCOME_NAMES`. Cancel now sets `STOPPED`
  *before* stopping; it used to record the default `EXPLORED_DONE`.

**Decision records.** **Costmap snapshots.** A parameter, `costmap_snapshots`, sets how much of the
map and global costmap are recorded beside the telemetry (`snapshot_record.py`,
which has no chapter of its own yet). The node writes one on a failed or rejected
goal result, at the first and last tick of a no-target streak, and, in mode
`all`, when each goal is sent. `off` writes none. A failed write logs a warning
and the run goes on.

After a goal is accepted for sending, `write_decision`
appends one record to a second file beside the telemetry file: the grid, the
robot position, the blacklist and the algorithm's `decision_record()` result
(`X13-decision_record.md`). A failed write logs a warning and the run goes on;
losing a diagnostic file must not stop the robot.

The algorithm's opaque `telemetry_extra()` still rides on `goal_sent` and
`no_frontier`, so per-goal strategy state (e.g. novelty score) lands on the
goals themselves. On an aborted goal the node still dumps rich failure
diagnostics at WARN, including costmap costs and the algorithm's own
`failure_report`. The `call_hook` helper is the uniform way it invokes any
optional algorithm hook:

```python
def call_hook(self, hook, *args, default=None):
    if hook not in OPTIONAL_HOOKS:
        raise ValueError(f"unknown algorithm hook {hook!r}")
    fn = getattr(self.algorithm, hook, None)
    return fn(*args) if fn is not None else default
```

The name check against `OPTIONAL_HOOKS` (chapter 4) means a misspelt hook name
in the node itself raises at once instead of quietly returning the default.

### The timeout follows the path

A goal's timeout is `GOAL_TIMEOUT_BASE_S` plus travel distance over
`GOAL_TIMEOUT_SPEED_MPS`. Travel distance used to be the straight line to the
goal. `send_nav_goal` now asks the `goal_path_m` hook first, so a goal round a
corner gets time for the whole drive; with no hook, or no path, it falls back to
the straight line. The path length also rides on the `goal_sent` row as `path_m`.

## Observations and possible improvements

- **Two overlapping "stop" vocabularies.** `stop_exploring("IDLE")` (wedged, or
  cancel) vs `stop_exploring("DONE")` (exhausted, patience). A wedged robot
  ending in `IDLE` rather than `DONE` is a subtle choice; `session_outcome` now
  carries the truthful result, but the state names alone under-describe it.
- **No `WEDGED` outcome on the wire.** `NO_TARGETS_BLOCKED` covers both "every
  frontier is unreachable" and "the robot can't move". dome_mission can't tell
  them apart; a dedicated outcome would change the `dome_nav_msgs` interface.
- **Looks are not part of this chapter's loop.** A look goal (chapter 8) goes
  through the same send, watchdog and blacklist path as any other, so a failed
  look is blacklisted and not retried.
- **Stale grids are possible.** The standing subscriptions cache whatever
  arrived last. If SLAM or the costmap stops publishing mid-session, the node
  keeps selecting goals from an old map with no staleness check.
- **`MAX_GOAL_ATTEMPTS` re-runs the full algorithm** (including cluster detection)
  each attempt. For an algorithm as heavy as frontier detection, eight attempts is
  eight full detections in one tick. Returning a *ranked list* of candidates from
  `next_goal` would let the node try alternates without recomputing.
- **Wire-contract cruft.** `no_frontier` / `no_frontier_ticks` are kept as
  telemetry/status keys even though the concept generalized to "no target." The
  comments flag these as pending renames — a migration worth scheduling so the
  wire vocabulary matches the code.
- **Telemetry file is named at construction.** The file takes the launch-time
  `map_name`; an `ExploreArea` goal naming a different map still writes into
  it. Opening the file per session would make one file per map, at the cost of
  more files.
- **Watchdog thresholds are constants tuned to Nav2's defaults.** If Nav2's
  `progress_checker` is reconfigured, `STUCK_T_S`/`GOAL_TIMEOUT_BASE_S` silently fall
  out of their intended ordering. Deriving them from the Nav2 params (or at least
  asserting the ordering) would keep them coupled on purpose rather than by
  coincidence.
