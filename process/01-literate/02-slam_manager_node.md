---
version: "1.3"
generated: "2026-12-13"
---

# The SLAM Manager — persisting the map at the right moment

`slam_manager_node.py` has one job that sounds trivial and turns out to be
subtle: **make sure the map slam_toolbox builds actually survives the process
exiting.** It does not do any mapping itself — slam_toolbox does that. It
watches `/map`, announces status, and drives slam_toolbox's serialization
services so that a pose graph (and, optionally, a legacy PNG/YAML map) lands on
disk. The subtlety is entirely about *timing*: an earlier version saved the map
after the event loop had already stopped, and the save silently never happened
(issue I01). Fixing that is why this is a **lifecycle node** rather than a plain
one.

## Background: what "serialize the pose graph" actually saves

slam_toolbox is a **pose-graph SLAM** system, and knowing that explains why this
node saves *two different things*. In pose-graph SLAM the map is not primarily an
image — it is a graph whose nodes are robot poses and whose edges are constraints
between them (odometry, and scan-to-scan matches). As the robot revisits a place,
a loop-closure edge is added and the whole graph is re-optimized (a sparse
nonlinear least-squares solve), which retroactively straightens drift across
every pose at once. The occupancy grid you see on `/map` is a *rendering* of that
graph, regenerated from the optimized poses and their scans.

That is why "save the map" here means **serialize the pose graph**
(`SerializePoseGraph`): the graph is the source of truth and can be reloaded to
*continue* mapping or to relocalize. The optional legacy PGM/YAML export
(now written by the node itself, see below) is the flattened image — convenient for tools that only understand
occupancy grids, but lossy: you cannot resume SLAM from a PNG. The node saves the
graph first and treats the image as a disposable derivative, which is exactly the
right priority.

## Why a lifecycle node

A ROS 2 `LifecycleNode` has explicit `configure → activate → … → shutdown`
transitions with callbacks you can hook. That structure is what lets us run a
*synchronous* final save during `on_shutdown`, before the node's entities are
destroyed. A plain `Node` has no such hook; you are left firing an async service
call from `main()`'s cleanup after `spin()` has returned — at which point nothing
is spinning to deliver the response, so the callback never runs and the map is
lost.

```mermaid
stateDiagram-v2
    [*] --> Unconfigured
    Unconfigured --> Inactive: on_configure
    Inactive --> Active: on_activate
    Active --> Finalized: on_shutdown
    Inactive --> Unconfigured: on_cleanup
    note right of Active
        subscribed to /map
        first map triggers async save
    end note
    note right of Finalized
        synchronous final save
        BEFORE entities destroyed
    end note
```

## Configuration: wiring up subscriptions and clients

`on_configure` creates everything the node talks through: a subscription to
`/map`, a lifecycle publisher for status, two service clients into
slam_toolbox (serialize and deserialize the pose graph), and one service of its
own, `/dome_nav/save_map`, so that another node can ask for a save.

```python
def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
    self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.on_map, 10)
    self.status_pub = self.create_lifecycle_publisher(
        String, "/dome_nav/slam_status", 10
    )
    self.serialize_client = self.create_client(
        SerializePoseGraph, "/slam_toolbox/serialize_map"
    )
    self.deserialize_client = self.create_client(
        DeserializePoseGraph, "/slam_toolbox/deserialize_map"
    )
    self.save_service = self.create_service(
        Trigger, SAVE_MAP_SERVICE, self.on_save_request
    )
    return TransitionCallbackReturn.SUCCESS
```

The persistence path is a ROS parameter (`map_persist_path`), defaulting under
`DOME_HOME` via the `dome_home()` helper from `utils.py`. A second parameter,
`export_legacy_map`, decides whether we also emit the older PGM/YAML format that
some tools still expect. The node no longer asks slam_toolbox for that file
(its `save_map` service is gone from this node); it writes the files itself from
the newest `/map` it has seen (below).

## The save state machine

Three things trigger a save. Two use *different* mechanisms for a deliberate
reason, and the third (a service call) shares the first one's.

**First map received → async save.** The moment the first `/map` arrives we know
slam_toolbox is genuinely mapping, so we kick off a non-blocking save. Blocking
here would stall the executor for no benefit — there is plenty of time before
shutdown.

```python
def on_map(self, msg: OccupancyGrid):
    first_map = self.latest_map is None
    self.latest_map = msg
    if first_map:
        self.get_logger().debug("Map received — slam_toolbox is mapping.")
    status = String()
    status.data = "mapping"
    self.status_pub.publish(status)
    if first_map:
        self.save_map_async()
```

Every `/map` message is also kept in `latest_map`, which is what the legacy
export writes. The same slot doubles as the "has a map arrived" flag that used
to be the boolean `map_ready`.

**A `Trigger` request → async save.** `/dome_nav/save_map` lets a caller such as
the explorer at session end ask for a save now. `on_save_request` refuses with
`no map yet` when nothing has arrived, and otherwise starts the same async save.
The reply says only whether the save *started*; how it ended is reported by the
`map_saved` or `map_save_failed` event.

**Shutdown → synchronous save.** At shutdown we cannot afford "fire and hope."
We spin the future to completion right here, inside the transition callback,
while the executor is still alive:

```python
def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
    if self.latest_map is not None:
        self.save_map_sync()
    self.destroy_entities()
    return TransitionCallbackReturn.SUCCESS
```

The two save methods share their setup (`prepare_save`, `serialize_request`) and
differ only in how they await the result — `add_done_callback` versus
`spin_until_future_complete`:

```python
def save_map_async(self) -> bool:
    if not self.prepare_save():
        return False
    future = self.serialize_client.call_async(self.serialize_request())
    future.add_done_callback(self.on_save_done)
    return True

def save_map_sync(self):
    self.ensure_map_dir()
    if not self.serialize_client.service_is_ready():
        self.emit_save_failed("slam_toolbox already stopped; no save at shutdown")
        return
    future = self.serialize_client.call_async(self.serialize_request())
    rclpy.spin_until_future_complete(
        self, future, timeout_sec=SHUTDOWN_SAVE_TIMEOUT_S
    )
    self.on_save_done(future)
```

The two no longer share `prepare_save`. The async one still waits up to 5 s for
the service. **The shutdown one does not wait at all**: when a launch stops the
whole stack, slam_toolbox is usually gone already, and waiting got this node
force-killed with nothing logged (I30). If the service is not ready it emits
`map_save_failed` at once. If it is, the call gets `SHUTDOWN_SAVE_TIMEOUT_S`
(2 s), chosen to finish well inside the roughly 3 s between the launcher's
SIGINT and its force-kill.

Both funnel into `on_save_done`, which — on success — optionally writes the
legacy map files. That export is a plain function call now, not a chained async
service call: `write_latest_map` takes the newest `/map`, wraps it in a `MapGrid`
and hands it to `write_map_files` (`map_files.py`), which writes
`<path>.pgm` and `<path>.yaml` the way Nav2's `map_saver_cli` would.

```mermaid
flowchart TD
    A["/map first arrives"] --> B["save_map_async"]
    S["on_shutdown"] --> C["save_map_sync<br/>(spin to completion)"]
    B --> D["serialize pose graph"]
    C --> D
    T["/dome_nav/save_map"] --> B
    D --> E["on_save_done"]
    E -->|export_legacy_map| F["write_latest_map<br/>(map_files.write_map_files)"]
```

## Map events (F38)

Each outcome that matters for persistence is now an **event**, emitted
through the shared `EventEmitter` (`X09-explore_events.md`). It goes to a
`slam-<date>-<map>.jsonl` telemetry file, one log line, and
`/dome_nav/events`, where `event_announcer` speaks it.

| Event | When | Level |
|---|---|---|
| `map_fresh` | no saved posegraph for this name | INFO |
| `map_loaded` | deserialize succeeded | INFO |
| `map_load_failed` | service missing or no result | ERROR |
| `map_saved` | serialize succeeded | INFO |
| `map_save_failed` | service missing or no result | ERROR |

The two failure kinds go through `emit_load_failed` / `emit_save_failed`,
which carry a `reason`. `map_name` is the persist path's basename.

The events publisher is a **plain publisher, not a lifecycle one**: the final
save runs inside `on_shutdown`, where a lifecycle publisher would already be
inactive. After SIGTERM the context may be gone too; `EventPublisher` then
skips the publish, and the row still reaches telemetry and the log.

Startup chatter ("Configured", "Map received") is at DEBUG.

### Why the node writes the map files itself

`map_saver_cli` waits about 2 s for a `/map` message and gives up, and
slam_toolbox publishes one only every 10 s (the `map_files.py` docstring). The
node already holds the latest map, so it writes the picture and its yaml
directly, in `map_saver_cli`'s trinary mode: free, occupied and unknown become
three grey values, and the rows are written in reverse because the picture's
first row is the map's highest y.

## The unusual `main`

Because this is a lifecycle node driven without an external lifecycle manager,
`main()` walks the transitions itself. It also handles SIGINT and SIGTERM itself,
and that is the point of the function:

```python
def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop_requested.set())
    node = SlamManagerNode()
    node.trigger_configure()
    node.trigger_activate()
    try:
        while not stop_requested.is_set():
            rclpy.spin_once(node, timeout_sec=STOP_POLL_S)
        node.trigger_shutdown()
    finally:
        node.telemetry.close()
        node.destroy_node()
        rclpy.shutdown()
```

- **rclpy's own handlers are switched off.** They shut the context down on a
  signal, which finalized the lifecycle node *before* `on_shutdown` ran, so the
  final save was never made. The docstring in the source says so.
- **A flag, not an exception.** The handlers only set an event. The loop
  notices within `STOP_POLL_S` (0.5 s), then `trigger_shutdown()` runs the save
  with the context still alive.
- **No `ExternalShutdownException` branch now**, since nothing shuts the context
  down behind the node's back; the earlier defensive `try/except` around
  `trigger_shutdown` went with it, so an exception there now reaches the
  `finally` block and propagates after cleanup.

## Observations and possible improvements

- **Only the *first* map triggers an async save.** Between that first save and
  shutdown, the map keeps growing but is not re-serialized. The synchronous
  shutdown save is what captures the final, complete map — so a hard `kill -9`
  (which skips `on_shutdown`) would leave only the near-empty first-map snapshot.
  A periodic checkpoint save (every N seconds while mapping) would bound the loss.
- **`destroy_entities` forgets the serialize client.** It nulls `map_sub`,
  `status_pub`, `deserialize_client` and `save_service`, but not `serialize_client`. Harmless at
  process exit, but inconsistent, and would matter under a real cleanup/reconfigure
  cycle.
- **The shutdown save has a 2-second budget.** If serialization takes longer,
  `spin_until_future_complete` returns and `on_save_done` runs against a future
  with no result: reported as `map_save_failed`, but the map is still lost. A
  large pose graph could hit this, and the budget is tied to the launcher's
  roughly 3 s grace, which the code can only assume.
- **No lifecycle manager.** Driving transitions from `main()` is fine for a
  standalone node, but it means this node cannot participate in a coordinated
  Nav2-style bringup where a `lifecycle_manager` sequences everything together.
