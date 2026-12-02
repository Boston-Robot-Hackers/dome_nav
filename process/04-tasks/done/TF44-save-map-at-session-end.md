# TF44 Save the map at session end and on shutdown (F44)

**Date Created:** 2026-12-02

## Status

| Step | Title | Status |
|---|---|---|
| TF44.0 | Reproduce I18 | done (2026-12-02) |
| TF44.1 | Shutdown save | done (2026-12-02) |
| TF44.2 | `/dome_nav/save_map` service | done (2026-12-02) |
| TF44.3 | Explorer saves at session end | done (2026-12-02) |
| TF44.4 | Tests | done (2026-12-02) |
| TF44.5 | Spec and notes | done (2026-12-02) |
| TF44.6 | Live check on the robot | done (2026-12-02); shutdown save failed, see I30 |

## TF44.0 — Reproduce I18

**Description**: On `ROS_DOMAIN_ID=77`, run `slam_manager_node` beside a
stand-in for `slam_toolbox` (the three services and `/map` at 1 Hz), then
stop the manager with a signal and count the saves the stand-in received.

**Test**: none; a reproduction.

### Result 2026-12-02

| | Saves before stop | Saves after stop | Error |
|---|---|---|---|
| Old code, SIGINT | 1 | 1 | *Unable to start transition 7 from current state (12, 'shuttingdown')* |
| Old code, SIGTERM | 1 | 1 | the same |
| New code, SIGINT | 1 | 2 | none |
| New code, SIGTERM | 1 | 2 | none |

## TF44.1 — Shutdown save

**Description**: `main()` initialises rclpy without its signal handlers,
sets a flag on SIGINT or SIGTERM, spins in steps of `STOP_POLL_S` until the
flag is set, then calls `trigger_shutdown()` and only then shuts rclpy down.

**Test will check**: rclpy is initialised with `SignalHandlerOptions.NO`;
after a SIGTERM the node's shutdown runs before the context's; the node is
destroyed.

## TF44.2 — `/dome_nav/save_map` service

**Description**: A `std_srvs/Trigger` service, created in `on_configure`.
Before the first map it refuses with *"no map yet"*. Otherwise it starts a
save and says whether it could.

**Test will check**: the service exists after configure; refused before the
first map; a save is started when a map is ready; the reply reports a
missing `serialize_map` service.

### Result 2026-12-02 (isolated domain)

`ros2 service call /dome_nav/save_map std_srvs/srv/Trigger` raised the
stand-in's save count from 1 to 2; stopping the node raised it to 3.

## TF44.3 — Explorer saves at session end

**Description**: `stop_exploring` calls the service after writing
`session_end`. If the service is not available it logs a warning.

**Test will check**: a session end makes one service call; with the service
absent, no call and a warning.

## TF44.4 — Tests

**Description**: The tests named above, in `test/test_slam_manager.py` and
`test/test_explorer_manager_node.py`. `test_main_shutdown.py` no longer
covers `slam_manager_node`, whose stop path changed.

### Result 2026-12-02

- The new `main()` test fails on the old code.
- `python3 -m pytest test/ -m "not manual"`: 425 passed.
- The 5 `manual` tests in `test_map_validation.py` need a live stack; 4 fail
  without one (existing chore).

## TF44.5 — Spec and notes

**Description**: `spec.md` *Map persistence*, the interface list and open
decision 5; `notes.md` *Map persistence details*.

## TF44.6 — Live check on the robot

**Description**: F44's *How to Demo* with the real `slam_toolbox`. It can
ride on the next robot run.

**Test**: manual; record the result here.

### Result 2026-12-02 (robot, `f45run1`)

- **Session-end save: works.** `map_saved` 0.1 s after `session_end`; the
  map files took that time.
- **Manual save:** not tried.
- **Shutdown save: did not land.** The launcher stops `slam_toolbox` three
  seconds before `slam_manager`. Filed as I30.
- No *"Unable to start transition 7"* error from `slam_manager`.
