# TF38 Spoken events, quiet logs, one telemetry convention — Feature F38

**Date Created:** 2026-11-24

## Status

| Step | Title | Status |
|---|---|---|
| TF38.0 | Telemetry convention in notes.md | done |
| TF38.1 | Migrate dome_nav's telemetry writer | done |
| TF38.2 | Single event emitter | done |
| TF38.3 | slam_manager map events | done |
| TF38.4 | Demote chatty INFO lines | done |
| TF38.5 | Launch log level | done |
| TF38.6 | Move `Announcement.msg` to `dome_voice_msgs` (cross-repo) | done |
| TF38.7 | `event_announcer` node (dome_nav) | done |
| TF38.8 | Test-writing pass | done |
| TF38.9 | Live verify | done |

## TF38.0 — Telemetry convention in notes.md

**Description**: Write the `~/.dome/telemetry/` convention into
`process/02-doc/notes.md`: the file name pattern and the required fields
(`source`, `event`, `stamp`, `ts`). Add one chore each to `dome_control` and
`dome_telemetry` to migrate their writers.

**Test**: none, documentation only.

## TF38.1 — Migrate dome_nav's telemetry writer

**Description**: Change `explore_telemetry.py` so files are named
`explore-<YYYY-MM-DD>[-<map>][-N].jsonl` and every row carries `source` and
`stamp`. This replaces the F17 name.

**Test**: update `test/test_telemetry.py` for the filename, collision suffixes
and required fields.

## TF38.2 — Single event emitter

**Description**: Add `explore_events.py`: `emit(event, **fields)` writes the
telemetry row, logs one plain-words INFO line and publishes JSON on
`/dome_nav/events`. Route every `telemetry.write` call in
`explorer_manager_node.py` through it. Stuck stays a `goal_result` status;
`session_end` gains `outcome`. Log/publish only the first `no_frontier` in a
streak.

**Test**: unit tests with fake writer, logger and publisher. Each event goes
to all three; repeated `no_frontier` goes to telemetry only.

## TF38.3 — slam_manager map events

**Description**: Emit `map_loaded`, `map_fresh`, `map_saved` and
`map_save_failed` from `slam_manager_node.py` through the same emitter.

**Test**: unit test that the save and load paths emit the right event.

## TF38.4 — Demote chatty INFO lines

**Description**: Move the remaining INFO calls in our nodes that aren't events
to DEBUG, including the exhaustion report and the "ready" and "configured"
lines.

**Test**: a grep-style test that `get_logger().info` is used only inside the
emitter.

## TF38.5 — Launch log level

**Description**: Add a `log_level` launch argument (default `warn`) to the
`nav2` unit, passed to upstream `navigation_launch.py`'s `log_level`.
slam_toolbox's upstream launch has no such argument, so it stays at INFO.
dome_nav nodes stay at INFO.

**Test**: unit test that the unit builders pass the argument through.

## TF38.6 — Move `Announcement.msg` to `dome_voice_msgs` (cross-repo)

**Description**: Create the `dome_voice_msgs` package (ament_cmake, rosidl)
holding `Announcement.msg`, unchanged. Remove the message from dome_control.
Switch every user in one change:

- dome_control: `announcement_contract.py`, `speech_api.py`,
  `behavior_manager_node.py`, `intent_api.py`, `test_announcement_contract.py`,
  `docs/topics.txt`, `docs/scene.txt`, `package.xml`, `CMakeLists.txt`.
- dome_voice: `speech_output_node.py`, `voice_input_node.py`, `package.xml`.

Rebuild all three packages together. Record a chore in dome_control and
dome_voice pointing here.

**Test**: the existing dome_control and dome_voice suites pass, and
`ros2 topic info /announcement` shows one type, `dome_voice_msgs/msg/Announcement`.

**Result (2026-11-24):** only `announcement_contract.py` imports the message,
so the code change is one line. dome_control 217/217 pass; dome_voice
139/142 with the same 3 `test_voice_input_node` failures as before the change.
The `ros2 topic info` check is part of TF38.9.

## TF38.7 — `event_announcer` node (dome_nav)

**Description**: Add `dome_nav/event_announcer_node.py`. It subscribes to
`/dome_nav/events`, maps each event to the phrase in F38's table and
publishes `/announcement` at `PRIORITY_STATUS` with `source="dome_nav"`.

No rate limiter (see F38 *Speech*). Keep the phrase table a plain function,
free of ROS. Add
`dome_voice_msgs` to `package.xml`, a console entry point and an optional
launch unit.

**Test**: unit tests for every phrase-table entry, unknown events (ignored)
and the node's published `Announcement`.

## TF38.8 — Test-writing pass

**Description**: Review that TF38.1–TF38.7 tests cover every event in the F38
table, then run the whole suite.

**Test**: `python3 -m pytest test/` passes.

## TF38.9 — Live verify

**Description**: Run the F38 demo on the robot: hear the events, check the log
is short and the new telemetry file name is used.

**Test**: manual; record the result here.

### Result (2026-11-24): pass

The whole stack ran on the robot, not split with the VM: `bl dome2
robot.launch.py --options "d sl n e vo vi" --map_name f38demo` plus `bl dome_nav
robot.launch.py --unit announcer`.

- **Speech:** pass. The start, each goal and its result, the wedge and the end
  were all heard. Before the run, a fake `map_saved` event was also spoken.
- **Log:** pass. About one line per event, plus warnings.
- **Telemetry:** pass. The files are `explore-2026-11-24-f38demo.jsonl` (38
  rows) and `slam-2026-11-24-f38demo.jsonl` (2 rows). Every row has a `stamp`.

### Run notes (not F38 defects)

- **Goals:** 17 sent in about 6 minutes and 4 reached. 10 hit the fixed 25 s
  goal timeout, 2 were aborted, and goals 15–17 got stuck.
- **I14 live:** after 3 stuck goals the explorer reported `wedged` and ended
  with `NO_TARGETS_BLOCKED`. The robot was close to an obstacle but not
  touching it.
- **I18 again:** the only map save was about 11 s after launch.
- **Load:** the Pi's load average was 6.7 on 4 cores. `explorer_manager` used
  39% CPU and `dome_vision_ros` 38%.
