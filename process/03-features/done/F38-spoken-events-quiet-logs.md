# F38 — Spoken events, quiet logs, one telemetry convention

**Priority**: High

**Date Created:** 2026-11-24

**Done:** yes

**Tasks File Created:** yes

**Tests Written:** yes

**Test Passing:** yes

**Description**: When following the robot during exploration, you should be
able to tell what it is doing by ear and from a short log. Today the logs are
mostly noise, the robot says nothing, and the telemetry files under
`~/.dome/telemetry/` don't share a naming scheme or format.

## Scope

### 1. One event path

Each important event is emitted **once**, through one call, and goes to three
places:

- **Telemetry:** one JSON line, as today, plus a wall-clock `stamp`.
- **Log:** one INFO line in plain words.
- **Topic:** `/dome_nav/events` (`std_msgs/String`, carrying the same JSON
  row) for anything that wants to listen, speech included.

Anything that isn't an important event drops to DEBUG.

### 2. The important events

| Event | Spoken (example) |
|---|---|
| `session_start` | "Exploring, map n2402." |
| `goal_sent` | "Goal 3, two point one meters." |
| `goal_result` reached | "Goal 3 reached." |
| `goal_result` failed | "Goal 3 failed, timeout." |
| `goal_result` stuck | "Goal 3, I'm stuck." |
| `blacklist_cleared` | "Retrying blocked frontiers." |
| `wedged` | "Wedged, no reachable frontiers." |
| `no_frontier` (first in a streak only) | "No frontiers, waiting." |
| `session_end` | "Exploration done, 5 of 6 goals." / "Stopped." |
| `map_loaded` / `map_fresh` (slam_manager) | "Loaded map n2402." / "New map." |
| `map_saved` / `map_save_failed` (slam_manager) | "Map saved." / "Map save failed." |
| `map_load_failed` (slam_manager) | "Map load failed. Starting fresh." |

Repeated `no_frontier` ticks stay in telemetry but are neither spoken nor
logged at INFO.

*Stuck* is a `goal_result` with `status: "stuck"`, not a separate event, so
each goal still has exactly one result row. `session_end` gains an `outcome`
field (`EXPLORED_DONE`, `STOPPED`, `NO_TARGETS_BLOCKED`); a cancel used to
record the default `EXPLORED_DONE`.

### 3. Speech

**Speech lives in dome_nav**, in an optional node, `event_announcer`. It
subscribes to `/dome_nav/events`, turns each event into a short phrase and
publishes `/announcement`. `dome_voice`'s `speech_output` already speaks
that topic.

Spoken lines are short. **No rate limiter:** `speech_output` already speaks
one message at a time, in arrival order, and dome_nav emits only about two
events per goal. A "latest wins" limiter would have dropped "Goal N reached"
whenever the next goal followed within a few seconds.

The explorer and slam_manager don't know speech exists. Without
`event_announcer` running, nothing is spoken.

**Prerequisite — move the message.** `/announcement` uses
`dome_control/msg/Announcement.msg` today. Depending on dome_control would
break spec §337 (no direct dome_control interface since F35). It would also
pull in `dome_semantic` through dome_control's own dependencies.

So the message moves to a new message-only package, **`dome_voice_msgs`**.
dome_control, dome_voice and dome_nav all depend on it.

**The move must be atomic.** The topic type changes from
`dome_control/msg/Announcement` to `dome_voice_msgs/msg/Announcement`. Every
publisher and subscriber has to switch in the same build, or they stop
seeing each other. In practice only `dome_control/announcement_contract.py`
imports the message; every other user goes through it.

### 4. Quiet logs

- dome_nav's own nodes log only the events above at INFO.
- The `nav2` unit starts Nav2 at WARN by default; `--log_level info` (or
  `debug`) brings the full output back.
- Per-tick warnings (TF unavailable, Nav2 server not ready) are throttled to
  one every 10 s; per-candidate rejections drop to DEBUG.
- **slam_toolbox stays at INFO:** its upstream `online_async_launch.py` takes
  no log-level argument. It is quiet after startup.

### 5. One telemetry convention

There are three telemetry writers today, each with its own name and format:

| Writer | File | Format |
|---|---|---|
| dome_nav explorer | `e<map><dd-mmm>.json` | JSON lines |
| dome_control telemetry | `telemetryDDMMYY.csv` | CSV |
| dome_telemetry battery | `MM-DD-telemetry` | JSON lines |

**Convention:** `~/.dome/telemetry/<source>-<YYYY-MM-DD>[-<map>][-N].jsonl`.
Every line is JSON with `source`, `event`, `stamp` (ISO wall time) and `ts`
(monotonic seconds), plus fields specific to the event.

This feature writes the convention into `notes.md` and migrates dome_nav's
writer (`explore-2026-11-24-n2402.jsonl`). The other two writers live in
sibling repos and get a chore each there. They are not part of F38.

## How to Demo

**Setup**: robot `d sl n`, VM `e`, plus `speech_output` and dome_nav's
`event_announcer` running. Launch with the default log level.

**Steps**:

1. Send an `ExploreArea` goal.
2. Follow the robot and listen.
3. Afterwards, look at the launch log and `~/.dome/telemetry/`.

**Expected output**:

- The robot announces the start, each goal, reached/failed results and the end.
- The terminal shows roughly one line per event, plus warnings and errors.
- The telemetry file is `explore-<date>-<map>.jsonl` and every line has a
  `stamp`.

## Process Gate

After creating this feature file and the corresponding task file, **stop and
present the plan to the user**. Do not write any code or content until the
user gives explicit approval to proceed.
