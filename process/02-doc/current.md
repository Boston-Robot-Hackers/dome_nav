# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Status when we left off (2026-12-07) — TF47.7 and the I33 check done; robot baselines are next

- **F47:** TF47.0–TF47.3 done and pushed as work in progress (`7aafc69`);
  TF47.3 checked on the `thu08` record (`TF47-results.md`), tests still to
  write.
- **TF47.7 done** (`TF47-results.md`): in sim one look added 0.56 m² of a
  closet behind a 0.25 m gap. **The robot stopped 0.49 m short of the look
  point**: Nav2's `xy_goal_tolerance` is 0.5 m, sim and real. The user wants
  it right up, and chose not to tune it yet.
- **I33 check done** (in the issue file): the map kept up after the slam
  change. Pi CPU not measured (no `sar` record since 12-02). The evening of
  12-06 had heavy EKF delays and dropped scans, not looked into.
- **`base1` (2026-12-07) is probably not a baseline:** the robot launch
  leaves `look_pass` at its default, on.
- **Clear the floor and record a bag before a run.** Every abort in `thu11`
  and `fri01` was something below the lidar; F37 is the cure.
- **Bags left:** `f36replay_keep`, `f37replay_run6`, `tf08_frontiers`. No
  depth recording exists.
- **Map names taken:** `survey1`, `survey2`, `thu08`, `thu11`, `fri01`,
  `f11`, `f112`, `f11b`–`f11f`, `f14`, `kitchen`, `test1`, `base1`; in sim
  `tf477on`, `tf477on2`, `tf477off2`. A reused name resumes the old map.
- **Explorer parameters have no launch argument** on the robot (the user
  declined one for `look_pass`): edit `EXPLORER_PARAMS` (`launch_units.py`)
  and rebuild where the explorer runs, lately the VM.
- **Stale literate docs:** `02`, `04`, `06`–`09`, `11`, `13`, `X05`, `X06`,
  `X08`, `X10`–`X12`, `X14`; `path_distance.py`, `snapshot_record.py`,
  `look_pass.py` and `look_points.py` have none.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `process/02-doc/design-survey.md` (decisions §7).

### Next

**Approved to start: nothing.** Grouped by what each item waits on, not
by priority; the rank file decides order across repos.

**Ready, not approved**

- **RUN: two baseline runs** on the robot (`base2`, `base3`): add
  `"look_pass": False` to `EXPLORER_PARAMS` by hand, rebuild, and take it
  out afterwards. Run `sar` alongside for the missing CPU figure.
- **F48, to be filed:** "no goals left" ends a run only if a scan was added
  since the last move (I33 item 3). First step: how the node learns a scan
  was added. Note `/map` is published only every 10 s, so goals under 10 s
  apart are picked on the same map.
- **TF47.5, TF47.6, to be changed:** also list edges never looked at (cap,
  no look point, under 5 cells).
- **TF41.8:** replay `thu11` and `fri01`; file B2's metre cost or drop it.

**Waiting on something**

- **TF47.4, to be changed** (on F48): an edge counts as looked at only once
  a scan is added. Also: a look at the robot's own position, and a look the
  costmap check refuses, both count now (`TF47-results.md`, TF47.3).
- **TF47.8** (on the baseline runs): robot runs,
  `look_on_the_way_m` 0 and 1.0.
- **TF47.9, TF47.10** (on the runs): tests and docs; close F47 and F48.
- **F37, to be revived** (deferred; needs a decision): record depth by
  hand, then the detector shared with the builder, then the local costmap
  layer.
- **Builder feature (rooms first)** (on the room probe holding up): file it.

**Any time, no robot:** room probe on a complete map
(`scratchpad/room_probe/`; `fri01` has a `.pgm`).

**Worth a look on the ground:** `fri01`'s clusters 14 and 15, at
(4.40, 2.54) and (-1.49, 3.75), left unmapped.

### Process kit

- **Done, uncommitted in `~/j3`:** status tables, results folder, Fable tier.
- **Agreed, not done:** `uv`-neutral `/checkpoint` and ruff hook; `verify/`
  folder; `ruff.toml`; rules for investigations, cross-repo work, one-line
  issues; deselect `manual` tests; TF26 to `deferred/`.
- **Set aside:** tighter `process.md`; a kit sync script (11 repos behind).

### Decisions pending

- **Survey step 3:** confirm the camera supports pass 2 at its present
  mounting (`design-survey.md` §6).
- **Rank file:** reword I33, add F48 above F47, add the baseline `RUN`,
  rank F37. Proposed, not applied.
- **`min_goal_dist_m` up or `xy_goal_tolerance` down:** tuning, after F48.
  For looks: lower it for all goals, or a tighter goal checker for looks only.
- **Scope:** the builder stretches F35's "primitives only" scope; settle it
  when the first survey feature is filed.
- **Audit:** `tunable_parameters.md` against F39.
- **I17:** bring the obstacle layer back, or keep the teleop-nudge workaround.
- **Spec open decisions 1, 2, 5, 6** (`spec.md`, *Open decisions*).
- **F36:** how `nav2` picks the nav-mode config, as an argument or a second
  unit. Decide at I13.

### Later

- **TF36.5:** re-run on the robot, then retire `robot_explore.launch.py`
  (list the deletions for approval first).
- **I13:** migrate the real-robot Nav2 and SLAM params to Kilted; gates the
  `localization` unit and nav mode.
- **Action-ACK timeouts:** check they're gone on the 8-vCPU dev VM.
- **`FootprintApproach`:** still `enabled: false` in the sim explore
  params (real is `true`); set it back.
- **TF15 T05:** live verify novelty scoring, on vs off.
- **Wall standoff:** retest on the robot with local `cost_scaling_factor` 3.0.

### Cross-repo

- **`dome_vision`:** `/oak/camera_info` does not describe the depth image
  (`design-survey.md` §6). Not filed there.
- **`dome_semantic` F33 Phase A:** T07 is next, a fake `/oak/detections_3d`
  producer for sim. T08–T10 haven't started.
- **`dome_mission` go-to-label:** not yet live-verified.

### Open features (`process/03-features/notdone/`)

- **F47:** look at narrow openings; TF47.3 done; TF47.4 waits on F48.
- **F05:** rosbag integration test, not started.
- **F09:** T04 live smoke test.
- **F10:** T06/T07 live verify, parked behind the start-wedge (F29).
- **F15:** T05 live verify.
- **F36:** robot + VM run; TF36.3 blocked on I13.
- **F41:** measure exploration, timeout ceiling. Code done. TF41.8 (A3 on
  new runs) and TF41.9 (live) open; four runs filed, none full-length.
- **F43:** `domelog` plug-in for `dome_telemetry` F04; **not approved**.
- **F42:** Nav2 composed in one process. Works with the full stack after the
  `enable_stamped_cmd_vel` fix (`chores.md`). TF42.5 has two runs; the
  second had bursts mid-run. **Keep or revert: not decided.**

### Deferred (`process/03-features/deferred/`)

- **F37:** low obstacles from OAK-D depth (local costmap only). The lidar
  can't see below about 0.1 m; caused the `n2302` wedge and `thu11`'s
  three aborts. Worth reviving.
- **F29:** BackUp escape, the start-wedge cure. Probe script:
  `scratchpad/count_footprint_points.py` (R=0.17, min_points=6); not in the
  robot's checkout.
- **F26, F28, F32.**

### Open issues

- **I13:** the real-robot Nav2 and SLAM params aren't migrated to Kilted.
- **I16:** the `.pgm`/`.yaml` map export fails on some runs (intermittent).
- **I17:** a phantom obstacle under a stopped robot never clears.
- **I30 (low):** the shutdown map save loses to the launch's stop order.
  A fix is committed (`8ff33f7`); not confirmed on the robot here.
- **I31 (medium):** the `nav2` unit started on its own often leaves an
  empty container. Workaround: start Nav2 through `dome2`.
- **I19 (low):** the Pi becomes unreachable during split runs (packet
  bursts). F42 is the candidate fix.
- **I22 (low):** a goal declared stuck 0.06 m from its target.
- **I24 (medium):** goals keep returning to the same hard frontier.
- **I25 (low):** the failure dump names `/intent`.
- **I33:** frozen map after short moves; config fixed, "don't end on a stale
  map" still open. Keep the `f11b` and `f11d` telemetry on the VM (F47 uses
  both).
- **I14** works live (2026-11-24). **I15** (clean stop mid-session) still
  needs a live check. Both are in `closed/`.
