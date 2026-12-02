# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Pick up here (2026-12-02, late) — run `f41full3-3` blocked; telemetry design filed

- **Run `f41full3-3`** (barrier removed): 11 goals, 7 reached, 4 stuck, ended
  `NO_TARGETS_BLOCKED` after 360 s. Still no full-length run. Detail:
  `TF41-results.md` and `TF42-results.md`.
- **Two stalls with nothing in the way** (goals 4 and 11). Goal 11 started
  0.20 m from a mapped wall: `xy_goal_tolerance` 0.5 m let goal 10 count as
  reached there. Start-in-inflation suspected (`notes.md` *Bug 2*), not
  confirmed. Goal 4 is unexplained.
- **The ending is not explained by the frontier filters:** 8 large clusters
  still passed them. Suspected: candidates dropped as lethal in the global
  costmap, which telemetry does not record (I20 updated).
- **F42:** loopback bursts came back mid-run with one ACK timeout; load was
  lower. Keep or revert still open.
- **`dome_vision` F72 closed** (tests pass), **uncommitted there**.
- **Telemetry design settled** (`dome_telemetry/process/02-doc/design-telemetry.md`):
  central library, YAML and analyzer `domelog` in `dome_telemetry`; six
  stages. Stage 1 filed as `dome_telemetry` F04 and F43 here, **both
  waiting for "go"**; first step is agreeing the output prototypes.
  Uncommitted in `dome_telemetry` and `dome2`.
- **This file is over its 6 KB budget** until the "found" list is filed.
- **Stale literate docs:** `06`, `07`, `08`, `09`, `13`, `X14`, `X06`,
  `X08`, `X10`, `X11`, `X12`; `path_distance.py` has none.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `process/02-doc/design-survey.md` (decisions §7);
`design-pass1-scorer.md` is the staged proposal.

**Next, in order:**

1. **Diagnostic bag run on the robot** (decided 2026-12-02): `--options
   "d sl n e vo"`, the exploration-failure bag (`notes.md` *Exploration
   control*) plus `/global_costmap/costmap`, Nav2 at `info` (how to pass the
   log level through `dome2` is unchecked). TF30.11's `use_path_distance`
   run waits for it.
2. **Room probe, next test** (`scratchpad/room_probe/`): measure width wall
   to wall (it reads short; two small false doors remain), then a complete
   multi-room map from a run's decision file (`.pgm` grids are useless, I18).
3. **File F44 (B2, metre cost)** with the minimum-distance guard; add the
   guard to F30. Clearance causes the jumps; `min_frontier_dist` must apply
   to the inset goal first.
4. **F40**, then the **I19** wifi test, **I18**, **I16**.

### Process kit

- **Done, uncommitted in `~/j3`:** status tables, results folder, lighter
  `/checkpoint` and `/start`, Fable tier.
- **Agreed, not done:** `uv`-neutral `/checkpoint` and ruff hook; `verify/`
  folder; `ruff.toml` here; rules for investigations, cross-repo work and
  one-line issues; deselect `manual` tests; move TF26 to `deferred/`.
- **Set aside:** tighter `process.md` (`scratchpad/process-tight.md`); a kit
  sync script (11 sibling repos behind; three have local kit edits).

### Found, not yet filed

- `f41demo1`: goal 5 declared stuck 0.06 m from its goal; goal 6, robot did
  not move for 20.8 s.
- `f41demo3` ended in a *"Start occupied"* wedge (I17 / F29).
- `w_novelty` in `EXPLORER_PARAMS` does nothing: `use_novelty_scoring` is off.
- Goals keep returning to the same hard frontier.
- The failure dump still advises resuming through `/intent`.
- No staleness check on cached `/map` and costmaps.
- `better_launch` leaves every argument in the process title; other launch
  files with long argument lists could hit the same limit.
- `bl <launch file> --help` crashes; launch files need a terminal (TF42.4).
- `session_end` written three times in `f41full3-3`, with ticks after the
  first.
- Costmap-rejected goal candidates are logged at debug only, not in telemetry.
- `/oak/camera_info` does not describe the depth image.
- The camera detector must accept stripes plus missing readings (patterned
  brick, `design-survey.md` §6).

### Decisions pending

- **Scope and audits:** the builder stretches F35's "primitives only" scope; settle it when
  the first survey feature is filed. `tunable_parameters.md` not audited against
  F39. Three chores from the old critique are in `chores.md`.
- **I17:** bring the obstacle layer back, or keep the teleop-nudge workaround.
- **Spec open decisions 1, 2, 5, 6:**
  - the VM as nav's remote host
  - where `slam_manager` (and so the maps) runs
  - saving the map on `EXPLORED_DONE`
  - the `nav` map name as a launch argument
- **F36:** how `nav2` picks the nav-mode config, as an argument or a second
  unit. Decide at I13.

### Later

- **TF36.5:** re-run on the robot, then retire `robot_explore.launch.py`.
  List the deletions for approval first. The `f38demo` run used units on the
  robot only, so check whether it counts.
- **I13:** migrate the real-robot Nav2 params to Kilted, then rebuild the
  SLAM params from upstream. This gates the `localization` unit and nav mode.
- **Action-ACK timeouts:** check they're gone on the 8-vCPU dev VM.
- **`FootprintApproach`:** set back to `enabled: true` in the explore
  sim/real Nav2 params. It was disabled for diagnostics.
- **TF15 T05:** live verify novelty scoring, on vs off.
- **Wall standoff:** retest on the real robot with the local
  `cost_scaling_factor` changed 5.0 → 3.0.

### Cross-repo

- **`dome_semantic` F33 Phase A:** T07 is next, a fake `/oak/detections_3d`
  producer for sim. T08–T10 haven't started.
- **`dome_mission` go-to-label:** not yet live-verified.

### Open features (`process/03-features/notdone/`)

- **F05:** rosbag integration test, not started. Also covers the F27/F31
  heuristic gap.
- **F09:** T04 live smoke test.
- **F30:** path distance for frontier goals (stage B1). Code and tests done
  (411 pass), flag off. TF30.11 (live) open.
- **F10:** T06/T07 live verify, parked behind the start-wedge (F29).
- **F15:** T05 live verify.
- **F36:** robot + VM run; TF36.3 blocked on I13.
- **F40:** `--unit` → `--options`; approved, not started.
- **F41:** measure exploration, timeout ceiling. Code done. TF41.8 (A3 on
  new runs) and TF41.9 (live) open; four runs filed, none full-length.
- **F43:** `domelog` plug-in (report, filters, replay) for `dome_telemetry` F04.
  Filed 2026-12-02, **not approved**; prototypes to settle first. Design:
  `dome_telemetry/process/02-doc/design-telemetry.md`.
- **F42:** Nav2 composed in one process. Works with the full stack after the
  `enable_stamped_cmd_vel` fix (`chores.md`). TF42.5 has two runs; the
  second had bursts mid-run. **Keep or revert: not decided.**

### Deferred (`process/03-features/deferred/`)

- **F37:** low obstacles from OAK-D depth (local costmap only). The lidar
  can't see below about 0.1 m; caused the `n2302` wedge. Worth reviving.
- **F29:** BackUp escape, the start-wedge cure. Probe script:
  `scratchpad/count_footprint_points.py` (R=0.17, min_points=6); not in the
  robot's checkout.
- **F26, F28, F32.**

### Open issues

- **I13:** the real-robot Nav2 and SLAM params aren't migrated to Kilted.
- **I16:** the `.pgm`/`.yaml` map export fails on some runs (intermittent).
- **I17:** a phantom obstacle under a stopped robot never clears.
- **I18 (low):** the map isn't saved on shutdown.
- **I19 (low):** the Pi becomes unreachable during split runs (packet
  bursts). F42 is the candidate fix.
- **I20 (medium):** a session ends `NO_TARGETS_BLOCKED` with `frontiers_remaining` 0.
  Theory: only clusters below `min_frontier_size` were left. Unverified.
- **I14** works live (2026-11-24). **I15** (clean stop mid-session) still
  needs a live check. Both are in `closed/`.
