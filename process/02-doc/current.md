# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Pick up here (2026-12-01, late) — F72 measured; process kit being revised

- **Camera:** extended disparity is the robot default (`dome_vision`
  TF72.2–TF72.4 done, **uncommitted there**; TF72.5 tests open). Minimum
  depth about 0.2 m. No mount change. The patterned brick shows only as
  stripes at every range, so the detector must accept stripes plus missing
  readings. Results: `design-survey.md` §6.
- **Process kit, done:** task files open with a `## Status` table and
  results live in `process/04-tasks/results/`; `/checkpoint` reads the style
  guide only for code; `/start` skips what the hook printed; Fable tier
  added. Copied to `~/j3`, **uncommitted there**.
- **Process kit, agreed but not done:** `uv`-neutral `/checkpoint` and ruff
  hook; `verify/` folder for features awaiting a live check; `ruff.toml`
  here; rules for investigations, cross-repo work and one-line issues;
  deselect `manual` tests in `setup.cfg`; move TF26 to `deferred/`.
- **Set aside:** tighter `process.md` (`scratchpad/process-tight.md`); a kit
  sync script (11 sibling repos are behind; `dome_vision`, `dome_control`
  and `dome_voice` have local kit edits to read first).
- **This file is over its 6 KB budget** until the "found" list below is
  filed as issues.
- **`/oak/camera_info` does not describe the depth image** (not filed).
- **Room probe passed its first test:** two small false doors remain, and
  the width measure reads short.
- **Still no full-length run:** `f41full2` wedged at a low barrier.
- **Clearance causes the jumps** (supports B2 / F43, not filed). B2 and F30
  first need `min_frontier_dist` applied to the inset goal.
- **Stale literate docs:** `06`, `07`, `08`, `09`, `13`, `X14`, `X06`,
  `X08`, `X10`, `X11`, `X12`; `path_distance.py` has none.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `process/02-doc/design-survey.md` (decisions §7);
`design-pass1-scorer.md` is the staged proposal (stage A plus the timeout fix
→ F41; the rest on hold).

**Next, in order:**

1. **`dome_vision` TF72.5:** write F72's tests, then close it.
2. **Full-length robot run, low barrier moved away:** closes TF41.8 and
   TF41.9, is F42's second data point (TF42.5), and gives the probe a fuller
   map. Repeat with `use_path_distance` on for TF30.11.
3. **Room probe, next test** (`scratchpad/room_probe/`): measure width wall
   to wall, then run on a complete map with several rooms. Take the map from
   the run's decision file; the saved `.pgm` grids are useless (I18).
4. **File F43 (B2, metre cost)** with the minimum-distance guard; add the
   guard to F30.
5. **Exploration-failure bag** (recipe in `notes.md` *Exploration control*).
6. **F40**, then the **I19** wifi test (commands in its issue file), **I18**,
   **I16**.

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
  new runs) and TF41.9 (live) open; three runs filed, none full-length.
- **F42:** Nav2 composed in one process. Works with the full stack after the
  `enable_stamped_cmd_vel` fix (`chores.md`); loopback bursts only at
  startup. TF42.5 has one run. **Keep or revert: not decided.**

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
