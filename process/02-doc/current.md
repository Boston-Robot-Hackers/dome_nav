# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Pick up here (2026-12-02, late) — run `f41full3-3` blocked; telemetry design filed

- **Run `f41full3-3`** (barrier removed): 11 goals, 7 reached, 4 stuck, ended
  `NO_TARGETS_BLOCKED` after 360 s. Still no full-length run. Detail:
  `TF41-results.md` and `TF42-results.md`.
- **Two stalls with nothing in the way** (I21): goal 11 started 0.20 m from
  a mapped wall, start-in-inflation suspected; goal 4 is unexplained.
- **The ending is not explained by the frontier filters** (I20).
- **Maps are now saved** at every session end and at shutdown (F44, closes
  I18). On the robot (`f45run1`) the session-end save works; **the
  shutdown save does not land (I30).**
- **F42:** loopback bursts came back mid-run with one ACK timeout; load was
  lower. Keep or revert still open.
- **`dome_vision` F72 closed** and committed there (`3e139a2`).
- **Telemetry design settled** (`dome_telemetry/process/02-doc/design-telemetry.md`).
  Stage 1 is `dome_telemetry` F04 and F43 here, **both waiting for "go"**;
  first step is agreeing the output prototypes.
- **Stale literate docs:** `06`–`09`, `13`, `X06`, `X08`, `X10`–`X12`,
  `X14`; `path_distance.py` has none.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `process/02-doc/design-survey.md` (decisions §7);
`design-pass1-scorer.md` is the staged proposal.

**Next, in order:**

1. **Diagnostic bag run on the robot** (decided 2026-12-02): `--options
   "d sl n e vo"`, the exploration-failure bag (`notes.md` *Exploration
   control*) plus `/global_costmap/costmap`, Nav2 at `info` (how to pass the
   log level through `dome2` is unchecked). TF30.11's `use_path_distance`
   run waits for it.
2. **Room probe, next test** (`scratchpad/room_probe/`): width wall to wall
   (reads short; two false doors remain), then a complete multi-room map
   from a run's decision file.
3. **Scorer order revised** (`design-pass1-scorer.md`, decision 7,
   confirmed): record why runs end (A4, filed as F45), then finish a run
   (stage R), then B2 (metre cost, minimum distance on the inset goal).
4. **F40**, then the **I19** wifi test and **I16**.

### Process kit

- **Done, uncommitted in `~/j3`:** status tables, results folder, Fable tier.
- **Agreed, not done:** `uv`-neutral `/checkpoint` and ruff hook; `verify/`
  folder; `ruff.toml`; rules for investigations, cross-repo work, one-line
  issues; deselect `manual` tests; TF26 to `deferred/`.
- **Set aside:** tighter `process.md`; a kit sync script (11 repos behind).

### Decisions pending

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

- **F05:** rosbag integration test, not started.
- **F09:** T04 live smoke test.
- **F30:** path distance for frontier goals (stage B1). Code and tests done
  (411 pass), flag off. TF30.11 (live) open.
- **F10:** T06/T07 live verify, parked behind the start-wedge (F29).
- **F15:** T05 live verify.
- **F36:** robot + VM run; TF36.3 blocked on I13.
- **F40:** `--unit` → `--options`; approved, not started.
- **F41:** measure exploration, timeout ceiling. Code done. TF41.8 (A3 on
  new runs) and TF41.9 (live) open; four runs filed, none full-length.
- **F43:** `domelog` plug-in for `dome_telemetry` F04; **not approved**.
- **Stage R is next** (not filed). Run `f45run1` (`TF45-results.md`):
  ended start-occupied, robot's cell inscribed in the global costmap but
  free in the local one; and a 22 s stall with `/cmd_vel` at zero (I21).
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
- **I30 (low):** the shutdown map save loses to the launch's stop order.
- **I19 (low):** the Pi becomes unreachable during split runs (packet
  bursts). F42 is the candidate fix.
- **I20 (medium):** a session ends `NO_TARGETS_BLOCKED` with usable
  frontiers left. Suspected: costmap-rejected candidates, not recorded.
- **I21 (medium):** the robot does not move for a whole goal, nothing in
  the way. **I22 (low):** a goal declared stuck 0.06 m from its target.
- **I24 (medium):** goals keep returning to the same hard frontier.
- **I25 (low):** the failure dump names `/intent`.
- **I14** works live (2026-11-24). **I15** (clean stop mid-session) still
  needs a live check. Both are in `closed/`.
