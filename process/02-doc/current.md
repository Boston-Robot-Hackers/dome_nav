# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Pick up here (2026-12-03, evening) — run `thu11` clean; F46's gate not yet called

- **Run `thu11`:** 14 goals, 11 reached, 3 aborted, none stuck; ended
  `EXPLORED_DONE` on its own, about 90% mapped. The collision monitor
  never acted. Detail: `TF46-results.md`, *Run `thu11`*.
- **Its 3 aborts were cables and a chair wheel,** below the lidar. Clear
  the floor before a run; F37 is the cure.
- **In for that run:** the monitor's footprint a 0.14 m circle (TF46.16,
  the cure for `thu10`'s freeze beside a wall), the clearance floor
  measured exactly (TF46.17), plans further from walls (TF46.18).
- **Decided (owner):** not freezing matters more than passing narrow
  gaps; the robot may keep well off walls.
- **Path distance has never run live:** `ros2 param set` does nothing
  (`notes.md`, *Exploration control*).
- **Map names `thu1`–`thu11` are taken;** a reused name resumes the old map.
- **Stale literate docs:** `02`, `04`, `06`–`09`, `11`, `13`, `X05`, `X06`,
  `X08`, `X10`–`X12`, `X14`; `path_distance.py` and `snapshot_record.py`
  have none.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `process/02-doc/design-survey.md` (decisions §7).

**Next, in order** (none has a "go" yet):

1. **Close-wall test (TF46.16):** robot placed 1 to 2 cm from a wall,
   send the explore goal, see it drive away. `thu11` began 20 cm off.
2. **Decide F46's gate** (TF46.5): `thu08` and `thu11` are the pair.
3. **Path distance at launch:** needs a "go" to add it to
   `EXPLORER_PARAMS`, then its own run (TF46.15, TF30.11). Agree first
   whether `no_path` is a settled refusal.
4. **Compare `thu11`'s plan costs with `thu08`'s** (TF46.18).
5. **Then:** F37; room probe (`scratchpad/room_probe/`); B2's metre
   cost; F40; I19 and I16.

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
- **Stage R is F46: built, gate not called.** TF46.5's two runs are
  `thu08` and `thu11`; TF46.16's wall test is open. See *Pick up here*.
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
- **I20 (medium):** a session ends `NO_TARGETS_BLOCKED` with usable
  frontiers left. In `thu08` the cause was the clearance floor (TF46.14);
  `thu11` ended `EXPLORED_DONE`. Ready to close.
- **I21 (medium):** the robot does not move for a whole goal, nothing in
  the way. Causes in `TF46-results.md`; issue file not updated. **I22 (low):** a goal declared stuck 0.06 m from its target.
- **I24 (medium):** goals keep returning to the same hard frontier.
- **I25 (low):** the failure dump names `/intent`.
- **I14** works live (2026-11-24). **I15** (clean stop mid-session) still
  needs a live check. Both are in `closed/`.
