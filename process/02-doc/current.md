# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Pick up here (2026-12-04) — F46 and F30 closed; path distance is the robot's default

- **Try the slam fix on the robot (I33).** slam added a scan only about every
  0.9 m, so the map froze after short moves and a run ended early. Now 0.3 m
  and heading 0.0; watch the Pi's CPU and the EKF. New map name: `f11c`.
- **I32, the user's idea:** drive up to an opening and look in, even if the
  robot can't fit, and record places too narrow to visit. Needs a feature.
- **F46 closed.** Gate passed on `thu08` and `thu11`, with caveats
  (`TF46-results.md`, *TF46.5 the stage R gate*). Nav2 values settled
  and pinned by test.
- **F30 closed.** `use_path_distance` is on in `EXPLORER_PARAMS`. Run
  `fri01`: 11 of 13 reached, no goal in an unknown cell, none stuck,
  `EXPLORED_DONE`. The sim run was waived.
- **`fri01`'s 2 aborts were a leg below the lidar,** as in `thu11`.
  Clear the floor and record a bag before a run; F37 is the cure.
- **Old bags, maps and ROS logs deleted** (`history.md`). Bags cited in
  the docs no longer exist, except `f36replay_keep` and `f37replay_run6`.
- **Map names taken:** `survey1`, `survey2`, `thu08`, `thu11`, `fri01`,
  `f11`, `f11b`. A reused name resumes the old map.
- **Stale literate docs:** `02`, `04`, `06`–`09`, `11`, `13`, `X05`, `X06`,
  `X08`, `X10`–`X12`, `X14`; `path_distance.py` and `snapshot_record.py`
  have none.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `process/02-doc/design-survey.md` (decisions §7).

**Next, in order** (none has a "go" yet):

1. **F37:** low obstacles from OAK-D depth. Every abort in the last two
   runs was something below the lidar. Deferred; needs reviving. The
   depth recordings (`survey1`, `survey2`) are deleted: record again if
   the findings in `design-survey.md` are not enough.
2. **Room probe** (`scratchpad/room_probe/`).
3. **B2's metre cost;** F40; I19 and I16.
4. **Worth a look on the ground:** `fri01`'s clusters 14 and 15, at
   (4.40, 2.54) and (-1.49, 3.75), left unmapped and furthest from
   anything reachable. Owner's coverage estimate was 85%.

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
- **F10:** T06/T07 live verify, parked behind the start-wedge (F29).
- **F15:** T05 live verify.
- **F36:** robot + VM run; TF36.3 blocked on I13.
- **F40:** `--unit` → `--options`; approved, not started.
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
- **I32:** openings are never looked into. **I33:** frozen map after short
  moves; config fixed, "don't end on a stale map" still open. Keep the
  `f11b` telemetry on the VM for both.
- **I14** works live (2026-11-24). **I15** (clean stop mid-session) still
  needs a live check. Both are in `closed/`.
