# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~8 KB / 150 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Pick up here (2026-11-30, evening) — F39 tests run; sim launch fix pushed

**First, on the VM:** pull, `colcon build --packages-select dome_nav`, then
rerun `bl dome_nav sim_nav_full.launch.py --map_name f39sim --world_name multi_room`.

- **Sim launch fix, unconfirmed.** That command aborted on the VM with *"File
  name too long"*: ROS names its log file after the process title, which held
  every launch argument (261 characters). The launch file now sets a short
  title (`chores.md`). **The VM rerun is the check.**
- **F39:** the ROS tests ran on the robot (375 pass; the 4 `manual` tests in
  `test_map_validation.py` need a live stack). Guard check done. Left:
  **TF39.7**, the sim run (markers yellow/red/cyan, `frontiers_remaining`
  non-zero in `ExploreArea` feedback), then close F39.
- **F42 (Nav2 in one container):** code, tests, spec and notes done. TF42.4
  has a partial result (unit alone: one process, 11 components); the full
  stack and the TF42.5 measurement are open.
- **I19 storm:** did not return after the power cycle (`f41demo3`), but
  bursts of 10,000–21,500 packets/s did. F42 is the candidate fix.
- **TF41.8 / TF41.9:** two short runs (`f41demo1`, `f41demo3`) are in the
  task file. `f41demo3` has the first jump, clearance-caused in replay. Both
  stay open until a full-length run.
- **Unfiled:** `f41demo1` goal 5 declared stuck 0.06 m from its goal; goal 6,
  robot did not move for 20.8 s. `f41demo3` ended in a *"Start occupied"*
  wedge (I17 / F29).

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `process/02-doc/design-survey.md` (decisions §7);
`design-pass1-scorer.md` is the staged proposal (stage A plus the timeout fix
→ F41; the rest on hold).

**Next, in order:**

1. **TF39.7** on the VM, as above; then close F39.
2. **F42 on the robot:** TF42.4 with the full stack, then TF42.5 with the
   `sar` log from I19. Keep or revert.
3. **F41 full-length run** (sim, then robot); `tools/explore_report.py` and
   `tools/explore_replay.py` on the result (TF41.8, TF41.9).
4. **Skeleton probe on saved grids (no robot):** 12 grids are in
   `~/.dome/slam_maps/*.pgm` on the robot; some may be early snapshots (I18).
   Does the place graph give clean doors and rooms (`design-survey.md` §6)?
5. **Survey bag (needs the robot), for the camera:** one teleoperated run
   through a room and a doorway: lidar, `/oak/depth` (`camera.depth` on), TF,
   `/map`; check `/oak/camera_info`. **If the camera can't check the floor,
   pass 2 and the depth layer are dropped.**
6. **Exploration-failure bag:** `--options "d sl n e vo"`, nudge first (I17);
   record `/tf /tf_static /odom /scan /map /plan /local_costmap/costmap
   /cmd_vel /cmd_vel_smoothed /navigate_to_pose/_action/status
   /explore/markers /explore/status /dome_nav/events` into `~/bags/<name>`.
7. **F40** (`--unit` → `--options`): approved, not started.
8. **I19** wifi test (commands in its issue file), then **I18**, **I16**.

**Found, not yet filed:**

- `w_novelty` in `EXPLORER_PARAMS` does nothing: `use_novelty_scoring` is off.
- Goals keep returning to the same hard frontier.
- The failure dump still advises resuming through `/intent`.
- No staleness check on cached `/map` and costmaps.
- `better_launch` leaves every argument in the process title; other launch
  files with long argument lists could hit the same limit.
- `bl <launch file> --help` crashes; launch files need a terminal (TF42.4).

**Open:** the builder stretches F35's "primitives only" scope; settle it when
the first survey feature is filed. `tunable_parameters.md` not audited against
F39. Three chores from the old critique are in `chores.md`.

**Watch out:** Mac runs need `--continue-on-collection-errors`. `uv` and `ruff`
are on the Mac's PATH (CLAUDE.md says `uv` is not installed). Cross-machine
CLI checks need `ros2 node list --no-daemon --spin-time 10`.

### Decisions pending

- **I17:** bring the obstacle layer back, or keep the teleop-nudge workaround.
- **Spec open decisions 1, 2, 5, 6:**
  - the VM as nav's remote host
  - where `slam_manager` (and so the maps) runs
  - saving the map on `EXPLORED_DONE`
  - the `nav` map name as a launch argument
- **F36:** how `nav2` picks the nav-mode config, as an argument or a second
  unit. Decide at I13.

### Next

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
- **F10:** T06/T07 live verify, parked behind the start-wedge (F29).
- **F15:** T05 live verify.
- **F36:** robot + VM run; TF36.3 blocked on I13.
- **F39:** ROS-free algorithm interface; code done and tested, TF39.7 open.
- **F40:** `--unit` → `--options`; approved, not started.
- **F41:** measure exploration, timeout ceiling; code done 2026-11-30
  (TF41.0–.7, 372 pass). TF41.8 (A3 on new runs) and TF41.9 (live) open.
- **F42:** Nav2 composed in one process; code done, TF42.4–.5 (live) open.

### Deferred (`process/03-features/deferred/`)

- **F37:** low obstacles from OAK-D depth (local costmap only). The lidar
  can't see below about 0.1 m; caused the `n2302` wedge. Worth reviving.
- **F29:** BackUp escape, the start-wedge cure. Probe script:
  `scratchpad/count_footprint_points.py` (R=0.17, min_points=6).
- **F26, F28, F30, F32.**

### Known nav tuning

- **Planner:** the real configs use SmacPlanner2D and sim uses NavFn.
- **MPPI CPU on the real robot is high.** Try `batch_size` 1000 → 500 and
  20 → 10 Hz.

### Open issues

- **I13:** the real-robot Nav2 and SLAM params aren't migrated to Kilted.
- **I16:** the `.pgm`/`.yaml` map export fails on some runs (intermittent).
- **I17:** a phantom obstacle under a stopped robot never clears.
- **I18 (low):** the map isn't saved on shutdown.
- **I19 (low):** the Pi becomes unreachable during split runs.
- **I14** works live (2026-11-24). **I15** (clean stop mid-session) still
  needs a live check. Both are in `closed/`.
