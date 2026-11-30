# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~8 KB / 150 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

<<<<<<< HEAD
### Pick up here (2026-11-24)

**F38 is closed** (see `history.md`). The live run showed the fixed 25 s goal
timeout is the main reason goals fail.

**Next:**

1. **Record a rosbag of an exploration run** to see where the algorithm fails.
   The telemetry can't show it: it has no trajectory, no Nav2 abort reason
   and no costmaps.
   - Run everything on the robot with `--options "d sl n e vo"`. Leave out
     `vi`: the Pi's load average was 6.7 on 4 cores last time.
   - Nudge the robot before sending the goal (I17).
   - Check the topic names with `ros2 topic list` first.
   - Record into `~/bags/<name>`: `/tf /tf_static /odom /scan /map /plan
     /local_costmap/costmap /cmd_vel /cmd_vel_smoothed
     /navigate_to_pose/_action/status /explore/markers /explore/status
     /dome_nav/events`. Leave out the global costmap.
   - Replay the bag in RViz and look at each failed goal. Then use sim to
     iterate on fixes.
2. **F39**, `--unit` → `--options`. Approved, not started.

**Not yet filed:**

- The fixed 25 s goal timeout.
- `goal_result.robot_xy` is always `null`.
- `frontiers_remaining` is always 0, because no algorithm implements
  `frontier_count`.
- Goals keep returning to the same hard frontier.
- The failure dump still says "To resume: /intent", which is out of date.
=======
### Pick up here (2026-11-28) — record the survey test bag

**Goal changed this session:** a *hierarchical map* (rooms, doors, all
obstacles), not faster exploration. Eight design notes were consolidated into
two; no feature filed yet:

- `process/02-doc/design-survey.md` — the plan. Three map layers (lidar grid;
  depth obstacles plus where the camera looked; rooms, doors and obstacles),
  two passes (lidar frontiers, then camera coverage room by room), rooms found
  on the finished map. Decisions in its §7; dropped and parked ideas in §9–10.
- `process/02-doc/design-pass1-scorer.md` — the old staged proposal, trimmed.
  Stages B3, C, D on hold.

**Next (needs the robot): one teleoperated bag** through a room and a doorway,
recording lidar, depth, TF and `/map`. No exploration code. Find the depth
topic names first (unverified). Then probe it offline (`design-survey.md` §6):

- does the skeleton give clean doors and rooms;
- what the depth camera sees on the floor, how far, how many false marks;
- how much floor the camera covered.

If the camera can't check the floor, pass 2 and the depth layer are dropped.

**Open from this session:** the builder stretches F35's "primitives only"
scope; settle it when the first feature is filed. `process/02-doc/` was pruned
from 15 files to 7; three chores from the old critique are in `chores.md`.
`tunable_parameters.md` has not been audited against F39.

**Pass 1:** the user answers §9 of `process/02-doc/design-pass1-scorer.md`;
stage A (F40) can run in parallel with the bag test.

**Still first on the VM or dome2: run the F39 ROS tests.** Pull,
`colcon build --packages-select dome_nav`, `/usr/bin/python3 -m pytest test/`
(9 files have never run). Then TF39.7 (sim: markers, `frontiers_remaining`) and
close F39.

**Then I19** wifi test (commands in `process/05-issues/open/I19-*.md`), **then
I18** (map not saved on shutdown; likely I15's SIGTERM ordering). **I16** (grid
export fails) now matters more: the map product needs the grid.

**Found, not yet filed:** the failure dump still advises resuming through
`/intent`; no staleness check on cached `/map` and costmaps.

**Watch out:** Mac runs need `--continue-on-collection-errors`. `uv` and `ruff`
are on this Mac's PATH (CLAUDE.md still says `uv` is not installed).
Cross-machine CLI checks need `ros2 node list --no-daemon --spin-time 10`.
>>>>>>> f39ad8df1318f43d73a3c6b4a1a93d0036dc79b3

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

<<<<<<< HEAD
- **F05:** rosbag integration test, not started. It also covers the F27/F31
  heuristic gap.
- **F09:** T04 live smoke test.
- **F10:** T06/T07 live verify, parked behind the start-wedge (F29).
- **F15:** T05 live verify.
- **F36:** the robot + VM run; TF36.3 is blocked on I13.
- **F39:** see *Pick up here*.

### Deferred (`process/03-features/deferred/`)

- **F37:** low obstacles from OAK-D depth. The lidar can't see below about
  0.1 m.
- **F29:** BackUp escape, the cure for the start-wedge. The probe script for
  reviving it is `scratchpad/count_footprint_points.py`.
- **F26, F28, F30, F32.**
=======
- **F05** rosbag integration test — TF05 written, not started. It also covers
  the F27/F31 heuristic-firing gap (T06).
- **F09** dome_control integration — T04 live smoke pending.
- **F10** exploration — only live verify T06/T07 is open. It is parked behind
  the start-wedge, whose cure F29 is deferred.
- **F15** novelty scoring — code done; T05 live verify pending.
- **F39** ROS-free algorithm interface — code done; TF39.5–.7 open (above).
- **F36** launch units — code done; robot + VM run pending; TF36.3 blocked on
  I13.
- **F38** spoken events, quiet logs, telemetry convention — TF38.0–.8 done
  2026-11-24 (314 pass). **TF38.9 live verify next:** `dome_voice_msgs` on the
  VM, re-source, `speech_output` + `--unit announcer` on the robot.

### Deferred (`process/03-features/deferred/`)

- **F37** low obstacles from OAK-D depth (written 2026-11-23, TF37 exists) —
  the lidar can't see below ~0.1 m; caused the `n2302` wedge. Worth reviving;
  it covers the local costmap only.
- F26 survey-algorithms paper (TF26 exists), F28 reason-tagged exclusion,
  F29 BackUp escape (start-wedge cure), F30 path-distance ranking, F32
  candidate-source abstraction.
- F29 probe artifacts for its revival: `scratchpad/count_footprint_points.py`
  (R=0.17, min_points=6).
>>>>>>> f39ad8df1318f43d73a3c6b4a1a93d0036dc79b3

### Known nav tuning

- **Planner:** the real configs use SmacPlanner2D and sim uses NavFn.
- **MPPI CPU on the real robot is high.** Try `batch_size` 1000 → 500 and
  20 → 10 Hz.

### Open issues

- **I13:** the real-robot Nav2 and SLAM params aren't migrated to Kilted.
- **I16:** the `.pgm`/`.yaml` map export fails; only the posegraph is saved.
- **I17:** a phantom obstacle under a stopped robot never clears.
- **I18 (low):** the map isn't saved on shutdown.
- **I19 (low):** the Pi becomes unreachable during split runs.
- **I14** works live (2026-11-24). **I15** (clean stop mid-session) still
  needs a live check. Both are in `closed/`.
