# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~8 KB / 150 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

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

### Decisions pending

- Spec open decisions 1, 2, 5, 6: confirm the VM as nav's remote host; where
  `slam_manager` (and so the maps) runs; save the map on `EXPLORED_DONE`;
  `nav` map name as a launch argument.
- F36: how `nav2` picks the nav-mode config (argument vs second unit), at I13.

### Next

0. **Re-run TF36.5 on the robot** (TF10.6 passed 2026-11-23: units placed
   and talking across machines). First run failed on a phantom start
   obstacle (I17): nudge the robot before sending the goal. Then retire
   `robot_explore.launch.py` (list deletions for approval first).
1. **I13** — migrate the real Nav2 params to Kilted
   (`nav2_params_real.yaml`, `nav2_params_localization_real.yaml`,
   `nav2_params_explore_real_mini.yaml`). Then rebuild the SLAM params from
   Kilted upstream, re-adding only measured deltas. This gates the `localization`
   unit and nav mode (F36 TF36.3).
2. **Live-verify the Nav2 action-ACK timeouts are gone** on the 8-vCPU dev
   VM (M4 Pro host, 2026-08-21). The old 1-core VM was the suspected cause.
3. **Restore `FootprintApproach` `enabled: true`** in
   `nav2_params_explore_sim.yaml` and `nav2_params_explore_real.yaml`. It was
   disabled for diagnostics.
4. TF15 T05 — live verify, novelty scoring on vs off.
5. Real-robot retest of wall standoff (local `cost_scaling_factor` 5.0→3.0).

### Cross-repo (lives in siblings)

- **F33 semantic exploration, Phase A** is in `dome_semantic`, records
  included. T01–T04 and T06 are done. **T07 is next**: a fake
  `/oak/detections_3d` producer for sim. T08–T10 have not started.
- **Go-to-label** (nav mode) lives in `dome_mission`. It has not been live-verified
  there yet.

### Open features (`process/03-features/notdone/`)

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

### Known-but-unfixed nav tuning

- Planner choice unsettled: real configs use SmacPlanner2D, sim uses NavFn.
- Real-robot MPPI CPU is high; candidates are `batch_size` 1000→500 and
  freq 20→10 Hz.
- Real robot: explore runs but **stalls when started wedged near an
  obstacle** (F29, deferred).

### Open issues

- **I13** real-robot Nav2 params not migrated to Kilted; the SLAM params
  copy is out of step too. See `process/05-issues/open/I13-*.md`.
- **I16** the `.pgm`/`.yaml` map export fails (`map_saver_cli`: "Failed to
  spin map subscription"); only the posegraph is saved.
- **I18** map not saved on shutdown — only the first-map save survives.
- **I19** Pi unreachable for minutes during split runs; wifi test planned.
- **I17** a phantom obstacle under a stopped robot never clears (global
  costmap is static-only). **Decision needed:** obstacle layer back, or keep
  the teleop-nudge workaround.

Fixed 2026-11-23, live re-run pending: **I14** (START_OCCUPIED blacklisted
every goal; wedge reported EXPLORED_DONE) and **I15** (traceback on stop
during a session) — both in `closed/`.
