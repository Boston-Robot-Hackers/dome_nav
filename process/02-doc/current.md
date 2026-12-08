# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Status when we left off (2026-12-08) — F47 deferred; F48 (rooms and doors) filed, plan awaiting approval

- **F48 filed, not approved:** the map builder, rooms and doors from a saved
  map. The spec and CLAUDE.md now allow offline map products. TF48.0 done;
  TF48.1 (agree the output by hand, on `base3`) is the first open step.
- **The door rule works on six of seven maps of this floor:** a narrow place
  whose cut splits the floor into two parts of 4 m² or more. Scratch code:
  `scratchpad/room_probe/rooms_cut.py`. The user confirmed the split.
- **F47 deferred by the user** (reasons in the feature file). `look_pass`
  now defaults to **off** everywhere.
- **Robot runs `base2` (looks on), `base3`, `base4`** are in
  `TF47-results.md`: 11 looks cost 300 s for about 2 m². Pi CPU about 30%
  busy (I33).
- **The VM still has a hand edit:** `"look_pass": False` in its
  `EXPLORER_PARAMS`. Pull and rebuild there, and drop the line.
- **`base1` is not a baseline** (looks on) and its map is smeared.
- **Four `manual` tests fail unless the slam stack is running**
  (`test_map_validation.py`). Run `python3 -m pytest test/ -m "not manual"`.
- **Bags:** `base2`–`base4`, `f36replay_keep`, `f37replay_run6`,
  `tf08_frontiers`. No depth recording exists.
- **Map names taken:** `survey1`, `survey2`, `thu08`, `thu11`, `fri01`,
  `f11`, `f112`, `f11b`–`f11f`, `f14`, `kitchen`, `test1`, `base1`–`base4`;
  in sim `tf477on`, `tf477on2`, `tf477off2`. A reused name resumes the old
  map.
- **Stale literate docs:** `02`, `04`, `06`–`09`, `11`, `13`, `X05`–`X08`,
  `X10`–`X12`, `X14`; `path_distance.py`, `snapshot_record.py`,
  `look_pass.py` and `look_points.py` have none.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `process/02-doc/design-survey.md` (decisions §7).

### Next

**Approved to start: nothing.** Grouped by what each item waits on, not
by priority; the rank file decides order across repos.

**Ready, not approved**

- **TF48.1:** a hand-made rooms-and-doors file and picture for `base3`.
- **TF48.2:** where a passage is cut (`base2` cuts at the other end).
- **F49, to be filed:** "no goals left" ends a run only if a scan was added
  since the last move (I33 item 3). First step: how the node learns a scan
  was added. `/map` is published only every 10 s.
- **TF41.8:** replay `thu11`, `fri01` and `base2`–`base4`; file B2's metre
  cost or drop it. The replay skips look goals.

**Waiting on something**

- **TF48.3–TF48.6** (on TF48.1 and TF48.2): modules, command, limits, tests.
- **F37, to be revived** (deferred; needs a decision): record depth by
  hand, then the detector shared with the builder, then the local costmap
  layer.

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
- **Rank file:** reword I33, drop F47, add F48 and F49, rank F37.
  Proposed, not applied.
- **`min_goal_dist_m` up or `xy_goal_tolerance` down:** tuning, after F49.
- **Frontier markers:** draw unusable frontiers in another colour? Every
  run ends with 7 to 9 unreachable clusters drawn as if usable.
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

- **F48:** map builder, rooms and doors; **not approved**.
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

- **F47:** look at narrow openings. TF47.0–TF47.3 and TF47.7 are in the
  code, untested; `look_pass` off. The pick takes 2 to 3 s and the robot
  stands 5 to 10 s before each look, cause not found.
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
  map" still open (F49).
- **I14** works live (2026-11-24). **I15** (clean stop mid-session) still
  needs a live check. Both are in `closed/`.
