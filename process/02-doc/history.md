# History

Completed work, newest first. Moved out of `process/02-doc/current.md` when
done (rule in `.claude/process.md`). Git log and the `process/04-tasks/` files
are the source of truth; this is a narrative supplement.

## `02-doc` cleaned up (2026-12-18)

- `tunable_parameters.md` deleted; the full listing cut from
  `nav2-params-vs-upstream.md`; `design-pass1-scorer.md`, `design-survey.md`,
  `notes.md` and `spec.md` brought up to date with F37, F47, F48 and F50.

## I46 and I47 closed (2026-12-17)

- A goal can no longer outlive its cancel (I46), and a failed load no longer
  lets a run overwrite the saved map (I47). One robot run (`thu03`): a stop in
  mid-drive worked.

## I41 closed (2026-12-17)

- `write_config` swaps its file in, in one step, and `dome_home()` has one
  definition, both in `dome_common` (dome2's TF23.3).

## I38 and I42 built; run `i38` (2026-12-15)

- **I38:** each new map, the explorer checks that a path still ends within 0.3 m of
  its goal, and drops it if not. Before ending it stops near usable frontiers it
  cannot enter (`near_frontier_m`), and the ending says how many are left.
  Replayed on `low5` to `low7`: only `low5`'s goal 16 is dropped, 45 s sooner.
- **Run `i38`:** no door was shut, so the route check went untested. Nav2 shut down
  mid-run; filed as I42.
- **I42:** Nav2 is sent every second depth result, thinned, 229 KB to 48 KB a time.
  New `tools/load_log.py`.
- **The backlog was ranked** in dome2's rank file.

## F37 closed: depth marks for low obstacles, on by default (2026-12-15)

- **`dm explore` now has `LOW` on** (dome2's Makefile; `LOW=0` turns it off),
  like `dm slam` and `dm nav2`.
- **Dropped (user):** TF37.5 (the demo was `low7`; the load is in the results)
  and the can-on-its-side run (it marks in replay and in the tests).
- **Known limitation:** a rug's edge is marked; F54, meant to cover it, was
  deferred the same day.

## F37: two robot runs, the post fix, the filter's tests (2026-12-14)

- **`low6` and `low7`** (`results/TF37-results.md`): depth marks for a can and a
  6 cm block, both passed. Depth agrees with the lidar to about 2 % up to 2 m.
- **I39:** goals carry a fixed heading of 0, so the robot turned on the spot
  beside a post to reach a heading nobody needs. Explore now accepts any.
- **TF37.4:** `test_depth_filter.py` and `test_depth_cloud_node.py`, checked by
  breaking the code in 15 ways.
- **Moved out of F37:** the rug edge to F54, the stopper to F56 (low). Replays
  showed the stopper acting on one frame without a memory of old marks.

## Start-up faults fixed: I16, I31, I36; blacklist fixed: I24 (2026-12-13)

30 of 30 starts of the real launch files were good on the robot; the day
before, with shared memory on, 14 of 36 were. Runs and reasoning are in the
issue files.

- **I31, Nav2's container hangs empty:** better_launch ran upstream launch
  files in a forked process, which could freeze. `slam` and `nav2` now start
  them as `ros2 launch` processes.
- **I36, slam goes deaf:** everything those two units start is kept off Fast
  DDS shared memory, the strongly supported cause.
- **I16, map pictures:** `slam_manager` writes the `.pgm` and `.yaml` itself.
- **I24, goals beside an earlier failure:** the blacklist is tested against the
  goal point. Closed on a replay of 96 recorded decisions: 9 such goals before,
  0 after. The robot run `six1` did not bring the case up.
- **New:** I37.

## Issue triage (2026-12-12)

Every open issue was read against the code, the robot's logs and telemetry.
The reasons are at the end of each issue file. No code changed.

- **Closed:** I33 (fixed; the rest is F50), I30 (absorbed into the new F55),
  I22 (very likely I21's collision monitor lock), I19 (the user's call, not
  proven cured), I17 (fixed by F46), I13 (split into F36 TF36.3, I36 and a
  chore).
- **Deferred:** I35.
- **Do now:** I31, I24, I16, and the new I36.
- **Found on the way:** four of 26 saved maps have a `.pgm` older than the
  pose graph, with no warning (I16); 3 of 34 slam starts never became active
  (I36).
- **Nav mode will use the explore Nav2 config** (TF36.3).

## F54 and F37 first ran on the robot (2026-12-12, morning)

Measurements: `TF54-results.md`, *First session on the real camera*.

- **F54:** cable, paper scrap and box edge marked, bare carpet clean; the
  cable's marks held for about 6 s out of view. A rug and a tape strip block
  the robot. A shoe filling the view was taken for floor.
- **F37:** an office chair's legs, which the lidar misses, were marked in the
  costmap. Stray specks remain; each blocks a circle about 0.4 m wide.
- **Decided:** either detector is switched by starting or stopping its unit;
  no switch to build.
- **Frames and a bag** are in `~/tf54_frames/`, trial scripts in
  `~/tf54_recovered/`.

## F54 built, F37's stray filter built (2026-12-11)

- **F37, TF37.2:** `depth_cloud_node` replaced the upstream cloud node. It
  marks only with readings steady in the band for 3 frames, which removes
  most strays from an empty floor. It drops a narrow object while the robot
  turns. Not yet checked in the costmap (`TF37-results.md`).
- **F54, TF54.0 to TF54.2:** floor images captured, the rule settled by hand
  and by a live drive, and the design approved: a dome_nav unit, its own
  costmap layer, 0.7 m, steer around with no stop.
- **F54, TF54.3 and TF54.4:** the `floor_clutter` unit and `clutter_layer`
  built, checked with made-up images only (`TF54-results.md`).
- **A drive stalled from 16:52 to 16:57** when the robot's WiFi stopped
  carrying traffic. Nodes froze for up to 19 s; the Pi did not crash.

## Status carried out of current.md (2026-12-10, second checkpoint)

- **F37 is approved (all steps).** TF37.0 (survey) and TF37.1 (the
  `depth_cloud` unit, `/dome_nav/depth_points`) are done; TF37.1 is **not
  committed**. **Next: TF37.2**, the costmap source; it needs base running.
- **dome_vision now publishes what F37 needs** (its F73, closed):
  `/oak/depth_small`, 320x180 at 10 Hz, with its own camera info.
  `/oak/depth` itself shrank to 640x360.
- **dome_vision's focal length was wrong by 1.32** (its I08, fixed). The
  camera pitch is now 4.0 degrees down, in dome2's URDFs; restart base to
  pick it up. Lens height taped at 145 mm.
- **Seen on the robot:** depth marks a can at 20 cm, the floor is flat to a
  few mm out to 1.5 m, and the nearest floor in view is 0.44 m ahead of
  `base_link` (`notes.md`, *OAK-D depth stream*).
- **Spec has a new section, *Floor hazards*:** low obstacles (F37), wires
  and clutter, carpet; the last two wanted, not designed. A ToF ring
  (VL53L8CX) is under consideration for the sides and rear.
- **The second-floor run is now F53, was F52.** The VM pushed its own F52
  (faster on long goals) first. Still approved; nothing done on it today.
- **Pulled from the VM today:** sim through `robot.launch.py` units, the
  `house` world, I35. The `sim_*` launches and sim URDFs left this repo.
- **Carried over, unchecked today:** the VM's `"look_pass": False` hand
  edit; sim lidar 455 samples and slam `minimum_travel_distance` 0.3 not
  yet run in sim. Bags and taken map names: `history.md`, 2026-12-08.
- **Stale literate docs:** as on 2026-12-08, plus whatever the VM's launch
  changes touched; run `/literate` when wanted.

## Status carried out of current.md (2026-12-10): the 2026-12-08 handoff

- **Backlog cleanup.** F05, F09, F10, F26, F28, F32 and F40 were deleted
  as obsolete (git keeps them); F43 is deferred behind `dome_telemetry`
  F04. Feature numbers now have gaps; the next is F52.
- **I25 and I34 are fixed and closed.** The failure dump gives the
  `ExploreArea` command, `paused_on_failure` is gone, and a session start
  now waits for the previous teardown (`session_lock`).
- **`ExplorationContext` / `ExplorationAlgorithm` are now `ExploreContext`
  / `ExploreAlgorithm`.** A misspelt optional hook raises (`OPTIONAL_HOOKS`).
- **First real rooms files:** `.rooms.yaml` and `.rooms.png` now sit
  beside `fri01`, `thu11`, `kitchen`, `survey1`, `survey2` and
  `base2`–`base4`. The user found the pictures correct (`TF48-results.md`).
- **F51 filed, not approved:** the rest of the hierarchical map. TF51.0
  (three decisions) is done and recorded in `design-survey.md` §7.
- **F37 and F50 are back in `notdone/`**, neither approved to start. F50's
  TF50.0 is partly done (`TF50-results.md`); TF50.1 needs the user.
- **F49 stays deferred;** its candidate pictures are in `scratchpad/tf49/`.
- **I22 and I24 have findings** in their issue files; both still open.
- **Sim config changed, not yet run in sim:** lidar 455 samples, slam
  `minimum_travel_distance` 0.3 (`chores.md`).
- **The VM still has a hand edit:** `"look_pass": False` in its
  `EXPLORER_PARAMS`. Pull and rebuild there, and drop the line.
- **Bags:** `base2`–`base4`, `f36replay_keep`, `f37replay_run6`,
  `tf08_frontiers`. No depth recording exists.
- **Map names taken:** `survey1`, `survey2`, `thu08`, `thu11`, `fri01`,
  `f11`, `f112`, `f11b`–`f11f`, `f14`, `kitchen`, `test1`, `base1`–`base4`;
  in sim `tf477on`, `tf477on2`, `tf477off2`. A reused name resumes the old
  map. `base1` is smeared and not a baseline.
- **Stale literate docs:** `02`, `04`, `06`–`11`, `13`, `X05`–`X08`,
  `X10`–`X14`; `path_distance.py`, `snapshot_record.py`, `look_pass.py`,
  `look_points.py` and the four `room_*` modules have none.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `design-survey.md` (decisions §7); what is left is F51.

## 2026-12-08 — F48 closed; backlog cleanup; I25 and I34 fixed; F51 filed

- **F48 closed:** rooms and doors from a saved map (`tools/build_rooms.py`,
  modules `room_map`, `room_doors`, `room_builder`, `room_picture`).
  **First real rooms files** written beside eight saved maps; the user
  found the pictures correct (`TF48-results.md`).
- **TF41.8 replay of `thu11` and `fri01`:** 4 of 4 jumps are
  clearance-caused, so B2 is not dropped (`TF41-results.md`).
- **Backlog triaged and cleaned.** Deleted as obsolete: F05, F09, F10, F26,
  F28, F32, F40, with their task files. F43 deferred. Four chore lines
  closed or trimmed, two deleted (mon21 params; Mode B `basement1`, a
  duplicate of spec open decision 6).
- **I25 fixed and closed:** the failure dump gives the `ExploreArea`
  command; the dead `paused_on_failure` flag is removed.
- **I34 fixed and closed:** a session started during the previous one's
  teardown lost its subscriptions. Reproduced in a test, then fixed with
  one `session_lock` round start and teardown.
- **Chores:** a misspelt algorithm hook now raises (`OPTIONAL_HOOKS`);
  `Exploration*` renamed to `Explore*` (`ExploreContext`,
  `ExploreAlgorithm`).
- **F50 back in `notdone/`:** TF50.0 partly done. 7 of 61 reached goals
  moved the robot under 0.3 m; `thu11` goal 14 ended its run early.
- **F49:** candidate pictures drawn for five robot maps (`scratchpad/tf49/`).
- **I22 and I24 investigated** offline; findings in the issue files.
- **F51 and TF51 filed:** what remains of `design-survey.md`. TF51.0
  settled: the camera supports pass 2 at its present mounting; depth of
  the home may be recorded (depth only); products stay beside the map.
- **F37 moved back to `notdone/`,** not started.

## 2026-12-08 — Robot runs; F47 deferred; F48 filed

- **Runs `base2`, `base3`, `base4`** on the robot, the explorer on the VM
  (`TF47-results.md`, TF47.8). `base2` ran with looks on by mistake: the
  edit was made on the robot, not where the explorer runs.
- **Pi CPU measured** with `sar`: about 30% busy in a split run (I33).
- **F47 deferred** by the user, and `look_pass` set to default off (params,
  both sim launches, spec, notes).
- **Room probe reworked:** a door is a cut that splits the floor in two.
  Six of seven maps of the floor give the same two rooms.
- **Spec amended** for offline map products; **F48 and TF48 filed** (the map
  builder, rooms and doors). The fresh-map feature becomes F49.

## 2026-12-07 — F47's last pass; the sim run prepared

- **TF47.0–TF47.3:** the last pass is in the explorer, checked on the
  `thu08` record (`TF47-results.md`). Pushed as work in progress.
- **Design notes revised:** `design-survey.md` v4, `design-pass1-scorer.md`
  v3; measurements moved to `design-survey-results.md`.
- **TF47.7 done:** `worlds/narrow_door.world` (a closet behind a 0.25 m
  gap), `--look_pass` and `--use_path_distance` on the sim launch files,
  runs `tf477on2` and `tf477off2`. `session_start` records the `look_*`
  parameters.
- **I33 check done:** the map kept up in `f11c`, `f11d` and `base1`
  (findings in the issue file).

## 2026-12-04 — F46 and F30 closed; path distance on by default

- **TF46.16 wall test:** at 2 cm from a wall, nose-on and side-on, the
  collision monitor passed a command published by hand on
  `/cmd_vel_smoothed`. The explore-goal version of the test was dropped:
  that close, Nav2 counts the start as in collision.
- **TF46.5:** the stage R gate passed on `thu08` and `thu11`, with
  caveats. F46's expected output now allows a recovered *"Start
  occupied"*.
- **Path distance** is on in `EXPLORER_PARAMS`; `no_path` agreed as a
  settled refusal.
- **Run `fri01`:** 13 goals, 11 reached, none stuck, none sent to an
  unknown cell (`thu08` 10, `thu11` 5); ended `EXPLORED_DONE`. Two
  aborts from a leg below the lidar. No bag.
- **Replay of its end:** with the flag off it stops at the same point.
  205 of the 222 `no_path` cells are frontier cells within the robot's
  radius of a wall; 17 are cut off.
- **TF46.18:** `thu11`'s plans run a little further off walls than
  `thu08`'s (nearest tenth of poses 0.29 → 0.36 m).
- **Nav2 values settled** and pinned by test (TF46.7, 8, 11, 18).
- **Closed:** F46, F30, I20, I21 (four causes of the stall, each cured).
- **Disk cleaned up (owner's choice):** 81% to 44% full. Deleted 27 bags
  (`survey1`, `survey2`, the `f72` pair, and every `diag`, `thu` and older
  run bag), all but six saved maps, and the ROS logs. Telemetry,
  decisions and snapshots files were kept, so goal replays still work;
  analyses that read a bag or a launch log cannot be repeated.

## 2026-12-03 (evening) — F46: the wall freeze cured; run `thu11` ends as done

- **`thu08` goals 12 and 13 traced:** both sent to an unknown cell behind
  a wall, by straight-line distance. A replay with path distance on picks
  a reachable goal for both.
- **TF46.15:** with path distance on, `dropped` counts unreachable cells
  as `no_path`, a settled refusal; `session_start` records the flag.
- **Run `thu10`:** the flag was off (`ros2 param set` does nothing), and
  the run froze beside a wall: 39 scan points inside the collision
  monitor's 0.17 m footprint, every command zeroed.
- **TF46.16:** the monitor's `FootprintApproach` is a 0.14 m circle, inside
  the octagonal body (corners 0.16 m, flats 0.148 m).
- **TF46.17:** `clearance_field` is the exact straight-line distance to
  the wall's face. The old step count let a goal 0.30 m from a wall pass
  the 0.37 m floor.
- **TF46.18:** `cost_travel_multiplier` 3.0 → 5.0; global
  `cost_scaling_factor` 4.0 → 3.0.
- **Run `thu11`:** 14 goals, 11 reached, none stuck, ended
  `EXPLORED_DONE`; the monitor never acted. Three aborts from cables and
  a chair wheel below the lidar.

## 2026-12-03 — F46: goals the robot must drive to; run `thu08` complete

- **TF46.10:** a goal nearer than the goal tolerance is no longer sent
  (`min_goal_dist_m`, 0.6 on the robot). In `wed03`, 20 of 33 goals were
  "reached" without moving; in `thu08`, none.
- **TF46.11:** `cost_travel_multiplier` 1.0 → 3.0, a first guess.
- **TF46.12:** the clearance floor is measured at the goal, not the
  frontier cell.
- **TF46.13:** robot runs `thu5` (short) and `thu08` (17 goals, 15
  reached, about 90% mapped), with the full bag on the robot.
- **Decided:** the 0.37 m clearance floor stays; frontiers it refuses are
  left unvisited.
- **TF46.14:** a run whose leftover frontiers are all settled ends
  `EXPLORED_DONE`; `no_frontier` rows record `dropped`. The distance filter
  is split into `keep_beyond_min_dist` and `keep_within_max_dist`.

## 2026-12-02 — F46 built; I21's open-floor stall traced to the MPPI critic gap

- **F46 steps TF46.0–TF46.4 done:** footprint clearing on in the explore
  files, the explorer waits for a fresh map after a start-occupied abort,
  tests, spec and notes. The gate (TF46.5) is not passed.
- **Runs `f46run1`, `diag1`–`diag6`, `wed03`** on the robot, written up in
  `TF46-results.md`. Wider inflation did not help (`diag4`).
- **Cause found for the open-floor stalls:** `GoalCritic` at 0.5 and
  `PathFollowCritic` at 1.4 left a band where neither ran. Wall-leg
  experiments `band1`–`band3` (`scratchpad/critic_band_test.py`); threshold
  set to 0.5. No open-floor stall in `diag6` or `wed03`.
- **Six Nav2 values with no recorded reason put back to upstream**
  (`nav2-params-vs-upstream.md`, `scratchpad/nav2_params_vs_upstream.py`).
- **`clearance_margin_m` 0.05 → 0.20** on the robot.
- **I31 filed:** the `nav2` unit started on its own often leaves an empty
  container.

## 2026-12-02 — telemetry design, F43 filed

- **Design settled with the owner** after an architect analysis: one
  telemetry library, YAML and offline analyzer `domelog`, all in
  `dome_telemetry`; one launch is one run; automatic pruning; costmap
  snapshots configurable. Note: `dome_telemetry/process/02-doc/design-telemetry.md`.
- **F43 filed** (`domelog` plug-in: report, filters, replay), not approved.
  The planned metre-cost feature moved from F43 to F44 in
  `design-pass1-scorer.md`.

## 2026-12-02 — robot run `f41full3-3`, `dome_vision` F72 closed, disk cleanup

- **Run `f41full3-3`** (low barrier removed): 11 goals in 360 s, 7 reached,
  4 stuck, ended `NO_TARGETS_BLOCKED`. Recorded as the fourth result in
  `TF41-results.md` and the second in `TF42-results.md`; I20 updated.
- **`dome_vision` F72 closed:** TF72.5 tests written (config defaults, YAML,
  misspelt key, robot default, four mode combinations on both pipelines);
  229 + 91 pass. Task file given a `## Status` table.
- **Disk cleaned:** 12 unreferenced maps and old telemetry from `~/.dome`,
  ROS logs from before 2026-11-30, and 8 bags including `f72_sub`, `f72_ext`
  and `f72_both`. 6.1 GB free → 8.7 GB.

## 2026-12-01 — process kit: status tables, token savings, Fable tier

- **Task files** (34) open with a `## Status` table; per-step status lines
  removed. Results moved out of TF30, TF41 and TF42 into
  `process/04-tasks/results/`. TF20 and TF21 had no status lines.
- **`/checkpoint`** reads the style guide only when `.py` files changed;
  **`/start`** does not reload the hook's handoff.
- **`process.md`:** "spend tokens on purpose" rule; `current.md` budget
  6 KB / 120 lines; four model tiers with Fable 5.2 at the top.
- **`current.md`:** durable items moved to `notes.md`.

## 2026-12-01 — camera recordings, F72 measured, room probe first test

- **Camera recorded** (`~/bags/survey1`, `survey2`): floor seen well from
  0.37 m to 1.5 m; nothing under 0.36 m. Cause: whole-pixel stereo depth,
  filed as `dome_vision` F72.
- **F72 measured** (`~/bags/f72_sub`, `f72_ext`, `f72_both`, `f72_appr_ext`,
  `f72_appr_ext2`): extended disparity brings the minimum depth to about
  0.2 m and is now the robot default; subpixel stays off. The box reads
  solid from 2.0 m to 0.15 m; the patterned brick shows only stripes at
  every range.
- **Mounting recommendation: no change.**
- **Room probe, first test:** found the one real opening on three partial
  maps.
- Scripts: `scratchpad/survey_probe/` (untracked).

## 2026-12-01 — robot run `f41full2`, Nav2 bringup fix, I20

- **Nav2 bringup fixed:** with the full stack, composed Nav2 (F42) aborted
  because `behavior_server` published `cmd_vel_nav` as `TwistStamped`.
  `enable_stamped_cmd_vel: false` added to `behavior_server` and
  `docking_server`; `test_nav2_params.py`. Confirmed on the robot.
- **Run `f41full2`:** 15 goals in 408 s. Three jumps, all clearance-caused
  in replay. Loopback bursts only at startup.
- **I20 filed:** a session ends `NO_TARGETS_BLOCKED` with zero frontiers.

## 2026-12-01 — F30 code and tests, `.claude` synced to j3

- **F30** (path distance for frontier goals, stage B1) moved from `deferred/`
  and coded (TF30.0–.10): `path_distance.py` runs one Dijkstra pass per goal
  decision; `use_path_distance` (off by default) makes scoring, the goal
  inset and the goal timeout use path length. Replay gained the
  `path_distance` and `no_clearance_bonus` scorers. 411 tests pass.
- **`.claude/` synced to the j3 kit:** `/literate` command added; literate
  docs are on demand; tests are written once after the behaviour settles;
  *agree the output before building it*; stricter test rules in the style
  guide. `process/04-tasks/template.md` updated to match.

## 2026-11-30 — F41 and F42 code, F39 tests run, sim launch fix

- **F41** code done (TF41.0–.7): goal timeout is a ceiling that grows with
  distance; decision records; `tools/explore_report.py` and
  `tools/explore_replay.py`. Two short robot runs recorded in the task file.
- **F42** filed and coded (TF42.0–.3): the `nav2` unit runs the Nav2 servers
  as components in `nav2_container`. Live checks open.
- **F39:** the ROS-side tests ran for the first time, on the robot: 375 pass.
  The guard test was shown to fail on an injected ROS import.
  **F39 closed** after the sim run on the VM (TF39.7).
- **Sim launch:** `sim_nav_full.launch.py` aborted on the VM with *"File name
  too long"*; it now sets a short process title. Confirmed on the VM.
- **I19:** the overload was measured as a DDS discovery storm on loopback; it
  did not return after a power cycle, but bursts did.

## 2026-11-30 — merged the robot and Mac branches

- Merge `4900dc6` left conflict markers in `current.md` and `history.md`;
  resolved by hand.
- Both branches had filed an F39. The ROS-free algorithm interface keeps
  F39 (its code and tests cite it); `--unit` → `--options` became F40.
  `design-pass1-scorer.md`'s suggested features shift to F41–F44.

## 2026-11-28 — survey goal redefined, design notes consolidated

- New goal: a hierarchical map (rooms, doors, all obstacles). Agreed a
  three-layer map product and a two-pass survey, built offline first.
- Consolidated the design notes into `design-survey.md` and
  `design-pass1-scorer.md`. The filenames in the entries below no longer
  exist; `design-survey.md` §12 gives the commits that hold them.
- Pruned `process/02-doc/` from 15 files to 7. Deleted `brainstorm.md`
  (2026-06), `analysis.md` (2026-07-29), `architecture_critique_explore.md`
  (2026-07-16) and `simhowto.md`; older entries and done feature files still
  cite them, and git keeps them (last in `2c494e9`).
- `notes.md` trimmed: *Key params* now points to `tunable_parameters.md`; the
  two *Future* sections and *Known risks* removed. The mid-navigation
  redirect that notes described as implemented (`check_goal_redirect`) is no
  longer in the code.
- Moved the review's verified facts to `notes.md` (*Exploration facts*) and
  corrected the lidar height there (0.175 m above the floor, not 0.105 m).

## 2026-11-27 — exploration and sensor brainstorm

- Wrote `design-skeleton-exploration.md`: depth-first exploration along a
  skeleton graph of the free space (cold start, islands, offline probe plan),
  plus other brainstorm ideas in its §11.
- Wrote `design-ultrasonic-sensing.md`, **parked**: sonar only pays off if
  glass-caused frontiers show up in stage A data. If ever built, it goes on a
  separate microcontroller; the Waveshare ESP32 base board is left alone.

## 2026-11-27 — exploration design review and proposal

- Reviewed the room and camera designs (`design-exploration-review.md`):
  build neither as written.
- Wrote `design-exploration-proposal.md`: staged plan (measure, memoryless
  scorer, interface, parking), with a disposition table for every idea in the
  two earlier designs.

## 2026-11-26 — F39 code (unverified), camera exploration design

- **F39 code:** the algorithm and its contract import without ROS. New
  `ros_params.py` and `costmap_diagnostics.py`; `marker_spec` returns plain
  points; `frontier_count` implemented, so `frontiers_remaining` is no longer
  hard-wired to 0. 174 tests pass on the Mac; ROS-side tests not run.
- Changed Python files reformatted with `ruff format`.
- Wrote two design proposals: room-by-room and camera-advised exploration.

## 2026-11-26 — literate docs audit (exploration)

- Checked `04`, `06`, `07`, `08`, `09` against the code. `09` had the most
  drift: grids are session-scoped standing subscriptions (I01), not on-demand
  fetches; states are `IDLE`/`EXPL`/`DONE`; patience exhaustion reports
  `NO_TARGETS_BLOCKED`; `execute_explore` has `try/finally` and sets
  `STOPPED`. `04` and `08` also corrected; `07` was accurate.
- Fixed the stale `CellCtx.clearance_cells` comment in `frontier_explorer.py`.

## 2026-11-24 — F38 closed, F39 written, robot runs

- **F38 closed.** TF38.9 passed live on `f38demo`. The run used `d sl n e vo
  vi` plus the announcer, all on the robot.
  - **Speech, log and telemetry all passed.** The files are
    `explore-2026-11-24-f38demo.jsonl` and `slam-…-f38demo.jsonl`, and every
    row has a `stamp`.
  - **The run itself:** 17 goals and 4 reached. **8 timed out at the fixed
    25 s.** All the reached goals were ≤ 2.3 m away, and the timeouts were
    mostly 1.7–4.8 m.
  - Goals 12 and 13 were aborted. Goals 15–17 got stuck, which fired the I14
    wedge stop (`NO_TARGETS_BLOCKED`), working live. The robot was close to
    an obstacle but not touching it.
  - **Load:** the Pi's load average was 6.7 on 4 cores. `explorer_manager`
    used 39% CPU and `dome_vision_ros` 38%.
  - I18 happened again: the only map save was about 11 s after launch.
- **F39** (`--unit` → `--options`) was written and approved, but not started.
  Renumbered F40 on 2026-11-30 (number collision with the ROS-free F39).
- **I18 and I19 lowered to low priority.**
- **2026-11-23 evening runs:** `n2302` explored about 56 m² with 3 goals
  reached, then wedged on an obstacle below the lidar plane, so F37 was
  written and deferred. The I14 wedge stop worked (3 start-occupied failures
  → `NO_TARGETS_BLOCKED`). The relaunches `n2303`–`n2305` were short.

## 2026-11-23 — j3 kit sync, spec rewrite, launch units (F36)

- **Process kit:** `.claude/` synced to j3 (not `settings.local.json`);
  process folders moved under `process/`; `changelog.md` → `history.md`;
  `current.md` cut to the j3 shape; `Date Created` (from git) on every
  feature/task file; `__pycache__` `.pyc` files untracked and gitignored;
  CLAUDE.md rebuilt from the j3 template (commit `5fac58b`).
- **Review after the gap:** surveyed exploration packages (m-explore-ros2,
  frontier_exploration_ros2, roadmap-explorer) — none beats ours, none supports
  Kilted/Lyrical; keep our explorer. Stay on Kilted; Lyrical-only wants listed
  in `notes.md`. Zenoh is a dome2 deployment item, orthogonal to dome_nav code.
- **Spec rewritten** for all of dome_nav: placement (robot / remote / either)
  as architecture; modes renamed `slam` / `explore` / `nav`; resume and save
  timing corrected from the code (notes.md had them wrong).
- **F36 launch units** + **dome2 F10 per-entry args**: `launch_units.py`,
  `robot.launch.py --unit`, new `remote.launch.py`; dome2 entries carry
  `{"unit": ...}`. A better_launch spike confirmed double includes and
  per-include precedence. Pre-existing ruff findings in
  `robot_explore.launch.py` fixed.
- **First robot + VM run** (`n2301`): placement worked (dome2 TF10.6);
  exploration stuck on a phantom start obstacle. Fixed **I14** (START_OCCUPIED
  no longer blacklists goals; it feeds the wedge stop, which now reports
  `NO_TARGETS_BLOCKED`) and **I15** (clean stop mid-session via
  `abort_at_shutdown`). Filed **I16** (map export fails) and **I17** (phantom
  obstacles never clear). Noted the Smac "inflation layer" error as a
  harmless false alarm in `notes.md`.

## 2026-11-12 to 2026-11-19 — Kilted follow-ups and dome2 F05 launch cleanup

Backfilled from git log; these sessions never updated `current.md`.

- **Sim URDF matched to measured dome2 geometry** (2026-11-12, `35caa56`).
- **Clean exit on launch stop** (2026-11-17, `61befd9`): node `main()`s now
  catch Kilted's `ExternalShutdownException` alongside `KeyboardInterrupt`,
  then `destroy_node()` + `rclpy.try_shutdown()`. Regression test
  `test/test_main_shutdown.py`.
- **`robot_map.launch.py` → `robot.launch.py --mode slam`** (2026-11-17,
  `f8d4765`, dome2 F05 TF05.2): SLAM only, no Nav2 until I13. Added the
  `.githooks/pre-commit` header-stamping hook.
- **I13 evidence** (2026-11-17/18, `61befd9`, `a7a72c5`): SLAM params copy
  out of step with Kilted; slam_toolbox activated in 4 of 4 starts after the
  Fast DDS 3.2.5 upgrade.
- **Deleted `nav_experiment`, `nav2_experiment_navigation`, `just_explorer`
  launch files** (2026-11-19, `805f1ae`, dome2 F05 TF05.3). That commit also
  tracked `dome_nav/__pycache__/*.pyc` by mistake; untracked 2026-11-23.

## This session (2026-08-21) — dev VM host migrated to M4 Pro, 8 vCPUs

Dev VM's host machine changed to a MacOS M4 Pro; the VM itself now reports
8 vCPUs (`nproc` inside the VM), up from the documented 1-core bottleneck.
Exceeds the 4–6 vCPU target from the Pi-CPU/Nav2-serialization notes below.
Doc-only update — no code changed. Still pending: live-verify that the
intermittent Nav2 action-ACK timeouts (attributed to single-core
serialization) are actually resolved under the new host.

## This session (2026-08-03) — F33/TF33 feature and task records relocated to dome_semantic

`process/03-features/notdone/F33-semantic-exploration.md` and
`process/04-tasks/notdone/TF33-semantic-exploration.md` moved to the sibling
`dome_semantic` repo (same paths there). Completes the relocate-with-the-code
step T02 deferred ("F33/TF33 records stay in dome_nav for now... moving only
once the extraction is further along") — the extraction (T01–T04, T06) is far
enough along that the records now live with the code they describe.
`dome_nav` no longer has any `F33`/`TF33` `.md` records of its own; historical
entries below that reference the old in-`dome_nav` location remain as an
accurate record of what was true when written.

## This session (2026-08-03) — checkpoint: ruff clean, literate synced, T04/T06 committed

Full `/checkpoint` run over today's `dome_semantic` work (T04 + T06). Tests:
dome_semantic 127/127; dome_nav 236/241 (4 known live-stack `test_map_validation`
need a robot + 1 flaky concurrency test that passes in isolation — not a
regression, no dome_nav Python source touched this session). `ruff
check`/`ruff format` now clean across `dome_semantic`, including fenced
Python blocks inside `process/01-literate/*.md`. One deliberate reversal of a prior
checkpoint's call: 2026-08-02 left two `SIM102` nested-if findings in
`association.py` (T02 port) unfixed as out-of-scope; revisited and applied
since the merge is a pure boolean identity, not a control-flow reshape — see
`dome_semantic/02-doc/current.md` for the full reasoning. Simplified
`semantic_persistence.py`'s legacy-format handling per review (dropped the
speculative old-bare-array migration branch — no such file can exist at the
new keyed path yet).

## This session (2026-08-03) — TF33 T06 done: persistence keyed to SLAM map identity

Continuation of today's TF33 work in the sibling `dome_semantic` package —
the semantic map now survives a node restart.

- **New `dome_semantic/semantic_persistence.py`**: `save_semantic_map`/
  `load_semantic_map` write/read `~/.dome/semantic_maps/<map_name>.json`
  (same `~/.dome/` root as `slam_maps/`/`telemetry/`; `map_name` mirrors
  `explorer_manager_node`'s param and `slam_manager`'s `--map_name`).
  Envelope format `{"map_name": ..., "targets": [...]}` wraps
  `WorldTracker.to_json()` rather than teaching the pure tracking core about
  map identity.
- **Never a silent merge**: the filename is the primary key, but the
  sanitizing regex is lossy (`"room a"`/`"room#a"` collide) — the
  envelope's own `map_name` is a second check. Wrong `map_name` and
  unrecognized formats (e.g. an old dome_vision-era bare-array file) share
  one fallback path: fresh tracker + warning, never a guess. **Decided
  against migrating the old bare-array format** — no such file can exist at
  the new keyed path (map_name-keying didn't exist before this task), so a
  migration branch would be speculative code; the safe fresh-map fallback
  satisfies the style-guide MUST without one.
- **Node wiring**: new `map_name` ROS param (default `"unknown"`); tracker
  now built via `load_semantic_map(...)` instead of a bare `WorldTracker()`;
  new `node.save()` called from `main()`'s `finally` (plain `Node`, not
  `LifecycleNode`, so no `on_shutdown` hook exists to use instead).
- **Tests**: 8 new (6 `test_semantic_persistence.py`, 2
  `test_semantic_map_node.py`) — 127 total dome_semantic tests pass;
  `colcon build --packages-select dome_semantic` clean.
- **Literate**: new `12-semantic_persistence.md` chapter; renumbered
  `semantic_map_node.py`'s chapter 12→13 (gained a "Persistence" section);
  `00-overview.md` diagram/reading-order/"not wired in" list updated to
  match — full set now 14 files (00 + 13 chapters).
- **Also this session**: mermaid diagrams across the literate set
  reoriented to `flowchart TD` (vertical) instead of `LR`/side-by-side
  subgraphs, so they don't shrink to fit on the page.

## This session (2026-08-03) — TF33 T04 done: typed publishing + node wiring

Cross-repo work in the sibling `dome_semantic` package (F33/TF33 records stay
in dome_nav per the T02 pattern). `SemanticMapNode` now publishes a real
`/semantic/targets` feed — `dome_mission`'s consumer (TF35 T05) is unblocked
end-to-end for the first time.

- **New `/semantic/targets` (`SemanticTargetArray`), `/targets/markers`,
  `/targets/assoc_diag`, `/describe_scene`** — ported from dome_vision's
  retired node, retargeted to `map` frame. `/semantic/targets` and
  `/targets/markers` throttled by a new `publish_every_n` ROS param (default
  5); `/targets/assoc_diag` stays unthrottled (tuning-diagnostic feed).
  Target orientation always published identity — `WorldTracker` has no
  object-facing estimate, so there's nothing non-arbitrary to publish; the
  mission-layer consumer uses `pose.orientation` for the robot's own arrival
  heading, not a claim about the object.
- **New `dome_semantic/tracker_params.py`**: `declare_tracker_config(node)`
  walks `WorldTrackerConfig.model_fields` (pydantic) and declares every field
  as a ROS param — mirrors dome_nav's F34 "dataclass is the single source of
  truth" pattern, adapted for pydantic. Pure, node-duck-typed function,
  tested with a `FakeNode` (no live rclpy needed), same testability trade as
  `declare_frontier_params`.
- **Considered, deferred**: matching dome_nav's fuller pattern
  (`ParameterDescriptor` descriptions, `ros_important`/`ros_dynamic`
  metadata, strict bool/int/float type gating) — not a direct port since
  `WorldTrackerConfig` is pydantic (not a dataclass) and already has a `str`
  field dome_nav's type gate doesn't support; the metadata flags are
  documentation-only no-ops in dome_nav's own code today. Worth a real
  `ParameterDescriptor(description=...)` pass later if `ros2 param describe`
  becomes a workflow anyone relies on.
- **Tests**: 9 new (4 `test_tracker_params.py`, 5 `test_semantic_map_node.py`)
  — 119 total dome_semantic tests pass.
- **Build gotcha hit and fixed**: `dome_semantic_msgs` failed with `CMake
  Error: source directory ".../ros2_ws/dome_semantic_msgs" does not exist` —
  a stale `build/dome_semantic_msgs` CMake cache from an earlier
  misconfigured first build, pointing at a path missing `src/`. Fixed by
  clearing `build/`/`install/`/`log/latest_build` for just that package
  (regenerable artifacts, outside any git tree — `~/ros2_ws` itself isn't a
  git repo) and rebuilding. `colcon build --packages-select
  dome_semantic_msgs dome_semantic` now clean.
- **Literate**: full `process/01-literate/` set generated for `dome_semantic` — a
  `00-overview.md` theory-of-operation plus one dependency-ordered chapter
  per module (12 total). The package had no literate docs before this
  session.
- **Considered and rejected (for now)**: extracting the "declare a typed
  config object as ROS params" pattern into a shared, DOME-independent
  package. Genuinely general in intent, but the two existing implementations
  (dome_nav's dataclass+descriptor version, this session's bare pydantic
  version) haven't converged — extracting now means designing a
  dataclass-and-pydantic API from a sample of two. Revisit on a third
  consumer, or once the two are deliberately unified.

## This session (2026-08-03) — current.md refresh + changelog split

`current.md` had drifted: its last dated entry was 2026-07-31 despite three
more days of committed work (2026-08-01/02), and the recorded branch
(`semantic-exploration`) no longer matched actual (`main`, clean). Backfilled
the missing sessions below from git log + the `TF33`/`F33` files, corrected
the branch, and split entries older than ~1 week into `process/02-doc/changelog.md`
per a new `.claude/process.md` rule. No code changed.

## This session (2026-08-02) — TF33 T02/T03 done (dome_semantic package + map-frame TF/re-basing); I01 grid-fetch race fixed

- **TF33 T02 — `dome_semantic` package created.** New sibling repo
  `~/ros2_ws/src/dome_semantic` (full `.claude`/doc/feature/task bootstrap;
  F33/TF33 records stay in dome_nav for now, same relocate-with-the-code
  pattern F35 used). Ported `world_tracker.py` + its full pure dependency
  closure (`association.py`, `class_profiles.py`, `size_estimate.py`,
  `targets.py`, `tracker_config.py`, `geometry.py`), behavior-preserving.
  Deliberate deviation: extracted `cosine_sim` into a new 15-line
  `embedding_similarity.py` instead of importing dome_vision's `embedding.py`
  whole (avoids pulling `torch`/`torchvision`/`cv2` into a lightweight
  tracking-only package). `dome_vision_ros`'s live `semantic_map_node.py`
  still uses the old `dome_vision.world_tracker` directly — cleanup deferred
  until `dome_semantic`'s own node (T03/T04) is proven. 83 ported tests pass,
  `colcon build --packages-select dome_semantic` clean.
- **TF33 T03 — `map`-frame recording + re-basing on map jumps.** Not a port —
  this logic never existed (the old node only transformed camera→`odom`, no
  re-basing). New `tf_adapter.py` (retargeted to `map`; transform lookup now
  uses the detection's own stamp per F33 G1, not time-zero/latest). New pure
  `map_rebasing.py` (`PlanarTransform`, SE(2) compose/invert/apply,
  `has_jumped`, `rebase_delta`, `rebase_tracker`). New `semantic_map_node.py`
  subscribes `/oak/detections_3d`, re-bases stored targets on a detected
  `map→odom` jump; missing TF warns (throttled) and drops the detection, no
  crash. Scope boundary: no `SemanticTargetArray` publishing yet (that's
  T04) — this node only proves the TF integration. 25 new tests, 110 total
  dome_semantic tests pass, `colcon build` clean.
- **I01 (dome_mission) — grid-fetch race fixed.** `fetch_grid()`'s
  create/destroy-a-subscription-per-tick pattern raced the
  `MultiThreadedExecutor`'s wait-set rebuild on another thread, occasionally
  raising `InvalidHandle` live. Fixed with standing grid subscriptions
  (`start_grids`/`stop_grids`, same lifecycle as the TF listener; callbacks
  just cache the latest message). Also carries the Kilted
  `nav2_params_explore_real.yaml` fix (`error_code_names` →
  `error_code_name_prefixes`, `enable_stamped_cmd_vel: false`) that TF35 T07
  applied live but never committed.
- **Docs sync**: `.claude/literate.md` + `.claude/process.md` refreshed from
  the master `j3` kit (density/skimmability rules; `.md`-writing formatting
  rules folded in).

## This session (2026-08-01) — live sim bring-up verified; housekeeping

- **TF35 T07 live sim bring-up verified**: `ExploreArea` action server +
  `/intent`-free explorer confirmed against the sim stack, closing the
  "pending a sim host" gap noted 2026-07-31 below.
- **Housekeeping**: `.gitignore` trimmed (common patterns moved to the global
  gitignore); `.claude/` config synced from the `j3` kit
  (`bootstrap.md`, `checkpoint.md` command updates).

## This session (2026-07-31) — F35 mission-layer extracted to dome_mission

New sibling package **dome_mission** (own repo `Boston-Robot-Hackers/dome_mission`)
now owns `/intent` and mission sequencing; dome_nav is navigation **primitives
only**. TF35 T01–T08 all done (T08 landed same day). Live sim bring-up
verified 2026-08-01 (see above).

- **Layering**: `/intent` → dome_mission FSM → `ExploreArea` action (dome_nav
  explorer) + Nav2 `NavigateToPose` (direct). Semantic map (`SemanticTargetArray`,
  `dome_semantic_msgs`) → dome_mission label→pose. dome_nav never depends on
  `dome_semantic_msgs`.
- **dome_nav changes**: `nav_manager` + `nav_manager_node` **deleted** (go-to-label
  moved to dome_mission `label_resolver` + `mission_node`). `explorer_manager_node`
  dropped `/intent`, now exposes the **`ExploreArea` action** (`explore_area`;
  blocking execute + `MultiThreadedExecutor` + reentrant group so the 1 Hz tick and
  feedback run concurrently; `session_outcome` set at the DONE paths). Added
  `dome_nav_msgs` dep. F02/F08 records + `tools/nav_intent_check.py` relocated to
  dome_mission. Suite **231 pass** (4 known live-stack `test_map_validation` need a
  robot).
- **New interface pkg** `dome_nav_msgs` (ament_cmake): `ExploreArea.action`.
- **Verify**: live smoke confirmed `/explore_area` advertised + explorer has no
  `/intent` sub (single-handler invariant met).

## This session (2026-07-30) — F34 tuning single-source DONE + F33 written

F34 complete (T01–T05); F33 written. Committed in `d4a16f4`.

- **F34 tuning single-source — DONE.** Dataclass = single source of truth for
  explorer tuning. **T01**: `declare_frontier_params` declares/reads via
  `dataclasses.fields()` loop; `merge_tuning` deduped to `fields()` iteration +
  shared overlay; per-field metadata (`ros_description`/`ros_important`/
  `ros_dynamic`), scorer weights carry `FloatingPointRange(from_value=0.0)`.
  `prefer_farthest` deleted. **T02**: `blacklist_radius` now a real ROS param
  (was silently pinned 0.5). **T03**: ownership rule settled — *shared iff the
  node itself reads it*; `preferred_goal_distance` moved
  `ExploreParams` → `FrontierParams` (scorer-only); `HelloWorldAlgorithm` gained
  its own same-named step param; shared overlay now exactly 2 fields
  (`max_explore_radius`, `blacklist_radius`); node telemetry key preserved via
  `FrontierAlgorithm.session_params()`. **T04**: launch move transparent (all 5
  files set it by name, now declared by the algorithm); `tunable_parameters.md`
  reconciled. **T05**: suite 281 pass, colcon clean, literate `07`/`08`
  regenerated, DRY chore removed, F34/TF34 moved to `done/`. F34 is the
  **enabler** for F33 Phase B. **Committed** (`d4a16f4`, with F33 files).
- **F33 semantic exploration** (dome_nav × dome_vision) written — explore + recognize
  objects → semantic map in SLAM-map coords, reusable by Mode B go-to-label.
  Settled: frame of record = `map`; contract = typed `SemanticTarget` msg in new
  `dome_semantic_msgs` pkg; map owned by new neutral `dome_semantic` pkg. Phased
  A (contract+adapter+launch) / C (explore-then-survey) / B (vision-aware explore,
  depends F32 revival). **TF33 = Phase A only, T01–T10 not started.** Motivation:
  `process/02-doc/analysis.md`.
- **Committed** — F34 (T01–T05) + F33 feature/task files landed in `d4a16f4`.

## This session (2026-07-24, evening) — parameter inventory + algo_demo repair + wedge diagnosis

- **`process/02-doc/tunable_parameters.md` created**: full inventory of every tuning knob
  — explorer-manager ROS params, `FrontierParams` ROS params (incl. deprecated
  `prefer_farthest`/`novelty_top_n`), slam_manager params, launch-file exposure
  matrix, slam_toolbox/nav2 yaml deltas, and code-edit-only constants. Notes the
  two gaps: `blacklist_radius` has no ROS/launch exposure; `goal_inset_m` is
  ROS-declared but set by no launch file.
- **`tools/algo_demo.py` repaired** (was `TypeError`-dead since the F23/F31 split;
  chores.md entry): CLI args → `FrontierParams`, `merge_tuning` → `FrontierTuning`,
  new `pick_best_frontier(tuning, blacklist=, data=)` signature. Verified with
  `--auto` runs on room/maze/corridor + `--nudge-mode unknown`. Literate
  `10-algo_demo.md` regenerated v1.1. Full suite **270 pass**.
- **Wedge investigation narrowed (no code change)**: `collision_monitor_state`
  confirmed oscillating 0 (DO_NOTHING) ↔ 3 (APPROACH, FootprintApproach). RViz
  measure showed the costmap is *correct*: obstacle 0.20 m from body edge ⇒ robot
  center ~0.35 m ⇒ global cost 0 (global `inflation_radius` 0.2 ends at 0.20 m;
  the pink halo is geometrically right). Ghost-cell/mismapping theory ruled out.
  **Open**: split `cmd_vel_smoothed` vs `cmd_vel` during a stall to decide
  MPPI-stall vs monitor-gate. Prime suspect if MPPI: local `inflation_radius`
  0.25 > actual 0.20 m clearance (global is 0.2) — body edge sits at ~cost 217
  locally, path-through-obstacle + path-alignment critics stall all trajectories.
  Secondary: slam `minimum_travel_distance`/`minimum_travel_heading` 0.5/0.5 (sim
  uses 0.1/0.1) starves map updates while stuck — chicken-egg worth fixing
  regardless.

## This session (2026-07-24) — docs cleanup + package-wide style-guide pass

No behavior change. Cosmetic/quality + docs only; full suite still **266 pass**
(4 live-stack `test_map_validation` need a robot), `colcon build` clean.

- **Style guide grew a rule** (`.claude/style_guide.md` §Comments And Types, MUST):
  complicated/obscure functions explain what + inputs/outputs, **preferably in the
  docstring**; explicitly does not license in-body narrative `#` blocks (resolves
  the clash with the existing narrative-block ban). Working rule applied everywhere:
  *whole-function/class "what" → docstring; per-line "why" → `#` comment.*
- **Package-wide style pass on all 14 `dome_nav/*.py`**: `#`-what-blocks → docstrings;
  16 lines wrapped to ≤88; DRY (`explore_markers` `new_marker`/`add_point`,
  `explore_telemetry` `telemetry_dir`); single-letter renames (`d/m/r/t/v/n/a/b` →
  intention-revealing). One line left >88 = pre-existing aligned field-comment
  (`frontier_explorer.py:191`).
- **Docs fixed**: `process/02-doc/notes.md` map-persistence (no auto-resume by design +
  how to resume; corrected stale "map_file_name hardcoded" claim);
  `process/01-literate/X07` stale `sim_explore.launch.py` refs (file deleted 07-20) +
  `pluggable_explore_manager_node` node name.
- **Launch audit**: all 12 launch files justified, none dead. Doc-rot flagged:
  `spec.md` outdoor row is a planned-future file (kept); `robot_nav_outdoor` /
  `sim_explore` refs otherwise only in `done/` archives.
- **Deferred (needs decision)**: `frontier_params.declare_frontier_params` +
  `merge_tuning` hand-transcribe 13/16 dataclass fields — style_guide SHOULD (:52)
  prefers `dataclasses.fields()`; behavior-sensitive (ROS param types), not done.
- **Known stale literate (pre-existing, not this session)**: `X05-explore_telemetry.md`
  shows a retired `next_run_number`/`exp-NNNN` scheme; real code is
  `build_telemetry_filename` (`e<name><date>.json`). Needs a regen.

## This session (2026-07-23) — F31 pipeline T03–T05 (novelty scorer + clearance)

TF31 T01/T02 were already landed (uncommitted) at session start. Completed:

- **T03** — novelty migrated to a weighted scorer; the two-stage
  short-list-then-re-rank branch in `select_target` is gone. `novelty_top_n` is
  now a deprecated no-op (kept declared so configs don't break). Added
  pipeline-level novelty tests (tie-break toward higher-unknown path).
- **T04** — new pure `clearance_field(data, info)` (multi-source relaxation BFS
  from wall cells `>= OCCUPIED_THRESHOLD` 65 on the SLAM `/map`, 8-connected,
  diagonal √2). Added `keep_clearance_floor` cell filter + `score_clearance_bonus`
  scorer, registered when `w_clearance > 0`.
- **T05** — `FrontierParams`/`FrontierTuning`/`merge_tuning`/`declare` carry
  `w_distance`/`w_novelty`/`w_clearance`, `robot_radius` (R_inscribed source, not a
  separate param), `clearance_margin_m`. `_minmax_normalize` made inf-safe
  (`lo == hi ⇒ zeros`) so a no-wall map's all-inf clearance column is a no-op.
- **Default `w_clearance` 1.0 ⇒ clearance ON by default** (spec intent: fix
  wall-hug). Not sim-verified yet — **T07 must tune**. Maps with no occupied cell
  are unaffected (clearance all-inf → floor/bonus no-op).
- **Tests**: full suite **266 pass** (`/usr/bin/python3 -m pytest test/`, excl. 4
  live-stack `test_map_validation` tests that need a running robot). `colcon build
  --packages-select dome_nav` clean. Gotcha logged: PATH `python` is the platformio
  venv (no numpy) — use `/usr/bin/python3` (memory `project_pure_test_run_recipe`).
- **Params plumbed into launch**: `w_distance`/`w_novelty`/`w_clearance`/
  `robot_radius`/`clearance_margin_m` now exposed on all three explorer launch
  surfaces — `robot_explore` (real, explicit values, robot_radius 0.17),
  `sim_explore_node` (sim args), `just_explorer` (-1 sentinels, the tuning
  harness). `w_clearance:=0.0` = the T07 baseline; default 1.0 = clearance on.
- Remaining TF31: **T06** (feature flags + literate regen), **T07** sim,
  **T08** live.

## This session (2026-07-22) — gate probe (preliminary) + F31 scoring pipeline

Goal: pin down **which gate** stops the wedged robot (F29 mandatory probe).

- `ros2 topic echo /collision_monitor_state` while wedged shows alternating
  `action_type: 3` / `polygon_name: FootprintApproach` ↔ `action_type: 0` (empty).
- Enum verified against jazzy `nav2_msgs/CollisionMonitorState.msg`:
  **3 = APPROACH** (not LIMIT — LIMIT is 4). So the gate is confirmed
  **FootprintApproach APPROACH**, and **no `STOP` (1) appears ⇒ the
  invalid-source / TF-starvation stop is ruled out** for this stall.
- Toggling 3↔0 = publish-on-change: Nav2 commands motion → zeroed → command
  drops → retry. Classic wedge loop.
- **Still open — static check vs approach simulation** (the F29 go/no-go):
  APPROACH covers both the velocity-blind static check (≥ `min_points` 6 scan
  points inside the 0.17 m footprint ⇒ ALL cmd_vel zeroed incl. reverse) and the
  forward simulation (only motion toward points gated). Next measurements:
  - `ros2 topic echo /collision_monitor/collision_points_marker` (lazy topic) —
    count points within 0.17 m of base center.
  - Compare monitor input vs output cmd_vel `linear.x`: ratio 0.0 ⇒ full gate
    (static check likely); 0<r<1 ⇒ simulation throttle.
  - While wedged, publish a small negative-x cmd_vel into the monitor and watch
    the output — direct test whether reverse passes.
  - Decision: ≥6 points inside footprint ⇒ static check ⇒ F29 BackUp escape
    needs the `FootprintApproach.enabled false` dynamic toggle; <6 ⇒ plain
    BackUp viable.
- F29 has **no task file yet** (TF29 needed before code; probe should be T01).

Also this session — **frontier goals hug walls** → wrote F31 goal-scoring pipeline:

- **Root cause**: `find_frontier_clusters` buffers only against *unknown*
  (`buffer_cells` rings from the `-1` boundary); occupied cells never checked.
  `best_cell_in_cluster` filters size/blacklist/dist but has no obstacle-proximity
  test (no `data` in scope). F27 rejects goals *on* lethal cells; near-lethal
  passes → picks hug walls → feeds the F29 collision_monitor wedge.
- **F31 written** (`process/03-features/notdone/F31-goal-scoring-pipeline.md`, High):
  refactor selection into **filters + weighted scorers** (Nav2 `CriticManager`
  shape) with a per-cycle `CellCtx` + registry from `FrontierParams`. Kills the
  scattered `if params.x` guards and the F15 two-stage novelty hack (novelty
  becomes just a weighted scorer). First new tenant = **obstacle clearance**: new
  `clearance_field` BFS (distance-to-nearest-occupied), floor filter
  (`clearance ≥ R_inscribed + margin`) + bonus scorer (`-clearance`). Two
  must-gets: per-cycle [0,1] normalization; keep cluster/cell two-phase. Parity
  test (clearance weight 0 + novelty migrated = old behavior) is the regression
  anchor. F15/F30 migrate in as tenants; F27 relocates as a cell filter.
- Wall-standoff YAML lever (local `cost_scaling_factor` 5.0→3.0) still pending
  `colcon build` + real retest — F31 attacks the same wall-hug at goal selection,
  upstream of costmap tuning.

## Prior sessions (2026-07-18/20/21) — shipped + diagnosed

- **F27 lethal-goal guard shipped + verified live** (code/tests done; sim T06 /
  live T07 verification tasks still open). Robot no longer sends goals onto
  lethal cells. Fixed the `on_goal_result` stale-callback race (live `TypeError`
  crash) with regression tests.
- **Mini-config crash tuning** (`nav2_params_explore_real_mini.yaml`):
  `time_before_collision` 0.5→1.0, `robot_radius` 0.15→0.17 (true 0.16 + flared
  post base), MPPI+smoother linear speed 0.5→0.25. `STUCK_T_S` 7→20 so the
  explorer stops pre-empting Nav2 recovery.
- **Wedge diagnosis:** start-wedged robot never moves; Nav2's inner recovery is
  ClearLocalCostmap+retry (useless vs a real obstacle); Spin/BackUp live in the
  outer recovery it never reaches within the stuck window. → **F29** custom
  BackUp escape (feature written; collision_monitor source read 2026-07-21
  upgraded the probe to mandatory — reverse may be gated by the static check).
- **F28** (reason-tagged goal exclusion, per-reason TTL) and **F30**
  (path-distance Dijkstra frontier ranking, replaces Euclidean — kills
  through-wall goal picks) feature files written 2026-07-20/21. Neither has a
  task file yet.
- Pi is CPU-starved during nav: MPPI 8.6 Hz vs 20 desired; slam_toolbox TF
  queue-full drops. Throughput problem, upstream of any tolerance tuning.
