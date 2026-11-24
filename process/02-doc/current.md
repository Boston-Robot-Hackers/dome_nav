# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~8 KB / 150 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Pick up here (2026-11-23)

**Placement + launch units landed (code, tests, docs) — needs a robot + VM run.**

- **Spec rewritten** for all of dome_nav (`spec.md`): stays on Kilted; node
  placement (robot only / remote only / either) is architecture; modes are
  named `slam` / `explore` / `nav` (letters A/E/B retired);
  middleware-agnostic.
- **F36 launch units** (here) + **dome2 F10 per-entry launch args**: dome_nav
  nodes are units `slam`, `nav2`, `explorer` (`dome_nav/launch_units.py`);
  `robot.launch.py --unit` and a new `remote.launch.py`. dome2's launchers
  offer every unit that *can* run on their side; a mode is an `--options`
  set. `nav2` is robot-only while it includes the safety stop.
- **`--mode` is gone** — `bl dome_nav robot.launch.py --unit slam` (the
  default) replaces `--mode slam`.
- Tests: dome_nav 261 pass (4 known live-stack `test_map_validation`);
  dome2 150 pass, 9 skipped. All four launch files parse with `--help`.

**First robot + VM run (2026-11-23, `n2301`):** placement passed (dome2
TF10.6). Exploration failed: a phantom cell under the robot made every plan
`START_OCCUPIED` (I17), and the explorer blacklisted 25 frontiers (I14).
**I14 and I15 are fixed** (committed with this checkpoint).

**Do next (TF36.5 re-run):** on the VM `git pull` + `colcon build
--packages-select dome_nav` (the explorer runs there). Relaunch robot
`--options "d sl n"` and VM `--options "e"`, **teleop the robot ~0.5 m**,
then send the `ExploreArea` goal. Cross-machine CLI checks need
`ros2 node list --no-daemon --spin-time 10` (default spin is too short).

**Watch out: `uv` is not installed here** — ruff-on-edit is silently off;
run `ruff` by hand and use `python3 -m pytest` (dome2:
`/usr/bin/python3 -m pytest`).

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
- **F36** launch units — code done; robot + VM run pending; TF36.3 blocked on
  I13.

### Deferred (`process/03-features/deferred/`)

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
- **I17** a phantom obstacle under a stopped robot never clears (global
  costmap is static-only). **Decision needed:** obstacle layer back, or keep
  the teleop-nudge workaround.

Fixed 2026-11-23, live re-run pending: **I14** (START_OCCUPIED blacklisted
every goal; wedge reported EXPLORED_DONE) and **I15** (traceback on stop
during a session) — both in `closed/`.
