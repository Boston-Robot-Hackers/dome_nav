# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Status when we left off (2026-12-11, evening) — F54 built, not yet run on the robot

- **F54 (floor clutter) is approved and built:** the `floor_clutter` unit and
  its own `clutter_layer` in the local costmap (explore config only). Checked
  with made-up images against Nav2's costmap node; **never run on the real
  camera**. Decisions and results: `results/TF54-results.md`.
- **Next step, the user drives:** start dome_vision, then the units
  `floor_clutter`, `slam` (`--map_name clutter_test`) and `nav2`. In RViz
  watch `/local_costmap/costmap` and `/dome_nav/clutter_overlay/compressed`
  (Reliability Best Effort). A sock and a cable must be marked and stay
  marked as they pass under the nose; bare carpet and hardwood must not be.
  Then a goal past the sock.
- **After that:** start the unit from dome2's `explore.launch.py`, write the
  tests (TF54.5; record a few frames during the drive), demo (TF54.6).
- **Watch for:** late reaction at 0.4 m/s (clutter is seen about 0.5 m from
  the robot's front edge), rugs mostly marked, tight doorways.
- **F37 is paused at TF37.2:** the stray filter is built and running, but not
  checked in the costmap. `/tmp` was wiped, so its scripts and frames are gone.
- **The robot's WiFi stalled during a drive (16:52 to 16:57)** and nodes froze;
  it was not a crash. Cause open: coverage, or images sent to RViz. A logger
  writes `~/wifi.log` until the next reboot.
- **Trial scripts** are in `~/tf54_recovered/`; the first frames are lost.
- **Carried over:** Nav2 did not take the 320x180 cloud (cause unknown); the
  VM's `"look_pass": False` hand edit; sim lidar 455 samples and slam
  `minimum_travel_distance` 0.3 not run in sim; stale literate docs.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `design-survey.md` (decisions §7); what is left is F51.

### Next

**Approved to start: F54 (2026-12-11, ahead of finishing F37), F37 (2026-12-10)
and F53 (2026-12-09).** Grouped by what each item waits on; the rank file
decides order across repos.

**Approved**

- **F54:** TF54.3 and TF54.4 built; the first drive with the real camera is
  next, then TF54.5 and TF54.6.
- **F37 (rank 1):** TF37.2, check the stray filter in the costmap. Then
  TF37.3, TF37.4; TF37.5, the demo, moves
  the robot.
- **F53** (was F52): one explore run (`up1`) on the second floor, robot +
  VM. TF53.0 done; preflight and discovery done (`TF53-results.md`). Next:
  block the stairs (TF53.1), reach check, run.

**Ready, not approved**

- **F51, TF51.4 and TF51.6 (lidar half):** obstacle prototype by hand from
  a saved map. No robot needed.
- **I13:** the param edits are offline; checking them needs the robot.
- **B2, the metre cost:** to be filed, now that the replay kept it.

**Waiting on something**

- **F51, TF51.1 (depth recording by hand):** on a robot session, shared
  with object discovery. **Checklist and record command:**
  `dome2/process/02-doc/design-object-discovery.md` §11. Objects are
  placed (2026-12-08). TF51.2, TF51.3 and TF51.5 wait on it.
- **TF41.8 on `base2`–`base4`:** on their decision files, on the VM.

### Decisions pending

- **F50:** close it by tuning (`xy_goal_tolerance` 0.3 or `min_goal_dist_m`
  0.8) instead of new code? Whether slam's `pose` fires once per added
  scan is unverified (headers only on the robot).
- **F49:** pick the distance and pocket size from `scratchpad/tf49/`.
- **I24:** test the blacklist against the goal point, or widen the radius.
- **`expbegin.bash`, `expend.bash`, `expresume.bash`** post to `/intent`,
  which dome_nav no longer reads. Delete or keep?
- **Rank file:** F37 is first and the voice items last (user, 2026-12-10).
  F50, F51, F53, F54 and I35 are unranked; F54 is proposed right after F37.
  The `Now` lines of F37 and I33 are stale.
- **Carpet:** avoid it, drive differently on it, or only record it? (spec
  open decision 7.) F54 only lets the robot cross its edge.
- **ToF ring:** buy four VL53L8CX carriers for the sides and rear, or not.
- **Frontier markers:** draw unusable frontiers in another colour?
- **I17:** bring the obstacle layer back, or keep the teleop nudge.
- **Spec open decisions 1, 2, 6** (`spec.md`, *Open decisions*).
- **F36:** how `nav2` picks the nav-mode config. Decide at I13.

### Later

- **TF36.5:** re-run on the robot, then retire `robot_explore.launch.py`
  (list the deletions for approval first).
- **`FootprintApproach`:** still `enabled: false` in the sim explore
  params (real is `true`); set it back.
- **Wall standoff:** retest on the robot with local `cost_scaling_factor` 3.0.
- **Process kit (`~/j3`):** `uv`-neutral `/checkpoint` and ruff hook,
  `verify/` folder, `ruff.toml`, a kit sync script.

### Open features not listed above (`process/03-features/notdone/`)

- **F52:** drive faster on long goals (VM). Three decisions open, not approved.
- **F15:** T05 live verify. **F36:** robot + VM run; TF36.3 blocked on I13.
- **F41:** TF41.8 (on new runs) and TF41.9 (live) open.
- **F42:** keep or revert? TF42.5 has two runs; the second had bursts.

### Deferred (`process/03-features/deferred/`)

- **F49 (low):** frontier cleanup, stopped at TF49.1.
- **F47:** look at narrow openings. Code for TF47.0–TF47.3 and TF47.7 is
  in, untested; `look_pass` off. F51's *not entered* doors need its list.
- **F29:** BackUp escape, the start-wedge cure.
- **F43:** `domelog` plug-in; waits on `dome_telemetry` F04.

### Open issues

- **I13:** the real-robot Nav2 and SLAM params aren't migrated to Kilted.
  `dome_mission` I02 waits on it.
- **I16:** the `.pgm`/`.yaml` export fails on some runs; `f112` has none.
- **I17:** a phantom obstacle under a stopped robot never clears.
- **I19 (low):** the Pi becomes unreachable during split runs.
- **I22 (low):** stuck 0.06 m from a goal; looks like a Nav2 stall.
- **I24 (medium):** goals return to the same hard frontier; cause found.
- **I30 (low):** shutdown map save; fix not confirmed live. Nor is closed
  I15's (clean stop mid-session).
- **I31 (medium):** the `nav2` unit started alone often hangs.
- **I35:** a goal at the map's edge floods NavFn errors (from the VM).
