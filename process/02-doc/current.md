# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Status when we left off (2026-12-10) — low obstacles reach the costmap; strays open

- **TF37.2 is written and half proven.** The local costmap takes
  `/dome_nav/depth_points` as `depth_mark` and `depth_clear`. On the robot
  two cans at 0.34 m and 0.44 m were marked below the lidar plane and
  cleared when taken away (`results/TF37-results.md`).
- **Open in TF37.2: stray marks.** An empty floor marks 5 to 13 low cells
  per reading, from single bad depth pixels. Marking from 6 cm instead of
  4 cm did not help. Proposed, **not approved**: a filter that needs
  several points per cell. Whether strays disturb driving is untested.
- **Nav2 did not take the 320x180 cloud** (0.9 MB); cause not established.
  dome_vision's `depth_small_factor` default is now 4, so
  `/oak/depth_small` is 160x90.
- **F54 is filed, not approved:** no-go zones from the floor's appearance
  (sock, cable; a carpet edge stays drivable). First steps are a capture
  and a hand trial on images.
- **Not wired in:** nothing starts `depth_cloud` in dome2's
  `explore.launch.py`; only the local costmap sees low obstacles (the
  global planner does not).
- **Earlier today:** TF37.0 and TF37.1 done; dome_vision F73 and I08
  closed; camera pitch 4.0 degrees in dome2's URDFs; second-floor run
  renumbered F52 to F53 (`history.md`).
- **Carried over, unchecked:** the VM's `"look_pass": False` hand edit; sim
  lidar 455 samples and slam `minimum_travel_distance` 0.3 not run in sim.
- **Stale literate docs:** `11-launch_units.md` (source changed today),
  plus those listed on 2026-12-08; run `/literate` when wanted.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `design-survey.md` (decisions §7); what is left is F51.

### Next

**Approved to start: F37 (all steps, 2026-12-10) and F53 (2026-12-09).** Grouped by what each item waits on; the
rank file decides order across repos.

**Approved**

- **F37:** TF37.2 open on stray marks (filter step proposed, not
  approved). Then TF37.3, TF37.4; TF37.5, the demo, moves the robot.
- **F53** (was F52): one explore run (`up1`) on the second floor, robot +
  VM. TF53.0 done; preflight and discovery done (`TF53-results.md`). Next:
  block the stairs (TF53.1), reach check, run.

**Ready, not approved**

- **F54 (new 2026-12-10):** no-go zones from the floor's appearance (sock,
  cable; carpet edge allowed). Starts with a hand trial on captured images.
- **F51, TF51.4 and TF51.6 (lidar half):** obstacle prototype by hand from
  a saved map. No robot needed.
- **I13:** the param edits are offline; checking them needs the robot.
- **B2, the metre cost:** to be filed, now that the replay kept it.

**Waiting on something**

- **F51, TF51.1 (depth recording by hand):** on a robot session, shared
  with object discovery. **Checklist and record command:**
  `dome2/process/02-doc/design-object-discovery.md` §11. Objects are
  placed (2026-12-08). TF51.2, TF51.3 and TF51.5 wait on it.
- **F50, TF50.1:** on the user (tune, or build).
- **TF41.8 on `base2`–`base4`:** on their decision files, on the VM.

### Decisions pending

- **F50:** close it by tuning (`xy_goal_tolerance` 0.3 or `min_goal_dist_m`
  0.8) instead of new code? Whether slam's `pose` fires once per added
  scan is unverified (headers only on the robot).
- **F49:** pick the distance and pocket size from `scratchpad/tf49/`.
- **I24:** test the blacklist against the goal point, or widen the radius.
- **`expbegin.bash`, `expend.bash`, `expresume.bash`** post to `/intent`,
  which dome_nav no longer reads. Delete or keep?
- **F42:** keep or revert.
- **Rank file:** F37, F50, F51, F53, F54 and I35 are unranked; I33's `Now` line is stale.
- **Carpet:** avoid it, drive differently on it, or only record it? (spec
  open decision 7.) F54 only lets the robot cross its edge.
- **F54:** approve TF54.0 and TF54.1? Where the image work runs (dome_nav
  or dome_vision) is decided at TF54.2.
- **ToF ring:** buy four VL53L8CX carriers for the sides and rear, or not.
- **Blacklist near-duplicates chore:** nothing piles up (6 entries at most
  in 15 runs). Delete the chore?
- **Frontier markers:** draw unusable frontiers in another colour?
- **I17:** bring the obstacle layer back, or keep the teleop nudge.
- **Spec open decisions 1, 2, 6** (`spec.md`, *Open decisions*).
- **F36:** how `nav2` picks the nav-mode config. Decide at I13.
- **Audit:** `tunable_parameters.md` against F39.

### Later

- **TF36.5:** re-run on the robot, then retire `robot_explore.launch.py`
  (list the deletions for approval first).
- **Action-ACK timeouts:** check they're gone on the 8-vCPU dev VM.
- **`FootprintApproach`:** still `enabled: false` in the sim explore
  params (real is `true`); set it back.
- **TF15 T05:** live verify novelty scoring, on vs off.
- **Wall standoff:** retest on the robot with local `cost_scaling_factor` 3.0.
- **Process kit (`~/j3`):** `uv`-neutral `/checkpoint` and ruff hook,
  `verify/` folder, `ruff.toml`, a kit sync script.

### Cross-repo

- **`dome_mission` I02:** no `/amcl_pose` in the explore stack; its fix
  needs I13.

### Open features (`process/03-features/notdone/`)

- **F53 (high, was F52):** one explore run on the second floor. Approved.
- **F52:** drive faster on long goals. From the VM; three decisions open,
  not approved.
- **F51 (high):** the rest of the hierarchical map. Not approved.
- **F37:** low obstacles from OAK-D depth. Approved; TF37.0, TF37.1 done.
- **F54:** no-go zones from the floor's appearance. Not approved.
- **F50 (low):** "no goals left" only on a fresh map (I33 item 3).
- **F15:** T05 live verify.
- **F36:** robot + VM run; TF36.3 blocked on I13.
- **F41:** code done. TF41.8 (on new runs) and TF41.9 (live) open.
- **F42:** Nav2 composed in one process. TF42.5 has two runs; the second
  had bursts mid-run.

### Deferred (`process/03-features/deferred/`)

- **F49 (low):** frontier cleanup, stopped at TF49.1.
- **F47:** look at narrow openings. Code for TF47.0–TF47.3 and TF47.7 is
  in, untested; `look_pass` off. F51's *not entered* doors need its list.
- **F29:** BackUp escape, the start-wedge cure.
- **F43:** `domelog` plug-in; waits on `dome_telemetry` F04.

### Open issues

- **I13:** the real-robot Nav2 and SLAM params aren't migrated to Kilted.
- **I16:** the `.pgm`/`.yaml` export fails on some runs; `f112` has none.
- **I17:** a phantom obstacle under a stopped robot never clears.
- **I19 (low):** the Pi becomes unreachable during split runs.
- **I22 (low):** stuck 0.06 m from a goal; looks like a Nav2 stall.
- **I24 (medium):** goals return to the same hard frontier; cause found.
- **I30 (low):** shutdown map save; fix committed, not confirmed live.
- **I31 (medium):** the `nav2` unit started alone often hangs.
- **I33:** config fixed; the rest is F50.
- **I35:** a goal at the map's edge floods NavFn errors (from the VM).
- **I15** (clean stop mid-session) still needs a live check; in `closed/`.
