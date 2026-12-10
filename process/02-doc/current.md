# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Status when we left off (2026-12-10) — F37 started; its depth source exists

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

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `design-survey.md` (decisions §7); what is left is F51.

### Next

**Approved to start: F37 (all steps, 2026-12-10) and F53 (2026-12-09).** Grouped by what each item waits on; the
rank file decides order across repos.

**Approved**

- **F37:** TF37.2 next (costmap source; needs base for TF). TF37.5, the
  demo, moves the robot.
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
- **Rank file:** F37, F50, F51 and F53 are unranked; I33's `Now` line is stale.
- **Carpet:** avoid it, drive differently on it, or only record it? (spec
  open decision 7.)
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
- **F37:** low obstacles from OAK-D depth. Approved; TF37.0 done.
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
