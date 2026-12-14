# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Status when we left off (2026-12-14)

- **FIRST NEXT, on the robot: finish F37.** One run with a can on its side in
  the way (TF37.2), then the load with and without `LOW=1` (TF37.5). Steps:
  `results/TF37-results.md`. Pass the `low6` post again in that run (I39).
- **Runs `low6` and `low7` are done:** 9 of 10 and 8 of 9 goals. A can and a
  6 cm block were marked and passed. `low6` grazed a post; the fix
  (`yaw_goal_tolerance` 3.15, explore only) held in `low7`.
- **TF37.4 is done:** the depth filter and its node have tests.
- **In progress: `dm nav2` and `dm slam`** (dome2 F21, approved 2026-12-14).
  dome_nav's part (TF36.7) is built and checked by replay: unit `slam_localize`
  and `--goals person`. `dm nav2` drove on `low5` (dome2 TF21.6): set the pose in
  RViz at every start. `dm slam` and `dm save-map` worked on the robot (`viztest`).
- **New:** I39, I40, F56 (low).

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `design-survey.md` (decisions §7); what is left is F51.

### Next

**Approved to start: dome2 F21's TF21.1, TF21.4 and TF21.5 (2026-12-14), F54 (2026-12-11), F37
(2026-12-10) and F53 (2026-12-09).** Grouped by what each item waits on; the rank file
decides order across repos.

**Approved**

- **F37 (first):** left: a can on its side, TF37.5, and `LOW` on by default in
  `dm explore`. The rug edge went to F54, the stopper to F56.
- **dome2 F21 (TF21.1, TF21.4, TF21.5):** see the status above.
- **F54** (`results/TF54-results.md`): a rug or a tape strip blocks the robot. *Proposed (new step):* mark
  only small or thin things surrounded by floor. Needs rug frames (none
  saved); show pictures before changing the node. Still to run: a flat sock,
  hardwood, a recorded Nav2 goal past clutter. Then TF54.5, TF54.6.
- **For both drives:** start commands in `notes.md`, *Launch*. Save the map by
  hand before Ctrl-C (`/dome_nav/save_map`; I30, F55).
- **F53** (was F52): one explore run (`up1`) on the second floor, robot +
  VM. TF53.0 done; preflight and discovery done (`TF53-results.md`). Next:
  block the stairs (TF53.1), reach check, run.

**Ready, not approved**

- **Nav2 loses the robot's position for seconds** (no issue file yet; not dome2
  I02). *Theory:* depth clouds overflow the 208 KB UDP receive buffer. *Proposed:*
  a larger `net.core.rmem_default`/`rmem_max`, with the user's sudo.
- **F51, TF51.4 and TF51.6 (lidar half):** obstacle prototype by hand from
  a saved map. No robot needed.
- **F36, TF36.3 (since approved, see the rank file):** nav mode on the explore config (was I13). Built offline,
  checked on the robot. `dome_mission` I02 and F04 wait on it; `dm nav2` does not.
- **F55:** save the map about once a minute while it changes (was I30).
- **F56 (low):** stop for low obstacles the costmap missed (was TF37.3).
- **B2, the metre cost:** to be filed, now that the replay kept it.

**Waiting on something**

- **F51, TF51.1 (depth recording by hand):** on a robot session, shared
  with object discovery. **Checklist and record command:**
  `dome2/process/02-doc/design-object-discovery.md` §11. Objects are
  placed (2026-12-08). TF51.2, TF51.3 and TF51.5 wait on it.
- **TF41.8 on `base2`–`base4`:** on their decision files, on the VM.

### Decisions pending

- **F54:** is tape a known limitation? It looks like a cable to the rule.
- **F50:** close it by tuning (`xy_goal_tolerance` 0.3 or `min_goal_dist_m`
  0.8) instead of new code? Whether slam's `pose` fires once per added
  scan is unverified (headers only on the robot).
- **F49:** pick the distance and pocket size from `scratchpad/tf49/`.
- **`expbegin.bash`, `expend.bash`, `expresume.bash`** post to `/intent`,
  which dome_nav no longer reads. Delete or keep?
- **Rank file:** F37 is first, F54 second, the voice items last (user,
  2026-12-11). F50, F51, F53, F55, F56 and
  I37 to I40 are unranked; dome2 F21 too.
- **Carpet:** avoid it, drive differently on it, or only record it? (spec
  open decision 7.) F54 only lets the robot cross its edge.
- **ToF ring:** buy four VL53L8CX carriers for the sides and rear, or not.
- **Frontier markers:** draw unusable frontiers in another colour?
- **Spec open decisions 1, 2, 6** (`spec.md`, *Open decisions*).

### Later

- **Unexplained, 2026-12-12:** the Nav2 container died between 09:40 and
  09:42; SLAM's heading correction went from 3 to 24 degrees in a 3 m drive.
- **Carried over:** the VM's `"look_pass": False` hand edit; sim lidar 455
  samples and slam `minimum_travel_distance` 0.3 not run in sim; stale
  literate docs.
- **TF36.5:** re-run on the robot, then retire `robot_explore.launch.py`
  (list the deletions for approval first).
- **`FootprintApproach`:** still `enabled: false` in the sim explore
  params (real is `true`); set it back.
- **Wall standoff:** retest on the robot with local `cost_scaling_factor` 3.0.
- **Process kit (`~/j3`):** `uv`-neutral `/checkpoint` and ruff hook,
  `verify/` folder, `ruff.toml`, a kit sync script.

### Open features not listed above (`process/03-features/notdone/`)

- **F52:** drive faster on long goals (VM). Three decisions open, not approved.
- **F15:** T05 live verify. **F36:** robot + VM run; TF36.3 above.
- **F41:** TF41.8 (on new runs) and TF41.9 (live) open.
- **F42:** keep or revert? TF42.5 has two runs; the second had bursts.

### Deferred (`deferred/` in `03-features/` and `05-issues/`)

- **F49 (low):** frontier cleanup, stopped at TF49.1.
- **F47:** look at narrow openings. Code for TF47.0–TF47.3 and TF47.7 is
  in, untested; `look_pass` off. F51's *not entered* doors need its list.
- **F29:** BackUp escape, the start-wedge cure.
- **F43:** `domelog` plug-in; waits on `dome_telemetry` F04.
- **I35 (low):** a goal at the map's edge floods the log with NavFn errors.

### Open issues

- **I38 (High, user):** the explorer keeps a goal it can no longer reach, then says
  only "done" with frontiers left. Three fixes proposed, not planned.
- **I39 (priority not set):** grazed a post while turning at a goal. Fixed; close
  it when the robot passes that post without a touch.
- **I40 (priority not set):** stands still 0.65 m before a goal by the glass table.
- **I37 (priority not set):** Nav2's container crashes or is killed at every
  stop.
