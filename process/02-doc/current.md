# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Status when we left off (2026-12-08) — backlog cleaned; F51 filed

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

### Next

**Approved to start: nothing.** Grouped by what each item waits on; the
rank file decides order across repos.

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
- **Rank file:** F37, F50 and F51 are unranked; I33's `Now` line is stale.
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

- **`dome_vision`:** `/oak/camera_info` does not describe the depth image
  (`design-survey.md` §6). Not filed there.
- **`dome_mission` I02:** no `/amcl_pose` in the explore stack; its fix
  needs I13.

### Open features (`process/03-features/notdone/`)

- **F51 (high):** the rest of the hierarchical map. Not approved.
- **F37:** low obstacles from OAK-D depth; its detector is shared with F51.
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
- **I15** (clean stop mid-session) still needs a live check; in `closed/`.
