# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Status when we left off (2026-12-18)

- **F57 (the metre cost, was B2) is built behind `use_metre_cost`, off by
  default; the package is not rebuilt.** The cost is
  `L + 2 * max(0, 1.5 - L) - 0.3 * min(opening, 10)`; replay tables are in
  `TF57-results.md`. Left: the robot runs (TF57.4), then TF57.6.
- **NEXT for F57 (user): four explore runs in the same rooms,** two with
  `"use_metre_cost": False` and two with `True` in `EXPLORER_PARAMS`
  (`dome_nav/launch_units.py`), a rebuild after each change.

```bash
# pi, in ~/ros2_ws, after each change of use_metre_cost
colcon build --packages-select dome_nav
# pi, terminal 1
dm explore MAP=<name>
# pi, terminal 2
dm bag
# pi, terminal 3: THE ROBOT MOVES
dm explore-start
# pi, afterwards, in ~/ros2_ws/src/dome_nav
python3 tools/explore_report.py ~/.dome/telemetry/explore-<date>-<name>.jsonl
```

  Compare jumps, total time, distance, goals reached and failed, how each run
  ended, and whether the same rooms were found. To try a longer reach, add
  `"metre_min_reach_m": 2.0`.
- **`02-doc` was cleaned up:** `tunable_parameters.md` deleted, the Nav2
  listing cut, both design notes and `notes.md` brought up to date.
- **`TF51-hierarchical-map-rest.md` has an uncommitted edit from another
  session** (a line about dome_semantic F38).
- **Not yet run on the robot:** `dome_common` (I41), and the rarer timings of
  I46 and I47, which are tested with fakes only.
- **I48 is open:** the explorer gives up (20 s) before Nav2 recovers (30 s). To decide.
- **Also still to run (user): the I42 and I38 test below.** It checks two things built 2026-12-15 and
  not yet run: I42 (fewer, smaller depth clouds to Nav2) and I38 (a goal with no
  route left is dropped).

**The test.** Ctrl-C any old stack first. No `VOICE=1`. Claude runs nothing on the Pi
while the robot drives.

```bash
# pi, terminal 1
dm explore MAP=i42
# pi, terminal 2: each node's CPU and dropped packets
python3 ~/ros2_ws/src/dome_nav/tools/load_log.py i42
# pi, terminal 3
ros2 bag record -s mcap -o ~/.dome/bags/i42 --topics /map /scan /odom /tf /tf_static /plan /local_costmap/costmap /global_costmap/costmap /cmd_vel /explore/status /explore/markers /dome_nav/events /rosout
# vm
dm station
# pi, terminal 4: THE ROBOT MOVES
dm explore-start
```

- **Shut a door** when the robot is about 2 m short of it, on a goal at least 3 m
  past it. Pass: `unreachable` within about 10 s of the map showing the door.
- **Put a can or small box in its path.** Pass: it still steers around it.
- **Pass for I42:** Nav2 lives to the end, with no *"Unable to transform goal pose"*.
  Then read `~/.dome/telemetry/load-<date>-i42.jsonl`: did Nav2's `dropped` rise?
- **If the page shows no robot:** `nstat -az UdpRcvbufErrors` on the VM.

**Goal:** a *hierarchical map* (rooms, doors, all obstacles), not faster
exploration. Plan in `design-survey.md` (decisions §7); what is left is F51.

### Next

**Approved to start: dome2 F21's TF21.1, TF21.4 and TF21.5 (2026-12-14) and F53 (2026-12-09).** Grouped by what each item waits on; the rank file
decides the order of features across repos; issues are not ranked (dome2 F25).

**Approved**

- **dome2 F21:** built and driven; what is left is in dome2's `current.md`.
- **For both drives:** start commands in `notes.md`, *Launch*. Save the map by
  hand before Ctrl-C (`/dome_nav/save_map`; I30, F55).
- **F53** (was F52): one explore run (`up1`) on the second floor, robot +
  VM. TF53.0 done; preflight and discovery done (`TF53-results.md`). Next:
  block the stairs (TF53.1), reach check, run.

**Ready, not approved**

- **F51, TF51.4 and TF51.6 (lidar half):** obstacle prototype by hand from
  a saved map. No robot needed.
- **F36, TF36.3 (since approved, see the rank file):** nav mode on the explore config (was I13). Built offline,
  checked on the robot. `dome_mission` I02 and F04 wait on it; `dm nav2` does not.
- **F55:** save the map about once a minute while it changes (was I30).
- **F56 (low):** stop for low obstacles the costmap missed (was TF37.3).
- **F57, the metre cost (was B2):** filed 2026-12-18; TF57.0 next.

**Waiting on something**

- **F51, TF51.1 (depth recording by hand):** on a robot session, shared
  with object discovery (dome_semantic F38, TF38.2). **Checklist and record command:**
  `dome2/process/02-doc/design-object-discovery.md` §11. **Recorded
  2026-12-18:** bag `~/.dome/bags/disc1`, 4.7 minutes, with 640x360 depth.
  Not checked: whether it goes through a doorway, as TF51.1 asks. TF51.2, TF51.3 and TF51.5 wait on it.
- **TF41.8 on `base2`–`base4`:** on their decision files, on the VM.

### Decisions pending

- **F50:** close it by tuning (`xy_goal_tolerance` 0.3 or `min_goal_dist_m`
  0.8) instead of new code? Whether slam's `pose` fires once per added
  scan is unverified (headers only on the robot).
- **F49:** pick the distance and pocket size from `scratchpad/tf49/`.
- **`expbegin.bash`, `expend.bash`, `expresume.bash`** post to `/intent`,
  which dome_nav no longer reads. Delete or keep?
- **Carpet:** avoid it, drive differently on it, or only record it? (spec
  open decision 7.)
- **ToF ring:** buy four VL53L8CX carriers for the sides and rear, or not.
- **Frontier markers:** draw unusable frontiers in another colour?
- **Spec open decisions 1, 2, 6** (`spec.md`, *Open decisions*).

### Later

- **Unexplained, 2026-12-12:** the Nav2 container died between 09:40 and
  09:42; SLAM's heading correction went from 3 to 24 degrees in a 3 m drive.
- **Carried over:** the VM's `"look_pass": False` hand edit; sim lidar 455
  samples and slam `minimum_travel_distance` 0.3 not run in sim.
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

F54, F49, F47, F29, F43 and I35. The reason is in each file.

### Open issues

- **I38 (High, user):** the explorer kept a goal it could no longer reach. Built
  2026-12-15; needs the test above. Its extra stops near frontiers may not be worth
  keeping, and are lost if Nav2 is not ready.
- **I39 (priority not set):** grazed a post while turning at a goal. Fixed; close
  it when the robot passes that post without a touch.
- **I42 (High, user, 2026-12-16):** Nav2 gets positions late, then shuts down mid-run.
- **I43 (priority not set):** ends `EXPLORED_DONE` when an object blocks the only way out.
- **I44 (priority not set):** slam matched one room to the next and folded the map. Loop
  closing is now off, and `firstfloor3` came out good. Left: lidar stamps 0.1 s late.
- **I45 (priority not set):** the collision monitor held the robot by a sofa for 52 s,
  until the user nudged it; two goals lost.
- **I40 (priority not set):** stands still 0.65 m before a goal by the glass table.
- **I37 (priority not set):** Nav2's container crashes or is killed at every
  stop.
