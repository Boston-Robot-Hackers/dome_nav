# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~6 KB / 120 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Status when we left off (2026-12-15)

- **FIRST NEXT (user): the test below.** It checks two things built 2026-12-15 and
  not yet run: I42 (fewer, smaller depth clouds to Nav2) and I38 (a goal with no
  route left is dropped).
- **Run `i38`:** 13 of 16 goals, then Nav2 got the robot's position late and shut
  itself down. Evidence, and what is not proven, in I42.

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
decides order across repos.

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

- **F54** (user, 2026-12-15): colour clutter marks, too many false positives
  (tape, a rug, the carpet beside a shoe). Code stays, off by default.
- **F49 (low):** frontier cleanup, stopped at TF49.1.
- **F47:** look at narrow openings. Code for TF47.0–TF47.3 and TF47.7 is
  in, untested; `look_pass` off. F51's *not entered* doors need its list.
- **F29:** BackUp escape, the start-wedge cure.
- **F43:** `domelog` plug-in; waits on `dome_telemetry` F04.
- **I35 (low):** a goal at the map's edge floods the log with NavFn errors.

### Open issues

- **I38 (High, user):** the explorer kept a goal it could no longer reach. Built
  2026-12-15; needs the test above. Its extra stops near frontiers may not be worth
  keeping, and are lost if Nav2 is not ready.
- **I39 (priority not set):** grazed a post while turning at a goal. Fixed; close
  it when the robot passes that post without a touch.
- **I41 (High, user, 2026-12-15):** `write_config` empties its cached file
  before writing it; `dome_home()` is duplicated in dome_telemetry. Ranked 3rd.
- **I42 (ranked 1st, user, 2026-12-16):** Nav2 gets positions late, then shuts down mid-run.
- **I44 (priority not set):** slam matched one room to the next and folded the map. Loop
  closing is now off, and `firstfloor3` came out good. Left: lidar stamps 0.1 s late.
- **I45 (priority not set):** the collision monitor held the robot by a sofa for 52 s,
  until the user nudged it; two goals lost.
- **I40 (priority not set):** stands still 0.65 m before a goal by the glass table.
- **I37 (priority not set):** Nav2's container crashes or is killed at every
  stop.
