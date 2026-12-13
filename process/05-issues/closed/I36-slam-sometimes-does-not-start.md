# I36 slam_toolbox sometimes never becomes active at startup

**Priority**: Medium (triage 2026-12-12: do now, with I31)

**Date Created:** 2026-12-12

Split out of I13, which held the earlier evidence.

## Symptom

`slam_toolbox` runs but stays `inactive`, so there is no `/map` and no
`map → odom`. Nothing retries. It affects every unit or launch that starts
`slam`.

## What was checked

**3 of 34 slam starts in the robot's logs, 2026-12-04 to 12-12,** never logged
*"Slamtoolbox node is activating"*:

| Start | What the log shows |
|---|---|
| 2026-12-06 10:42 (`f11d`) | *"failed to send response to /slam_toolbox/change_state (timeout)"* |
| 2026-12-09 16:19 (`up1`) | *"Failed to make transition 'TRANSITION_CONFIGURE'"* |
| 2026-12-12 07:27 (`clutter_test2`, `slam` unit alone) | the same as `up1` |

- **The two messages may be two different faults.**
- **The last two logged *"Failed to make transition"* about when the slam
  process started,** within a second of it.
- **Earlier, from I13:** 4 of 31 starts up to 2026-11-17 failed with the
  `change_state` timeout. One of them had slam starting alone, so load raises
  the odds but is not needed. Four starts after the Fast DDS 3.2.5 upgrade
  were clean.
- `slam_manager` still logs *"Loaded saved map"* and *"Pose graph saved"* in
  this state, so its messages do not show the fault.

## Latest theory

Unverified. A discovery race at startup: the configure request, or its reply,
is sent before the other side is matched. Upstream's
`online_async_launch.py` sends configure once and never retries.

## Ways forward

- **Candidate:** upstream's own `use_lifecycle_manager` argument (default
  `false`), which hands the start to Nav2's lifecycle manager. Not read or
  tried yet: whether it retries.
- **Rejected earlier (I13):** our own check-and-activate helper, as a kludge.
- Look at it together with I31, also a start-up fault through better_launch's
  include. A shared cause is only a guess.

**Check:** about 20 starts in a row reach `active`. The robot need not move.

**Workaround:** `ros2 lifecycle get /slam_toolbox`; if it is not `active`,
restart the unit.

## Findings 2026-12-12: at least two faults

**1. A second slam was running (`clutter_test2`, 2026-12-12 07:27).** The
configure request was refused 2 ms after the new process started, too soon for
it to have answered. An earlier slam launch ran from 07:25:00 to 07:29:32, so
that one answered, being active already. The new one was never configured.

**`up1` (2026-12-09 16:19) may be the same; unproven.** The refusal came 0.67 s
after the start, and no other slam was found in the logs.

**2. A lost reply (`f11d`, 2026-12-06).** Still the discovery-race theory. That
is 1 start in 34, so 20 or 30 clean starts prove nothing about it.

**`use_lifecycle_manager` looks like no fix.** The messages in Nav2's lifecycle
manager library say it aborts bringup when a transition fails. Read from the
binary's strings, not its source.

**Rejected by the user (2026-12-12):** having the `slam` unit refuse to start
while another `/slam_toolbox` is on the graph. Stop the old slam launch before
starting a new one.

## A third fault, 2026-12-12 evening: slam goes deaf

`dome2/tools/startup_soak.py`, robot still, slam and Nav2 started side by
side, each ROS 2 launch file as its own process. Results are in
`~/startup_soak/` on the robot.

| Run | Fast DDS shared memory | Good starts |
|---|---|---|
| `174507`, just after `/dev/shm/fastdds_*` was cleared and base restarted | on | 3 of 3 |
| `183217` | on | **9 of 30** |
| `211243`, nothing cleared before it | **off** | **10 of 10** |

- **20 of the 21 failures look the same.** slam logs *"Activating"*, then
  nothing: no scan handled, no `get_state` reply, no `map → odom`. Nav2
  gives up after 60 s. It still quits promptly on Ctrl-C.
- The other one (cycle 9) never got past *"Configuring"*.
- Base's scans and position were arriving after every cycle.

**Probable cause:** Fast DDS's shared-memory transport. "Off" means
`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` on slam and Nav2 only; base was unchanged.

**Not proven yet:** the failures may come in streaks. Left to do: 10 cycles
with it on again, then 30 with it off.

**Candidate fix, not decided:** that setting for slam and Nav2, or for the
whole robot once its cost with the camera is measured.

**Suspected link:** `nav2_container` ended badly at every stop, killed or with
exit code -11, with shared memory on or off. It may be what leaves shared
memory damaged.

## The jam came back, 2026-12-12 21:26 (unattended, wheels off the floor)

Run `212434`, shared memory **on**, meant to be 10 cycles. slam came up in all
three it did, so the deaf fault did not repeat. The run ended in a jam:

| Time | Event |
|---|---|
| 21:26:28.2 | `nav2_container` crashed while stopping, exit code -11 |
| 21:26:29.0 | last output from slam's launcher, also stopping; it then hung and was killed after 20 s |
| 21:26:50 | `sem.fastdds_port7014_mutex` found stuck |

- **This is the second jam of the day.** Both followed a stop in which
  `nav2_container` ended badly and a launcher had to be killed.
- **Probable, not proven:** the crash leaves the lock shut. The launcher hung
  before it was killed, so the kill is less likely to be the cause.
- **The 30 cycles with shared memory off did not run:** the script refuses to
  start while a lock is stuck. They are still to do.

Totals for the day, slam and Nav2 each in its own process: shared memory on,
14 of 36 good; off, 10 of 10.

## Fix written 2026-12-12, not committed

`launch_units.py`: `slam` and `nav2` now start the upstream launch file as a
`ros2 launch` process, and everything they start runs with
`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. Tests cover both.

**One difference from the test runs:** there the `better_launch` launcher was
off shared memory too. A unit can't set that for its own launcher.

Left: build, then 30 starts of the real launch files on the robot.

## The fix held, 2026-12-13

Built, then 30 starts of the real launch files on the robot (wheels off the
floor, run `~/startup_soak/20261213-071809-nav`): **30 of 30 good.**

- slam was active in 4 to 8 s, and once in 17.8 s (cycle 5); Nav2 in 11 to
  17 s, and once in 31.4 s (the same cycle).
- The launcher itself was on shared memory, as in normal use, so the open
  difference above is settled.
- No lock was stuck at the end, though Nav2 still ended badly at all 30 stops
  (I37).
- Shared memory as the cause is strongly supported: off, 40 of 40 good; on,
  14 of 36.

Left: commit and close. `dm explore` itself has not been run with the fix.

**Closed 2026-12-13.** Fixed and checked on the robot.
