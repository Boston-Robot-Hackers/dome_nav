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
