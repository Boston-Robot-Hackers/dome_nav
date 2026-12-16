# I42 Nav2 gets the robot's position late, then shuts itself down

**Priority**: High, ranked 1st (user, 2026-12-16)

**Date Created:** 2026-12-15

## Symptom

Run `i38` (2026-12-15, bag `~/.dome/bags/i38`), with `VOICE=1`:

- **20:00:25 to 20:00:29:** `controller_server` reports *"Unable to transform goal
  pose into costmap frame"*. Goal 15 aborts with `FOLLOW/TF_ERROR`. The robot and
  the goal were both in clear space.
- **20:00:34:** *"SERVER controller_server IS DOWN after not receiving a heartbeat
  for 4000 ms. Shutting down related nodes."* The robot never moves again.
- **20:01:11:** `nav2_container` segfaults (exit code -11; compare I37).
- **20:01:41:** the explorer ends `EXPLORED_DONE`. It did not notice.

**Seen before:** bag `low7` has the same order of events from 13:18:25 on 2026-12-14,
after its exploring had ended, with no voice running.

## What was checked

- **Positions were published on time.** The bag has no gap over 1 s in
  `odom -> base_footprint` or `map -> odom`. Receivers had them up to 1.2 s late:
  Nav2, `depth_cloud`, the lidar's `getTransform`.
- **Packets were dropped for lack of buffer:** 37,947 since boot, 5,348 of them on
  programs still running afterwards.
- **The depth clouds were bigger than the buffer.** 143 KB (`depth_points`) plus up
  to 86 KB (`depth_marks`), ten times a second, against `net.core.rmem_default` of
  208 KB. Nav2 takes everything over UDP since I36.
- **The Pi was overloaded:** load 14 on 4 cores, 264 late control loops, slam
  dropping scans, `ekf_filter_node` late. `low6`, also with depth, had none of the
  late loops. Nav2 used about 90% of a core, the two voice programs about 40%.
- **Claude's own checks** (several `ros2` commands) started at 20:00:22, 3 s before
  the first error. The load was already 14; they may have set it off.

## Latest theory

The depth clouds fill Nav2's receive buffer whenever it is briefly busy. Position
messages are dropped with them and re-sent late.

**Not proven:** that the drops were Nav2's, or that they held positions. CPU overload
alone could also explain it. Why the controller's heartbeat stopped is not known.

## Built 2026-12-15, not yet run on the robot

- **Nav2 is sent every second depth result** (`DEPTH_PUBLISH_EVERY`), about 5 a
  second. The filter still sees all ten, so its five-in-a-row rule is unchanged; a
  mark comes about 0.1 s later. The local costmap updates 5 times a second.
- **Each result is thinned:** clearing readings every second row and column, one mark
  per 2.5 cm cube. About 229 KB becomes 48 KB. On 972 clouds of `low7` no 5 cm cell
  lost its mark.
- **`tools/load_log.py`** records each node's CPU, dropped packets and waiting bytes
  once a second.

## Next

Repeat the run without voice, with the logger. Do not run `ros2` commands on the Pi
while it drives.

- **Nav2's `dropped` rises just before positions go late:** the buffer is the cause;
  raise `net.core.rmem_default` and `rmem_max` (the user's decision, not done).
- **No drops and the CPU is full:** overload; give the Pi less to do.

**Maybe the same fault:** in this run the VM received no `odom -> base_footprint`,
so the map page drew no robot. Check `nstat -az UdpRcvbufErrors` on the VM.
