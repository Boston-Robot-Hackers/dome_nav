# I39 The robot grazes a post while turning to a heading nobody needs

**Priority**: not set

**Date Created:** 2026-12-14

## Symptom

Run `low6`, goal 10, 2026-12-14. The robot touched a post (seen by the user). The
closest lidar distance was at 12:40:03.8: 17 cm from the robot's centre to the
post, with the post on its right side. The robot's radius is 16 cm and nothing
sticks out (user).

The goal ended as `reached` and the run as `DONE`. Nothing was logged.

## Cause

Every explorer goal asks for heading 0 in the map frame
(`explorer_manager_node.py`, `orientation.w = 1.0`). Nobody chose that heading.
Nav2 calls the goal reached only when both hold
(`config/nav2_params_explore_real.yaml`, `general_goal_checker`):

- the robot is within `xy_goal_tolerance`, 0.5 m
- its heading is within `yaw_goal_tolerance`, 1.0 rad (57 degrees)

The robot came in heading about 170 degrees, so it had to turn round beside the post.

| Time | To goal | Heading | Centre to nearest obstacle | |
|---|---|---|---|---|
| 12:40:00.97 | 0.47 m | 169 | 0.49 m | Near enough; heading wrong |
| 12:40:01.97 | 0.36 m | 172 | 0.46 m | Drives on |
| 12:40:02.97 | 0.21 m | 190 | 0.26 m | Begins to turn left |
| **12:40:03.77** | 0.10 m | 216 | **0.17 m** | Closest |
| 12:40:05.47 | 0.12 m | 257 | 0.19 m | Still turning beside the post |
| 12:40:06.47 | 0.10 m | 301 | 0.23 m | 303 is 57 degrees from 0 |
| 12:40:06.65 | | | | `goal_result: reached` |

Three things let the turn happen so close to the post:

- **The controller stops keeping its distance near a goal.** Within
  `near_goal_distance` (0.5 m), MPPI's `CostCritic` drops the cost of being near
  an obstacle and counts only near-collision (read in Nav2's `kilted` source,
  `cost_critic.cpp`).
- **The margin is 1 cm.** `robot_radius` is 0.17 m. The local cost at the robot's
  centre peaked at 96 of 100; 99 means collision, so Nav2 saw a legal position.
- **The collision monitor's circle is 0.14 m,** inside the body on purpose (see
  the comment in the params file). It did nothing during the contact.

**Not the cause:** detection. The lidar saw the post, and both costmaps had it at
99 or 100 throughout. The F37 depth filter plays no part.

## How to reproduce

### From the recording (no robot)

Prints the table above and draws the picture:

```bash
cd ~/ros2_ws/src/dome_nav
python3 scratchpad/low6_post/clearance.py ~/.dome/bags/low6/low6_0.mcap /tmp/closest.png
```

Picture: `scratchpad/low6_post/closest.png`. The script's times and goal are for
this run only. Telemetry: `~/.dome/telemetry/explore-2026-12-14-low6.jsonl`,
`goal_num` 10.

### On the robot, anywhere (not yet tried)

The same layout, simplified to a straight approach. Distances are from the
robot's centre at the start, in the direction it faces.

| Thing | Ahead | To the side |
|---|---|---|
| Post, about 18 x 19 cm as seen by the lidar | near face from 2.1 to 2.3 m | nearest edge 8 cm right, the rest further right |
| Wall piece, parallel to the path | from 1.45 to 1.9 m | 52 cm left |
| Goal | 2.19 m | 19 cm left |

The gap between the post and the wall piece is about 60 cm. The goal is 27 cm from the post. A
box tall enough for the lidar (over 17 cm) can stand in for the post.

1. Start the stack on a new map name. The start pose becomes (0, 0), heading 0. Do
   **not** run `dm explore-start`.

   ```bash
   cd ~/ros2_ws/src/dome2
   dm explore MAP=i39
   ```

2. Release the master stop, stay within reach of it, then send the goal. `z: 1.0,
   w: 0.0` asks for a heading opposite to the approach, as in `low6`. **The robot
   moves.**

   ```bash
   source ~/ros2_ws/install/setup.bash
   ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 2.19, y: 0.19}, orientation: {z: 1.0, w: 0.0}}}}"
   ```

3. **Expected with the fault:** it drives to within 0.5 m of the goal, carries on,
   and turns round beside the post.
4. **Control:** the same start and goal with `orientation: {z: 0.0, w: 1.0}`, the
   heading it already has. It should stop about 0.5 m short and never reach the post.

MPPI samples at random, so paths differ between runs. Repeat each case a few times
and compare the closest distance, not only whether it touched.

### Conditions of the original run

- `dm explore MAP=low6 LOW=1`, then `dm explore-start`. dome_nav `067ee6e`, dome2
  `3042857`, `ros-kilted-nav2-mppi-controller` 1.4.2.
- Goal 10 was sent at 12:39:51.49 from map (3.04, 0.78), heading 304 degrees, to
  (2.118, -1.150). The last 0.7 m was driven at 0.10 to 0.19 m/s.
- The post's lidar returns span x 2.02 to 2.20, y -0.88 to -0.70 in the map frame.

## Fix

1. **Accept any heading: done 2026-12-14, driven in `low7`.** `yaw_goal_tolerance`
   went from 1.0 to 3.15 in `nav2_params_explore_real.yaml`, as the sim params
   already had. Test: `test_explore_goal_is_reached_at_any_heading`. Goal 10 would
   have ended near 12:40:01, about 48 cm from anything. It also saves the turning
   time at other goals. *To check:* whether the turn helps the map, since slam
   adds scans by movement (I33).
2. **If it still passes too close:** lower `near_goal_distance` (0.5 to about
   0.25 m), or raise `robot_radius` (0.17 m). A larger radius makes narrow doors
   harder and can leave the robot stuck beside a wall.

F36's nav mode will want real headings, so the first fix belongs to the explore
config only.

## Checked on the robot: `low7`, 2026-12-14

- 3.15 was loaded (read from the running controller). Each of the 8 goals reached
  ended 0.46 to 0.53 m short of the goal, with no turn to a heading.
- The closest lidar return while moving was 23 cm from the robot's centre (17 cm in
  `low6`).
- **Not repeated:** the pass by the post. The run started from another place.

**To close:** run the layout above, or drive past the post again, without a touch.
The 1 cm margin (fix 2) is still there: in `low7` the robot passed a 6 cm block,
away from any goal, with about 3 cm to spare.
