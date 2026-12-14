# Nav2 parameters against upstream

**Date Created:** 2026-12-02

The five `config/nav2_params_*.yaml` files compared with the sample file of
the installed Nav2 (1.4.2, Kilted):
`/opt/ros/kilted/share/nav2_bringup/params/nav2_params.yaml`, 389 parameters.
Then, for the file the robot explores with, **whether each difference is
justified**, taking upstream as well tuned.

Regenerate the listing with
`python3 scratchpad/nav2_params_vs_upstream.py <node>` (or `count`).

## Counts

| File | Loaded by a launch file | Same | Changed | Added | Absent |
|---|---|---|---|---|---|
| `explore_real` | yes | 225 | 40 | 19 | 124 |
| `explore_sim` | yes | 248 | 29 | 20 | 112 |
| `real` | yes | 302 | 26 | 18 | 61 |
| `localization_real` | yes | 306 | 22 | 18 | 61 |
| `explore_real_mini` | no | 312 | 16 | 7 | 61 |

- *Absent* is mostly whole nodes we do not run (AMCL, map server and saver,
  keepout and speed filters, loopback simulator) and optional extras
  (Groot, service introspection, the route smoother).
- An absent parameter takes the C++ default, which is not always the
  sample file's value.
- Counts were taken with inflation at 0.5 m / 4.0 and
  `PathFollowCritic.threshold_to_consider` at 0.5 in `explore_real`.

## What upstream is tuned for

The sample file assumes a robot of radius 0.22 m at up to 0.5 m/s, a
desktop-class computer (2000 MPPI samples, visualisation on), a known map
with AMCL, and precise arrival (0.25 m, 0.25 rad). A difference is
justified when our robot or task differs on one of those; otherwise it is
a candidate to put back.

## `explore_real`: each difference judged

Verdicts: **keep** (a reason that holds), **put back** (no reason found
and upstream's value fits us), **test** (a reason exists but is unproven,
or the choice has a cost we have not measured).

### Robot size and hardware: keep

| Parameter | Upstream | Ours | Why it holds |
|---|---|---|---|
| `robot_radius` (both costmaps) | 0.22 | 0.17 | The robot is 0.16 m plus 1 cm. |
| `enable_stamped_cmd_vel` | (default true) | false | Our base takes `Twist`. |
| MPPI `batch_size` | 2000 | 1000 | The Pi already misses the 20 Hz control loop. Cost: half the candidate moves. |
| MPPI `transform_tolerance` | 0.1 | 0.3 | TF on the Pi goes stale past 0.1 s under MPPI load. |
| MPPI `visualize` | true | false | CPU. |
| `lethal_cost_threshold`, `unknown_cost_value`, `trinary_costmap` | defaults | 65, -1, true | Reads a live SLAM map. No effect on a 0/100/-1 map. |
| Static layer `footprint_clearing_enabled` | (default false) | true | F46: a mapped cell under the robot no longer blocks the start. |

### The task is exploring: keep

| Parameter | Upstream | Ours | Why it holds |
|---|---|---|---|
| `xy_goal_tolerance` / `yaw_goal_tolerance` | 0.25 / 0.25 | 0.5 / 3.15 | A frontier goal is approximate; arriving exactly buys nothing. Any heading will do: turning to one grazed a post (I39). |
| Planner `tolerance` | 0.5 | 0.1 | Recorded: 0.5 let an unreachable goal count as reached without moving. |
| `GoalCritic` and `PathFollowCritic` `threshold_to_consider` | 1.4 | 0.5 | Recorded: 1.4 made the robot crawl near the goal. The two must be equal; tested 2026-12-02 (`TF46-results.md`). |
| `CostCritic.near_goal_distance` | 1.0 | 0.5 | Follows the two thresholds. The C++ default is 0.5. |
| `vx_max`, `wz_max`, smoother `max_velocity` | 0.5, 1.9 | 0.4, 1.0 | Recorded: a gentler cap for exploring. |

### No reason found: put back

**Applied 2026-12-02** (TF46.8): all six rows below now match upstream,
with reverse at -0.28. The table shows the values as they were. Not yet
run on the robot. The counts and the listing below predate this.

Git history gives only *"audit vs upstream"* or a file rename for these
(commits `a198190`, `2188386`, `fa2d875`); the comments say what upstream
is, not why ours differs.

| Parameter | Upstream | Ours | Why it should go back |
|---|---|---|---|
| MPPI `vx_min` (and smoother `min_velocity`) | -0.35 | -0.6 | The comment says the robot *can* reverse at 0.6, which is not a reason to. Reverse is now faster than forward (0.4), so the controller reverses where upstream would turn. Scaled to our forward cap it is about -0.28. |
| `PathAngleCritic.offset_from_furthest` | 4 | 20 | It aims the heading check 1 m down the path instead of 0.2 m; on a short path, always at its end. |
| `PathAlignCritic.cost_weight` | 14 | 10 | Weakens the pull onto the path line. |
| `PathFollowCritic.offset_from_furthest` | 5 | 6 | Trivial; no reason to differ. |
| Local costmap `width` / `height` | 3 | 5 | MPPI looks about 1.1 m ahead and the path is pruned at 1.7 m. The larger window costs CPU and keeps stale lidar marks: on 2026-12-02 its lethal areas were twice as thick as the mapped walls. The explorer reads it only for the failure dump. |
| Smoother `max_accel` / `max_decel` | 2.5, 3.2 | 0.8, 2.0 | MPPI still plans with `ax_max` 3.0, so it plans moves the smoother will not deliver. Either put this back or lower MPPI's limits to match. |

### A reason exists but is unproven: test

| Parameter | Upstream | Ours | What is unsettled |
|---|---|---|---|
| Inflation radius / scaling | 0.7 / 3.0 | 0.5 / 4.0 | Upstream's band reaches 0.48 m past the ring. Ours was 0.03-0.08 m until 2026-12-02 and is 0.33 m now. In this house 0.5 leaves 11-22% of the floor free of cost. The critic weights assume a wide band. |
| Global costmap `obstacle_layer` | present | dropped | Dropped for Pi CPU. A phantom cell under the robot is handled by footprint clearing instead (F46; I17 closed). The CPU cost was not measured. |
| Planner plugin | NavFn | SmacPlanner2D | No reason recorded. Its `cost_travel_multiplier` (default 1.0) decides how far plans stay from walls. |
| Progress checker | 0.5 m / 10 s | 0.3 m / 30 s | The explorer gives up at 20 s, so Nav2's own check, and the recoveries it triggers, never fire. |
| `time_before_collision` | 1.2 | 0.6 | Reasoned from 0.4 m/s (0.24 m of warning); never measured. |
| Behaviour `max_rotational_vel` / `min_rotational_vel` | 1.0 / 0.4 | 1.4 / 0.3 | *"Robot spec"*; but turning is capped at 1.0 everywhere else. |

### Tally

Of the 40 changed values: about 17 keep, 9 put back, 8 test; the rest are
topic names with a leading slash and similar, with no effect.

## Oddities in the other files

- **`localization_real`:** `deadband_velocity` is [0.1, 0, 0.3].
  `notes.md` (*Bug 1*) says it must stay zero.
- **`real`:** leftover keys from another controller (`desired_linear_vel`,
  `max_angular_accel`) and a `goal_checker` block nothing reads.
- **`explore_sim`, `real`, `localization_real`:** local inflation scaling
  30, which ends the band within about 0.1 m whatever the radius.
- **`explore_sim`:** `FootprintApproach` disabled.
- **`explore_real_mini`:** loaded by no launch file.

## Full listing

Columns: upstream, then `explore_real`, `explore_real_mini`, `explore_sim`,
`real`, `localization_real`. `=` same as upstream; `·` absent. Nodes we do
not run are left out.

### `bt_navigator`

```
action_server_result_timeout                                   up=·              | 900.0        | 900.0        | 900.0        | 900.0        | 900.0
bt_search_directories                                          up=["$(find-pkg-share nav2... | ·            | ·            | ·            | ·            | ·
error_code_name_prefixes                                       up=["assisted_teleop", "ba... | ["assisted_teleop", "ba... | ·            | ["assisted_teleop", "ba... | ·            | ·
error_code_names                                               up=·              | ·            | ["compute_path_error_co... | ·            | ["compute_path_error_co... | ["compute_path_error_co...
filter_duration                                                up=0.3            | ·            | ·            | ·            | ·            | ·
navigate_through_poses.enable_groot_monitoring                 up=false          | ·            | ·            | ·            | ·            | ·
navigate_through_poses.groot_server_port                       up=1669           | ·            | ·            | ·            | ·            | ·
navigate_to_pose.enable_groot_monitoring                       up=false          | ·            | ·            | ·            | ·            | ·
navigate_to_pose.groot_server_port                             up=1667           | ·            | ·            | ·            | ·            | ·
odom_topic                                                     up=odom           | /odom        | /odom        | /odom        | /odom        | /odom
service_introspection_mode                                     up=disabled       | ·            | ·            | ·            | ·            | ·
```

### `controller_server`

```
FollowPath.CostCritic.near_goal_distance                       up=1.0            | 0.5          | =            | =            | =            | =
FollowPath.GoalCritic.threshold_to_consider                    up=1.4            | 0.5          | =            | 0.5          | 0.5          | =
FollowPath.PathAlignCritic.cost_weight                         up=14.0           | 10.0         | =            | =            | =            | =
FollowPath.PathAngleCritic.cost_weight                         up=2.0            | 2.2          | =            | =            | =            | =
FollowPath.PathAngleCritic.offset_from_furthest                up=4              | 20           | =            | =            | =            | =
FollowPath.PathFollowCritic.offset_from_furthest               up=5              | 6            | =            | =            | =            | =
FollowPath.PathFollowCritic.threshold_to_consider              up=1.4            | 0.5          | =            | 0.5          | 0.5          | =
FollowPath.az_max                                              up=3.5            | =            | =            | 3.2          | =            | =
FollowPath.batch_size                                          up=2000           | 1000         | 1000         | 1000         | =            | =
FollowPath.desired_linear_vel                                  up=·              | ·            | ·            | ·            | 0.3          | ·
FollowPath.max_angular_accel                                   up=·              | ·            | ·            | ·            | 3.2          | ·
FollowPath.publish_optimal_trajectory                          up=true           | ·            | ·            | ·            | ·            | ·
FollowPath.time_steps                                          up=56             | =            | 36           | =            | =            | =
FollowPath.transform_tolerance                                 up=0.1            | 0.3          | =            | =            | =            | =
FollowPath.visualize                                           up=true           | false        | =            | false        | =            | =
FollowPath.vx_max                                              up=0.5            | 0.4          | 0.25         | 0.45         | 0.6          | 0.6
FollowPath.vx_min                                              up=-0.35          | -0.6         | -0.25        | -0.45        | -0.6         | -0.6
FollowPath.wz_max                                              up=1.9            | 1.0          | =            | =            | 1.4          | 1.4
enable_stamped_cmd_vel                                         up=·              | false        | ·            | false        | ·            | ·
general_goal_checker.xy_goal_tolerance                         up=0.25           | 0.5          | =            | 0.5          | =            | =
general_goal_checker.yaw_goal_tolerance                        up=0.25           | 3.15         | =            | 3.15         | =            | =
goal_checker.xy_goal_tolerance                                 up=·              | ·            | ·            | ·            | 0.25         | ·
goal_checker.yaw_goal_tolerance                                up=·              | ·            | ·            | ·            | 0.25         | ·
progress_checker.movement_time_allowance                       up=10.0           | 30.0         | =            | 30.0         | =            | =
progress_checker.required_movement_radius                      up=0.5            | 0.3          | =            | 0.3          | =            | =
speed_limit_topic                                              up=speed_limit    | ·            | ·            | ·            | ·            | ·
```

### `local_costmap`

```
local_costmap.filters                                          up=["keepout_filter"] | ·            | ·            | ·            | ·            | ·
local_costmap.height                                           up=3              | 5            | =            | 5            | 5            | =
local_costmap.inflation_layer.cost_scaling_factor              up=3.0            | 4.0          | =            | 30.0         | 30.0         | 30.0
local_costmap.inflation_layer.inflation_radius                 up=0.7            | 0.5          | 0.4          | =            | 0.17         | 0.17
local_costmap.keepout_filter.enabled                           up=KEEPOUT_ZONE_ENABLED | ·            | ·            | ·            | ·            | ·
local_costmap.keepout_filter.filter_info_topic                 up=keepout_costmap_filter_... | ·            | ·            | ·            | ·            | ·
local_costmap.keepout_filter.lethal_override_cost              up=200            | ·            | ·            | ·            | ·            | ·
local_costmap.keepout_filter.override_lethal_cost              up=true           | ·            | ·            | ·            | ·            | ·
local_costmap.keepout_filter.plugin                            up=nav2_costmap_2d::Keepou... | ·            | ·            | ·            | ·            | ·
local_costmap.robot_radius                                     up=0.22           | 0.17         | 0.17         | 0.17         | 0.15         | 0.15
local_costmap.service_introspection_mode                       up=disabled       | ·            | ·            | ·            | ·            | ·
local_costmap.voxel_layer.scan.topic                           up=scan           | /scan        | /scan        | /scan        | /scan        | /scan
local_costmap.width                                            up=3              | 5            | =            | 5            | 5            | =
```

### `global_costmap`

```
global_costmap.filters                                         up=["keepout_filter", "spe... | ·            | ·            | ·            | ·            | ·
global_costmap.inflation_layer.cost_scaling_factor             up=3.0            | 4.0          | 2.5          | =            | 15.0         | 15.0
global_costmap.inflation_layer.inflation_radius                up=0.7            | 0.5          | =            | =            | 0.3          | 0.3
global_costmap.keepout_filter.enabled                          up=KEEPOUT_ZONE_ENABLED | ·            | ·            | ·            | ·            | ·
global_costmap.keepout_filter.filter_info_topic                up=keepout_costmap_filter_... | ·            | ·            | ·            | ·            | ·
global_costmap.keepout_filter.lethal_override_cost             up=200            | ·            | ·            | ·            | ·            | ·
global_costmap.keepout_filter.override_lethal_cost             up=true           | ·            | ·            | ·            | ·            | ·
global_costmap.keepout_filter.plugin                           up=nav2_costmap_2d::Keepou... | ·            | ·            | ·            | ·            | ·
global_costmap.lethal_cost_threshold                           up=·              | 65           | ·            | 65           | 65           | 65
global_costmap.obstacle_layer.enabled                          up=true           | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.observation_sources              up=scan           | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.plugin                           up=nav2_costmap_2d::Obstac... | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.scan.clearing                    up=true           | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.scan.data_type                   up=LaserScan      | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.scan.marking                     up=true           | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.scan.max_obstacle_height         up=2.0            | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.scan.obstacle_max_range          up=2.5            | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.scan.obstacle_min_range          up=0.0            | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.scan.raytrace_max_range          up=3.0            | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.scan.raytrace_min_range          up=0.0            | ·            | =            | =            | =            | =
global_costmap.obstacle_layer.scan.topic                       up=scan           | ·            | /scan        | /scan        | /scan        | /scan
global_costmap.plugins                                         up=["static_layer", "obsta... | ["static_layer", "infla... | =            | ["static_layer", "infla... | ["static_layer", "infla... | =
global_costmap.robot_radius                                    up=0.22           | 0.17         | 0.17         | 0.17         | 0.15         | 0.15
global_costmap.service_introspection_mode                      up=disabled       | ·            | ·            | ·            | ·            | ·
global_costmap.speed_filter.enabled                            up=SPEED_ZONE_ENABLED | ·            | ·            | ·            | ·            | ·
global_costmap.speed_filter.filter_info_topic                  up=speed_costmap_filter_info | ·            | ·            | ·            | ·            | ·
global_costmap.speed_filter.plugin                             up=nav2_costmap_2d::SpeedF... | ·            | ·            | ·            | ·            | ·
global_costmap.speed_filter.speed_limit_topic                  up=speed_limit    | ·            | ·            | ·            | ·            | ·
global_costmap.static_layer.enabled                            up=·              | true         | ·            | true         | true         | ·
global_costmap.static_layer.footprint_clearing_enabled         up=·              | true         | true         | true         | ·            | ·
global_costmap.static_layer.map_topic                          up=·              | /map         | ·            | /map         | /map         | ·
global_costmap.static_layer.restore_cleared_footprint          up=·              | true         | true         | true         | ·            | ·
global_costmap.static_layer.subscribe_to_updates               up=·              | true         | ·            | true         | true         | ·
global_costmap.trinary_costmap                                 up=·              | true         | ·            | true         | true         | true
global_costmap.unknown_cost_value                              up=·              | -1           | ·            | -1           | -1           | -1
```

### `planner_server`

```
GridBased.max_iterations                                       up=·              | 1000000      | ·            | 1000000      | 1000000      | ·
GridBased.max_planning_time                                    up=·              | 2.0          | ·            | 2.0          | 2.0          | ·
GridBased.plugin                                               up=nav2_navfn_planner::Nav... | nav2_smac_planner::Smac... | =            | =            | nav2_smac_planner::Smac... | =
GridBased.tolerance                                            up=0.5            | 0.1          | =            | =            | =            | =
service_introspection_mode                                     up=disabled       | ·            | ·            | ·            | ·            | ·
```

### `smoother_server`

```
route_smoother.do_refinement                                   up=true           | ·            | ·            | ·            | ·            | ·
route_smoother.enforce_path_inversion                          up=false          | ·            | ·            | ·            | ·            | ·
route_smoother.max_its                                         up=1000           | ·            | ·            | ·            | ·            | ·
route_smoother.plugin                                          up=nav2_smoother::SimpleSm... | ·            | ·            | ·            | ·            | ·
route_smoother.refinement_num                                  up=5              | ·            | ·            | ·            | ·            | ·
route_smoother.tolerance                                       up=1e-10          | ·            | ·            | ·            | ·            | ·
simple_smoother.enforce_path_inversion                         up=true           | ·            | ·            | ·            | ·            | ·
simple_smoother.refinement_num                                 up=2              | ·            | ·            | ·            | ·            | ·
smoother_plugins                                               up=["simple_smoother", "ro... | ["simple_smoother"] | ["simple_smoother"] | ["simple_smoother"] | ["simple_smoother"] | ["simple_smoother"]
```

### `behavior_server`

```
backup.acceleration_limit                                      up=2.5            | ·            | ·            | ·            | ·            | ·
backup.deceleration_limit                                      up=-2.5           | ·            | ·            | ·            | ·            | ·
backup.minimum_speed                                           up=0.1            | ·            | ·            | ·            | ·            | ·
drive_on_heading.acceleration_limit                            up=2.5            | ·            | ·            | ·            | ·            | ·
drive_on_heading.deceleration_limit                            up=-2.5           | ·            | ·            | ·            | ·            | ·
drive_on_heading.minimum_speed                                 up=0.1            | ·            | ·            | ·            | ·            | ·
enable_stamped_cmd_vel                                         up=·              | false        | ·            | false        | ·            | ·
max_rotational_vel                                             up=1.0            | 1.4          | =            | 0.5          | 1.4          | 1.4
min_rotational_vel                                             up=0.4            | 0.3          | =            | =            | 0.3          | 0.3
```

### `velocity_smoother`

```
deadband_velocity                                              up=[0.0, 0.0, 0.0] | =            | =            | =            | =            | [0.1, 0.0, 0.3]
enable_stamped_cmd_vel                                         up=·              | false        | ·            | false        | ·            | ·
max_accel                                                      up=[2.5, 0.0, 3.2] | [0.8, 0.0, 2.0] | =            | [1.5, 0.0, 3.2] | [1.5, 0.0, 3.2] | =
max_decel                                                      up=[-2.5, 0.0, -3.2] | [-0.8, 0.0, -2.0] | =            | [-1.5, 0.0, -3.2] | [-1.5, 0.0, -3.2] | =
max_velocity                                                   up=[0.5, 0.0, 2.0] | [0.4, 0.0, 1.0] | [0.25, 0.0, 2.0] | [0.6, 0.0, 1.9] | [0.6, 0.0, 1.4] | [0.6, 0.0, 1.4]
min_velocity                                                   up=[-0.5, 0.0, -2.0] | [-0.6, 0.0, -1.0] | [-0.25, 0.0, -2.0] | [-0.6, 0.0, -1.9] | [-0.6, 0.0, -1.4] | [-0.6, 0.0, -1.4]
stamp_smoothed_velocity_with_smoothing_time                    up=·              | false        | false        | false        | false        | false
```

### `collision_monitor`

```
FootprintApproach.enabled                                      up=true           | =            | =            | false        | =            | =
FootprintApproach.footprint_topic                              up=local_costmap/published... | /local_costmap/publishe... | /local_costmap/publishe... | /local_costmap/publishe... | /local_costmap/publishe... | /local_costmap/publishe...
FootprintApproach.time_before_collision                        up=1.2            | 0.6          | 1.0          | =            | =            | =
enable_stamped_cmd_vel                                         up=·              | false        | ·            | false        | ·            | ·
```

### `waypoint_follower`

```
action_server_result_timeout                                   up=·              | 900.0        | 900.0        | 900.0        | 900.0        | 900.0
service_introspection_mode                                     up=disabled       | ·            | ·            | ·            | ·            | ·
```

### `docking_server`

```
dock_backwards                                                 up=·              | false        | false        | false        | false        | false
enable_stamped_cmd_vel                                         up=·              | false        | ·            | false        | ·            | ·
service_introspection_mode                                     up=disabled       | ·            | ·            | ·            | ·            | ·
simple_charging_dock.dock_direction                            up=forward        | ·            | ·            | ·            | ·            | ·
```
