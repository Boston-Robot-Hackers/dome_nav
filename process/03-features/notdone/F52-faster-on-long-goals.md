# Feature description for feature F52

Feature file name must be `FNN-<slug>.md` where `NN` matches the feature number.

# F52 — Drive faster on long goals

**Priority**: Medium

**Date Created:** 2026-12-10

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: While exploring, drive faster toward a far goal and stay
gentle on a near one. The explorer sets Nav2's speed limit for each goal
from its distance, so long runs down a hallway go quicker and short moves
near walls and furniture stay slow.

### Why

The user asked for it (2026-12-10), after watching the `house` sim. The
robot crosses the whole map at the speed chosen for tight spaces: on the
`house` run seven of 28 goals were 8 to 14 m away (#13, #18, #21, #25–#28).

### Where the speed is set today

Lowest cap wins. Exploration itself sets no speed.

| Layer | Sim | Robot |
|---|---|---|
| MPPI `vx_max` / `wz_max` | 0.45 / 1.9 (`nav2_params_explore_sim.yaml:113`) | 0.4 / 1.0 (`nav2_params_explore_real.yaml:79`) |
| Velocity smoother `max_velocity` | 0.6 / 1.9 (`:413`) | 0.4 / 1.0 (`:349`), lowered from 0.6 / 1.4 "for gentler exploration" |
| Gazebo DiffDrive | **0.3 / 1.5** (dome2 `config/dome3_sim.urdf:235`) | — |

### How

- **Nav2's controller listens on `speed_limit`** (`nav2_msgs/SpeedLimit`,
  absolute or percent). The explorer publishes one with each goal, from a
  rule mapping goal distance to speed. Path length if `use_path_distance`,
  else straight-line.
- **The caps are raised to the fast speed**, so the limit has room to
  lower; short goals get the current gentle speed.
- **The collision monitor** (`approach`, `time_before_collision: 0.6`)
  scales its look-ahead with speed. Check it still stops in time at the
  higher speed.
- **The speed rule is tuning:** explorer parameters (e.g. near and far
  distances, slow and fast speeds), so sim and robot can differ and runs
  can compare.

### Decisions to settle first (TF52.0)

- **The fast speed on the robot.** 0.6 m/s was its old cap; what is safe
  with the collision monitor and the Pi's CPU?
- **The rule's shape:** two speeds with one threshold, or a ramp between a
  near and a far distance.
- **Whether a goal's speed stays fixed** for the whole drive, or drops as
  the robot nears it. Fixed is simpler; Nav2's controller already slows
  near the goal.

### Out of scope

- Speeds outside exploration (go-to, page driving, the pad).
- Changing the explorer's choice of goals.

## How to Demo

**Setup**: the VM with dome2's sim (`vm_sim.launch.py --world_name house`),
then the robot.

**Steps**:
1. Explore the `house` with the rule off, then on; compare total time and
   goals reached (explore telemetry).
2. During a long goal, `ros2 topic echo /speed_limit` shows the fast limit
   and `/odom` the higher speed; on a short goal, the slow one.
3. On the robot, one exploration run: same checks, and no collision-monitor
   stop missed.

**Expected output**: shorter exploration with the same goals reached, fast
only on long goals, and no new collisions.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
