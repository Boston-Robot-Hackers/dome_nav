# Feature description for feature F36

Feature file name must be `FNN-<slug>.md` where `NN` matches the feature number.

# F36 — Launch units: dome_nav's nodes as separately placeable sub-launches

**Priority**: High

**Date Created:** 2026-11-23

**Done:** no

**Tasks File Created:** yes

**Tests Written:** yes

**Test Passing:** yes (261 passed; TF36.5 robot/VM run pending, TF36.3 blocked on I13)

**Description**: Group dome_nav's nodes into **units** that dome2 can select
one at a time, on the robot or on the remote computer. This is what the spec's
node-placement rule needs (`process/02-doc/spec.md` → *Node placement*,
*Launch files*).

(Numbered F36, not F35: F35 is the dome_mission extraction, and the number is
cited throughout this repo's docs.)

### Units

| Unit | Starts | Placement |
|------|--------|-----------|
| `slam` | `slam_toolbox` (upstream include) + `slam_manager_node` | Either |
| `nav2` | upstream `navigation_launch.py`, whole | Robot only, for now |
| `explorer` | `explorer_manager_node` | Either |
| `localization` | `map_server` + `amcl` | Either — **blocked on I13** |

`nav2` is robot-only because upstream `navigation_launch.py` includes the
robot-only safety stop. Splitting Nav2 is deferred.

### Files

- **`robot.launch.py`** takes `--unit` with the robot-capable units. It
  replaces `--mode`: the old modes become dome2 option sets (dome2 F10).
- **New `remote.launch.py`** takes `--unit` with the remote-capable units.
- **One shared implementation** for each unit, used by both files, so they
  can't drift.
- Forwarded arguments keep the stack names and types: `--map_name` (str),
  `--sim_time` (bool).

### Mode → option set

| Mode | dome2 options |
|------|---------------|
| `slam` | `sl` |
| `explore` | `sl nav2 explorer` |
| `nav` | `localization nav2` (after I13) |

### Constraints

- Follows `dome2/stack/launch_conventions.md`: better_launch only, literal
  defaults, plain types, documented arguments, entry function named after the
  file, lifecycle nodes reach `active`.
- **Only demonstrated configurations stay.** `robot_explore.launch.py` is
  deleted only once `explore` through units has been shown to work.
- Code behavior of the nodes does not change.

### Open

- **The `nav2` config differs by mode** — `explore` uses
  `nav2_params_explore_real.yaml`, `nav` uses `nav2_params_real.yaml`. Either
  `nav2` takes a config argument, or there are two units. Until I13, only the
  explore config is used.

### Depends on

- dome2 F10 (per-entry launch arguments) to select units separately.
- I13 for `localization` and the `nav` config.

## How to Demo

**Setup**: robot and VM built from dome2 (F10) and dome_nav (this feature).
Robot placed in free space.

**Steps**:
1. Robot: `bl dome2 robot.launch.py --options "d sl nav2" --map_name f36demo`
2. VM: `bl dome2 remote.launch.py --options "explorer" --map_name f36demo`
3. Start a session: `ros2 action send_goal --feedback /explore_area
   dome_nav_msgs/action/ExploreArea "{map_name: ''}"`
4. `ros2 node list` from both machines.

**Expected output**: the robot explores with the explorer running on the VM;
each node runs once, on the intended machine.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
