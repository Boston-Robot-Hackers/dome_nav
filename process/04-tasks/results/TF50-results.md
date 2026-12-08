# TF50 results

## TF50.0 — Find how the node can learn a scan was added (2026-12-08)

**Partly done.** The goal-distance count is complete. The slam_toolbox
question is only partly answered: its source is not on this machine.

### What is on this machine

- **slam_toolbox 2.9.0** (`ros-kilted-slam-toolbox` 2.9.0-2noble.20261129).
  The package ships headers, `.srv` files and compiled libraries. **No
  `.cpp` source:** a search of the whole disk for `slam_toolbox_common.cpp`
  found nothing. Nothing was fetched from the network.

- **What the headers show** (`/opt/ros/kilted/include/slam_toolbox/`):
  - `slam_toolbox_common.hpp:157-158` declares `pose_pub_`, a
    `PoseWithCovarianceStamped` publisher, and `:136` declares
    `publishPose(pose, cov, t)`.
  - `slam_toolbox_common.hpp:117-120` declares the two `addScan` overloads.
  - `loop_closure_assistant.hpp:57` declares `publishGraph()`, and `:79` its
    `MarkerArray` publisher.

- **Topic and service names** in `libtoolbox_common.so` (from `strings`):
  `pose`, `/map`, `slam_toolbox/graph_visualization`,
  `slam_toolbox/scan_visualization`, `slam_toolbox/serialize_map` and the
  other `slam_toolbox/*` services.

- **Not verified: when any of these publishes.** Whether `pose` is published
  once per *added* scan, per *processed* scan, or on a timer is decided in
  the `.cpp`, which is not here. The same is true of `graph_visualization`.
  None of the recorded bags (`base2`–`base4`) has a `pose` or
  `graph_visualization` topic, so the data can't settle it either.

### The three candidates, as far as they can be judged here

| Candidate | Delay | Cost on the Pi | Explorer on the VM | Verified? |
|---|---|---|---|---|
| slam's `pose` topic, if it fires once per added scan | one scan | one small message per scan | works (ordinary topic) | **No.** The trigger is in the `.cpp` |
| Diff `/map` before and after the move | up to `map_update_interval`, 10 s on the robot (`mapper_params_online_async.yaml:51`) | one grid compare per `/map` | works (the node already gets `/map`) | Yes, but it misses a scan that changes no cell (I33's own case) |
| `slam_manager` reports it | the same as whatever it reads | the same | works | Depends on the first row. Today `slam_manager` reads only `/map` and three services (`slam_manager_node.py:64-73`) |

- **Not a candidate:** calling `serialize_map` to count the pose graph's
  nodes. It writes files, and it is the save path.

- **The node already has a "wait for a newer `/map`" mechanism**
  (`waiting_for_fresh_map`, `explorer_manager_node.py`, used after a
  start-occupied abort). It counts `/map` messages, which is not the same as
  scans added (F50, *What is known*).

### How far did reached goals move the robot?

- **Measure:** the straight line from `goal_sent.robot_xy` to
  `goal_result.robot_xy`, for goals with status `reached`. This is at most
  the distance travelled, so it can only overcount short moves.
- **Data:** `thu11` and `fri01` from `~/.dome/telemetry/explore-*.jsonl`;
  `base2`–`base4` from the `/dome_nav/events` topic in `~/bags/base*`
  (their explore telemetry files are on the VM).
- **Scripts:** `moves.py` and `bag_moves.py` in the session scratchpad, not
  in the repo.

| Run | Reached | Under 0.3 m | Short moves (m), with the goal's `dist_m` | Run ended |
|---|---|---|---|---|
| `thu11` | 11 | 1 | 0.09 (goal 14, 0.61) | `EXPLORED_DONE` 14 s later |
| `fri01` | 11 | 0 | none; shortest 1.07 | `EXPLORED_DONE` |
| `base2` | 19 | 3 | 0.20 (0.80), 0.00 (0.34), 0.13 (0.66) | `EXPLORED_DONE` |
| `base3` | 14 | 2 | 0.22 (0.71), 0.12 (0.64) | `EXPLORED_DONE` |
| `base4` | 6 | 1 | 0.23 (0.68) | `EXPLORED_DONE` |
| **All** | **61** | **7** | | |

- **`thu11` is F50's case.** Goal 14 was 0.61 m away. It counted as reached
  after 0.09 m, and was followed by 14 `no_frontier` ticks and the end of
  the run. That was before the slam change of 2026-12-04.
- **In `base2`–`base4`, after the slam change, a new goal followed every
  short move.** No run ended on one.
- **`base2`'s 0.34 m goal is below `min_goal_dist_m` (0.6).** `base2` ran
  with looks on, so it is probably a look goal. Unverified.

### Would tuning alone remove the case?

- **Every short move is a goal 0.6 to 0.8 m away, reached inside the 0.5 m
  `xy_goal_tolerance`.** A goal at distance `d` is reached after at least
  `d − 0.5` m in a straight line.
- **To guarantee a 0.3 m move:** `min_goal_dist_m − xy_goal_tolerance ≥
  0.3`. For example, `xy_goal_tolerance` 0.3 with the present
  `min_goal_dist_m`, or `min_goal_dist_m` 0.8 with the present tolerance.
- **A 0.3 m move adds a scan only if slam adds one every 0.27 m of travel.**
  That figure is I33's reading of slam_toolbox's source, not checked here.
- **It does not cover a goal reached by a path that ends near its start.**
  None of the 61 goals did that.
- **Its costs are a separate decision** (`current.md`, *Decisions pending*:
  `min_goal_dist_m` up or `xy_goal_tolerance` down).

### What is needed to finish TF50.0

- **Which slam_toolbox output marks an added scan.** Either read the Kilted
  `.cpp` (`slam_toolbox_common.cpp`, `publishPose` and `addScan` callers),
  which means fetching the source, or watch it live: `ros2 topic hz /pose`
  with the robot standing still, then moving. If `/pose` stops while the
  robot stands still and the scans keep coming, it marks added scans. Either
  way, the user has to allow it.
