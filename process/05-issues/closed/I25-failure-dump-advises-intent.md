# I25 The failure dump tells the operator to resume through `/intent`

**Priority**: Low

**Date Created:** 2026-12-02

## Symptom

The diagnostics printed when a goal fails end with *"To resume: ros2 topic
pub --once /intent std_msgs/msg/String …"* (`dome_nav/costmap_diagnostics.py`,
line 140). Since F35, `/intent` belongs to `dome_mission` and `dome_nav`
exposes exploration as the `ExploreArea` action, so the advice is wrong.

## What was checked

Code reading only.

## Latest theory

Replace the line with the `ExploreArea` goal command from `notes.md`,
*Exploration control*, or drop it. A chore-sized fix.

## Resolution (2026-12-08)

- **Fixed.** The dump now ends with the `ExploreArea` command from `notes.md`
  (`EXPLORE_RESTART_COMMAND` in `costmap_diagnostics.py`), and says that
  exploration goes on with the next goal, which is what the node does.

- **Fixed with it:** the dead `paused_on_failure` flag in
  `explorer_manager_node.py`. It was only ever set to `False`, so the check
  in `advance_session` never returned. Nothing in `~/ros2_ws/src` publishes
  `exploration_resume` except the hand script `expresume.bash`, which posts
  to `/intent`, a topic dome_nav no longer reads.

- **Test:** `test_failure_diagnostics_points_at_explore_area_not_intent`.
