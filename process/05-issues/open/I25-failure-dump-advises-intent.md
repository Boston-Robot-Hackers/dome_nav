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
