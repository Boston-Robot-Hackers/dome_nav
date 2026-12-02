# TF14 — Preferred Goal Distance for F14

**Date Created:** 2026-07-13

## Status

| Step | Title | Status |
|---|---|---|
| T01 | Add preferred_goal_distance to ExploreParams; deprecate prefer_farthest | done |
| T02 | Replace prefer_farthest in pick_best_frontier with preferred_dist | done |
| T03 | Wire preferred_dist through frontier_algorithm.py | done |
| T04 | Add preferred_goal_distance ROS param; deprecate prefer_farthest in node | done |
| T05 | Update launch files | done |
| T06 | Tests | done |
| T07 | Update feature file and current.md | done |

## T01 — Add preferred_goal_distance to ExploreParams; deprecate prefer_farthest

## T02 — Replace prefer_farthest in pick_best_frontier with preferred_dist
**Description**: Selection criterion is now `min |d - preferred_dist|`. preferred_dist=0.0 → nearest-first. preferred_dist=large → farthest-first.

## T03 — Wire preferred_dist through frontier_algorithm.py

## T04 — Add preferred_goal_distance ROS param; deprecate prefer_farthest in node
**Description**: prefer_farthest kept as deprecated alias. If True, maps to preferred_goal_distance = max_frontier_dist (or 1000.0 if unlimited) and logs a warning.

## T05 — Update launch files
**Description**: sim default 2.0 m, real default 1.0 m. prefer_farthest arg removed.

## T06 — Tests

## T07 — Update feature file and current.md