# I22 A goal is declared stuck 0.06 m from its target

**Priority**: Low

**Date Created:** 2026-12-02

## Symptom

`f41demo1` (2026-11-30), goal 5: the result was `stuck` with the robot 0.06 m
from the goal. That is well inside `xy_goal_tolerance` (0.5 m), so the goal
should have counted as reached.

## What was checked

Only noted in passing (`process/04-tasks/results/TF41-results.md`, first
result). Not investigated; one occurrence.

## Latest theory

None. Candidates to check: Nav2 had not yet reported success when the
explorer's no-progress timer fired; or the yaw tolerance was not met.
