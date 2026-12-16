---
version: "1.2"
generated: "2026-12-15"
covers:
  - dome_nav/explore_report.py
  - tools/explore_report.py
---

# explore_report.py — one row per goal from a session's telemetry

An exploration session leaves a telemetry file of events: `session_start`,
`goal_sent`, `goal_result`, `session_end`. Reading it raw answers "what
happened at 14:02:07"; it does not answer "how did this run go?".

`explore_report.py` folds the events into **one row per goal** and a
short summary. It reads files only, with no ROS imports, so it runs anywhere;
`tools/explore_report.py` is its command-line wrapper.

## Pairing sent with result

Each goal produces two events. They are joined on `goal_num`:

```python
def goal_rows(rows: list[dict]) -> list[GoalRow]:
    results = {r["goal_num"]: r for r in rows if r["event"] == "goal_result"}
    goals = []
    for sent in (r for r in rows if r["event"] == "goal_sent"):
        result = results.get(sent["goal_num"], {})
        goals.append(GoalRow(..., status=result.get("status", "none"), ...))
    return goals
```

This is a small *hash join*: index one side by key, then walk the other. A
goal with no result, because the session was cut short, keeps status
`"none"` and is still listed.

## Path length

A goal picked by path length carries `path_m` on its `goal_sent` row. The
report copies it into `GoalRow.path_m` (`None` for a goal without one) and prints
it as a `path_m` column beside `dist_m`, so the straight-line and drivable
distances to a goal can be read side by side.

## Speed

```python
if has_positions and goal.elapsed_s:
    moved_m = math.dist(goal.start_robot_xy, goal.end_robot_xy)
    goal.speed_mps = moved_m / goal.elapsed_s
```

Speed is **straight-line displacement over elapsed time**, so it understates
the true speed on a curved path. It is still the number that matters for
"did the robot actually get anywhere?": a goal with 20 s elapsed and near-zero
speed is one where the robot sat still.

## Two flags for wasted travel

- **revisit:** the goal is within `REVISIT_M` (1 m) of a goal two or more back.
  The previous goal is excluded, because retrying next door after a failure is
  normal.
- **jump:** the goal is more than `JUMP_M` (4 m) from the previous goal while
  a candidate within `NEAR_M` (2 m) of the robot was available.

```python
goal.is_revisit = any(
    math.dist(goal.goal_xy, earlier.goal_xy) < REVISIT_M
    for earlier in goals[: max(0, i - 1)]
)
```

The jump flag needs to know what *else* was on offer, which telemetry does not
record. That comes from the decision record's `nearest_candidate_m`
(`X13-decision_record.md`). With no record for a goal, `is_jump` stays `None`
and prints as `-`: **unknown, not "no"**.

## The summary

`summarize` adds session duration, the outcome, a count of goals per status,
and the totals of both flags. `format_report` prints the table and the summary
as plain text.

## Observations

1. **Revisit detection compares every goal with every earlier one,** which is
   quadratic. At tens of goals per session that is nothing; a grid index would
   be needed only for much longer runs.
2. **The thresholds are fixed constants.** A 1 m revisit radius suits a house;
   command-line options would let a larger space be judged fairly.
3. **Speed ignores path length.** Summing odometry between the two events
   would give true speed, at the cost of reading a bag or logging more.
4. **One session per file is assumed.** `summarize` takes the first
   `session_start` and `session_end` it finds.
