# I20 Exploration ends `NO_TARGETS_BLOCKED` while reporting zero frontiers

**Priority**: Medium (set 2026-12-01).

**Date Created:** 2026-12-01

## Symptom

Sim run `f39sim` on the VM (2026-11-30, world `multi_room`): 8 goals, then the
session ended `NO_TARGETS_BLOCKED` at 101.57 m². The last `ExploreArea`
feedback had `frontiers_remaining` 0.

The spec gives the two endings opposite meanings (`spec.md`, *ExploreArea*):

- `EXPLORED_DONE`: no frontiers left.
- `NO_TARGETS_BLOCKED`: frontiers remain, none reachable.

So the result said frontiers remain and the feedback said none do. A caller
such as `dome_mission` cannot tell whether the area was finished.

The run is recorded in `process/04-tasks/done/TF39-*.md` (*Earlier run*).

## What was checked

Code reading only. The run's telemetry is on the VM, not on the robot, and was
not read.

- **The done test** is in `FrontierAlgorithm.next_goal`
  (`frontier_algorithm.py`): `EXPLORED_DONE` only when
  `find_frontier_clusters` returns *no clusters at all*, of any size. Any
  cluster, however small, makes the decision `blocked`.
- **The count** is `frontier_count` → `usable_clusters`, which keeps only
  clusters of at least `min_frontier_size` cells.
- **So the two disagree by construction:** when every remaining cluster is
  smaller than `min_frontier_size`, the decision is `blocked` and the count
  is 0.
- **The node** then waits `NO_TARGET_PATIENCE` ticks, clears the blacklist
  once, waits again, and ends `NO_TARGETS_BLOCKED`
  (`explorer_manager_node.py`, `handle_no_target`).

## Theory (unverified)

At the end of `f39sim` only frontier specks were left: clusters below
`min_frontier_size`. The algorithm treats specks as "frontiers remain", the
count does not, and the session ends blocked when it was in effect done.

**To confirm:** the run's exhaustion dump prints the filter-stage counts
(`too_small`, `large_clusters`). The theory holds if `large_clusters` was 0
and `too_small` was not.

**A second path, not ruled out:** the wedged ending (three stuck goals from
one pose) also sets `NO_TARGETS_BLOCKED`. With usable frontiers left the count
would not be 0 there, so it fits the symptom less well.

## Possible fixes (none chosen)

- **Done when no usable cluster is left:** `next_goal` returns `done` when
  every cluster is below `min_frontier_size`. This changes when a session
  ends, so it needs a spec line and a test.
- **Leave the ending, fix the count:** make `frontiers_remaining` count what
  the done test counts. The result and feedback would agree, but a finished
  area would still end as blocked.

## Related

- Spec open decision 5 (save the map on `EXPLORED_DONE`) depends on this
  ending being right.

## Robot run `f41full3-3` (2026-12-02)

The same ending on the robot, with the counts in telemetry: 86 clusters, 14
at or above `min_frontier_size`, blacklist empty. **So "only small clusters
were left" does not hold for this run.** A replay of the last recorded map
finds 8 large clusters with cells that pass every frontier filter. The likely
cause is the node dropping candidates whose inset goal is lethal in the
global costmap; those drops are not in telemetry. Detail:
`process/04-tasks/results/TF41-results.md`, *Fourth result*.


## Resolution (closed 2026-12-04)

**Fixed by TF46.14** (commit `45dba1f`, 2026-12-03). When the patience
window runs out, the session ends `EXPLORED_DONE` if every frontier left
is one the explorer will never send, and `NO_TARGETS_BLOCKED` otherwise.

The three mechanisms found under this issue:

- **Only small clusters left** (the `f39sim` theory): too-small clusters
  now count as settled, so the session ends done. Covered by a unit
  test; not seen in a live run since the change.
- **The clearance floor refuses every large cluster** (`thu08`): ends
  done. Seen live in run `thu11`, which ended `EXPLORED_DONE` with 6
  clusters left, all refused by the floor or under the robot.
- **The costmap refuses the goals** (`f41full3-3`, likely): still ends
  `NO_TARGETS_BLOCKED`, which is the right name for it. Since F45 the
  `rejected` list and the snapshots say which goals and why.

**With path distance on (F30):** a cell no path reaches is a settled
refusal too (TF46.15, agreed by the owner 2026-12-04), so such a run can
also end `EXPLORED_DONE`. Not yet seen live.

Detail: `process/04-tasks/done/TF46-finish-a-run.md`, *TF46.14*;
`process/04-tasks/results/TF46-results.md`, *Replay of the `thu08` end*
and *Run `thu11`*.
