# F57 — Pick the next frontier by a cost in metres

**Priority**: Medium

**Date Created:** 2026-12-18

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: The explorer picks its next goal by a cost measured in
metres, in place of today's score of columns rescaled to 0 to 1. This is
stage B2 of `process/02-doc/design-pass1-scorer.md` (sections 3 and 4).

## Why

Today each frontier cell is scored on distance and clearance, and each
column is rescaled across every cell on the map (`minmax_normalize` in
`dome_nav/frontier_explorer.py`).

- **The distance term weakens as the map grows.** Over a whole house a 2 m
  difference becomes a small fraction.
- **Clearance then outweighs distance.** Its column always spans 0 to 1,
  so an open frontier across the house beats a near one beside a wall.
- **The size of the opening plays no part.**

The result is a *jump*: a drive of 4 to 7 m when a frontier was 1 to 2.5 m
away. The replay of 2026-12-08 found one in each of `thu11` and `fri01`,
both caused by clearance (`TF41-results.md`, fifth result).

## What changes

- **The cost, as settled by the replay (user, 2026-12-18).**
  `J = L + 2 * max(0, 1.5 - L) - 0.3 * min(opening, 10)`, lowest wins.
  - `L`: path length to the frontier cell in metres (F30's path distance,
    already on; straight-line distance when it is off or has no field).
  - **A soft minimum reach:** a frontier nearer than 1.5 m costs 2 m for
    every metre it falls short. It is not refused.
  - **An opening bonus:** 0.3 m per metre of the frontier's length, capped
    at 10 m.
  - **No clearance term.** The clearance floor filter stays.
  - The four numbers are parameters (`metre_min_reach_m`, `metre_w_reach`,
    `metre_w_opening`, `metre_opening_cap_m`).
  - **The design note's cost was not built.** In replay it was "nearest
    frontier by path" and made 70 of 198 picks hops of under 1 m
    (`TF57-results.md`).
- **It is chosen by a parameter,** `use_metre_cost`, **off by default.**
  The filters (size, range, blacklist, clearance floor, minimum goal
  distance) are the same either way; only the pick among the survivors
  changes.
- **With it on,** `preferred_goal_distance`, `w_distance`, `w_clearance`
  (as a weight) and the novelty scorer play no part in the pick.
- **The decision record** carries the cost and its three terms for each top
  candidate, so a run can be read afterwards.
- **It is turned on for the robot** (`EXPLORER_PARAMS`) **only when the
  gate below passes.**

## The gate

From the design note, restated 2026-12-07:

- **In replay,** the metre cost removes most jumps on the kept decision
  files.
- **On the robot,** two runs with it on against two with it off, in the
  same rooms: no more jumps, total time and distance no worse, the same
  rooms found, and the run still ends on its own.

If the gate fails, the parameter stays off and the feature closes with that
result recorded.

## Known cautions

- **Three long goals** (3.9 to 6.2 m) in the replay got shorter with
  clearance off but not under the metre cost. TF57.1 looks at why.
- **The clearance term is nearly dead as written:** the clearance floor is
  0.37 m and `c_ref` is 0.4 m, so it is worth at most 0.03 m. Drop it or
  raise `c_ref`; TF57.1 decides.
- **The replay's metre cost uses straight-line distance today,** not path
  length. TF57.0 corrects that first, or the replay tests something other
  than what is built.
- **It saves travel, not rooms.** It does not change which frontiers exist
  or when a run ends.

## Out of scope

- The pocket filter (B3), ranked candidates (C1) and parking (D1).
- Any change to the filters or to the ending.
- Removing the old scorer. That is a later cleanup, if the gate passes.

## How to Demo

**Setup**: the decision files of recent runs in `~/.dome/telemetry/`. For
the robot part: the explore stack, started as in `current.md`.

**Steps**:
1. `python3 tools/explore_replay.py ~/.dome/telemetry/<run>.decisions.jsonl`
   on two kept runs.
2. On the robot, two explore runs with `use_metre_cost` off and two with it
   on, each with `tools/explore_report.py` run on its telemetry.

**Expected output**: step 1 shows fewer jumps under `metre_cost` than
`live`. Step 2 shows the gate's four conditions met, from the reports.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
