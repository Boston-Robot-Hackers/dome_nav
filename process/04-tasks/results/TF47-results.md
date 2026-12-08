# TF47 results

## TF47.0 — Prototype look points on the f11b and f11d maps

### Method (2026-12-06)

A throwaway script, run on each map's `no_target_last` snapshot with the run's
own tuning from its last decision record. It reuses the explorer's own code:
`find_frontier_clusters`, `cell_contexts` and its filters,
`clearance_field`, `path_distance_field`, `bresenham_cells`.

**Which edges.** Every frontier edge of at least 3 cells that has no
acceptable normal goal:

- *too small*: under `min_frontier_size` (10);
- *near wall*: some cells have a path, but every goal is under the 0.37 m
  clearance floor;
- *no path*: no cell has a path.

**Rules for a look point** (first draft, to be agreed with the user):

- a free cell with a path from the robot;
- at least 0.37 m from any wall (the clearance floor);
- a straight line through known free cells to at least half the edge's cells;
- at most 3 m from the edge;
- the nearest such cell to the edge wins.

### f11d (2026-12-06, second session)

Robot at the end: (2.40, −1.92). Edges of 10+ cells:

| # | Edge | Cells | Refused | Look from | Distance | Cells seen |
|---|---|---|---|---|---|---|
| 1 | (3.83, 10.11) | 32 | near wall | (3.24, 9.37) | 0.46 m | 18 of 32 |
| 2 | (4.40, 8.30) | 25 | no path | none | | |
| 3 | (0.16, 2.60) | 24 | no path | none | | |
| 4 | **(3.44, 0.42)** | 21 | near wall | **(3.09, 0.07)** | 0.35 m | 18 of 21 |
| 5 | (3.90, 3.19) | 16 | near wall | (4.19, 3.82) | 0.43 m | 16 of 16 |
| 6 | (2.02, 8.72) | 14 | no path | (2.74, 8.32) | 0.56 m | 9 of 14 |
| 7 | (1.87, −2.17) | 12 | no path | none | | |
| 8 | (0.50, 3.79) | 10 | no path | (0.84, 2.12) | 1.48 m | 5 of 10 |
| 9 | (3.57, −0.73) | 10 | no path | none | | |
| 10 | (−0.04, 3.83) | 10 | no path | (0.99, 3.02) | 1.17 m | 5 of 10 |

**#4 is the opening the user clicked in RViz** at (3.27, 0.74).

Plus 20 edges of 3 to 9 cells, 9 of them with a look point.

### f11b (2026-12-04, first session)

Robot at the end: (0.02, 1.29). Matches I32's hand-measured table:

| I32 name | Edge | Cells | Refused | Look from | I32's look from |
|---|---|---|---|---|---|
| User's spot | (−1.52, 2.76) | 9 | too small | (−1.26, 2.46) | (−1.26, 2.46) |
| A | (−4.36, 6.07) | 36 | no path | (−5.46, 5.06) | (−5.36, 5.06) |
| B | (−11.04, 5.37) | 27 | near wall | (−10.41, 4.61) | (−10.41, 4.61) |
| C | (−4.14, 3.99) | 24 | near wall | (−4.76, 4.31) | (−4.76, 4.31) |
| D | (−3.93, −0.74) | 21 | near wall | (−3.86, −1.09) | (−3.86, −1.09) |
| F | (−5.82, 0.23) | 19 | no path | (−4.66, 1.01) | (−4.66, 1.01) |
| I | (−5.28, 0.30) | 15 | no path | (−4.66, 1.01) | (−4.66, 1.01) |

47 edges of 3+ cells in all; 27 have a look point.

### How many trips

One look also counts for every other edge it sees at least half of:

| Smallest edge looked at | f11d edges → trips | f11b edges → trips |
|---|---|---|
| 3 cells | 15 → 10 | 27 → 17 |
| 5 cells | 10 → 9 | 21 → 15 |
| 10 cells | 6 → 6 | 9 → 7 |

**A floor of 10 cells would skip I32's own case** (the user's spot, 9
cells). The real count will be lower than the table: each look rescans, and
small edges near a looked-at one usually disappear.

### Pictures

Made by the script (not kept in the repo): white free, dark occupied, grey
unknown; orange an edge with a look point, red one without; blue the look
points; green the robot.

### Looking on the way (the user's question, 2026-12-06)

**Question:** instead of only a last pass, look at a refused edge while the
robot is near it?

**Method.** Replay each decision record (the map and robot position when
each goal was chosen). At each one, any edge of 5+ cells whose look point is
within a set path distance of the robot is "looked at on the way", once.
Then count the edges with a look point on the final map that were not looked
at: what the last pass still has to do. Edges are matched by centroid within
0.5 m.

| Run | On the way within | Looks on the way | At edges still there at the end | At edges that went away anyway | Last pass: edges left |
|---|---|---|---|---|---|
| f11d | 1 m | 9 | 2 | 7 | 10 → 8 |
| f11d | 2 m | 16 | 4 | 12 | 10 → 6 |
| f11b | 1 m | 16 | 8 | 8 | 21 → 11 |
| f11b | 2 m | 31 | 11 | 20 | 21 → 11 |

**Only looking at an edge seen in two decisions running made it worse:**
f11d 5 looks, none useful; f11b 5 looks, last pass 21 → 19.

**Reading:**

- **Most edges refused early go away by themselves** as exploration reaches
  them: f11d 7 of 9 at 1 m.
- **It pays on f11b, hardly on f11d.** f11b's last pass halves (21 → 11) for
  16 short stops; f11d's drops by 2 for 9.
- **The f11d opening the user clicked is not reached on the way** at either
  distance: it would still be the last pass's job.

**Limits:** decisions are only where goals were chosen, not every point on
the way; the map change a look would cause is not simulated; two runs.

### Agreed (2026-12-06)

- **Look points as drawn** in the pictures: accepted.
- **Edge minimum: 5 cells.**
- **The last pass is capped.** Proposed: 15 looks or 300 s, whichever first
  (`look_max_count`, `look_max_s`).
- **Looking on the way:** a parameter, `look_on_the_way_m`, off by default;
  TF47.8 compares 0 and 1 m on the robot.

## TF47.3 — The last pass in the explorer

Checked by driving `FrontierAlgorithm.next_goal` on the `thu08` end-of-run
record (`test/fixtures`, robot at (1.35, -4.66)), moving the robot to each goal
on an unchanged map. 2026-12-07.

**Last pass, defaults:** 7 looks, then one normal goal, then blocked and settled.

| # | Kind | Goal (m) | Path (m) | Edge cells seen |
|---|---|---|---|---|
| 1 | look | (1.29, -4.16) | 0.521 | 23 |
| 2 | look | (0.89, -3.66) | 0.666 | 4 |
| 3 | look | (0.74, -3.61) | 0.171 | 20 |
| 4 | look | (-0.36, -2.31) | 1.756 | 6 |
| 5 | look | (0.14, -0.26) | 2.257 | 12 |
| 6 | look | (2.24, -2.41) | 3.020 | 5 |
| 7 | look | (2.24, 0.34) | 2.916 | 4 |
| 8 | normal | (3.39, -2.93) | | |

- **`look_max_count` 2:** two looks, then blocked and settled.
- **`look_pass` off:** blocked and settled at once, as before F47.
- **`look_on_the_way_m`**, robot at (2.24, 0.34) where a normal goal exists:
  0 gives the normal goal; 1.0 gives a look first.

**Found, not fixed:**

- **A look can be at the robot's own position.** The on-the-way look above
  was 0.0 m away, and look 3 was 0.17 m from look 2. Such a goal succeeds at
  once and uses up one of `look_max_count` without a new view.
- **A look refused by the node's costmap check still counts** as taken, and
  its edges as looked at.

Both belong with TF47.4 (an edge counts as looked at only once a scan is
added).

## TF47.7 — Sim run

### Run `tf477on` (2026-12-07): the world had no opening to look at

`narrow_door` as first built: `multi_room` with the spawn room's doorway
narrowed to 0.8 m. `look_pass` on, `use_path_distance` off.

| | |
|---|---|
| Outcome | `EXPLORED_DONE` after 144 s |
| Goals | 7 sent, 7 reached |
| Looks | 0 |
| Edges left at the end | 2, both under 5 cells |

- **The robot drove through the 0.8 m doorway** as a normal goal (goal 3,
  16 s). An opening it can pass leaves nothing for the look pass.
- **No `tf477off` run:** it would have behaved the same.
- **The telemetry did not record `look_pass`.** `session_start` now carries
  the four `look_*` parameters.

**World changed after this run:** the 2 m doorway is back, and the top-right
corner is a closet behind a 0.25 m gap. The path field needs `robot_radius`
(0.17 m) of clearance, so no path passes a gap under 0.34 m. That holds only
with path distance on, so the sim launch gained `--use_path_distance`.

### Runs `tf477on2` and `tf477off2` (2026-12-07): closet behind a 0.25 m gap

`narrow_door` with the closet (6.7 m² inside). `use_path_distance` on in both.

| | `look_pass` off | `look_pass` on |
|---|---|---|
| Outcome | `EXPLORED_DONE` | `EXPLORED_DONE` |
| Goals sent / reached | 7 / 7 | 8 / 8 |
| Looks | 0 | 1 |
| Known area at the end | 95.68 m² | 96.86 m² |
| Closet floor mapped | 1.89 m² (28%) | 2.44 m² (36%) |
| Edges with no path at the end | 1 (104 cells) | 2 (100 cells) |

- **The look was chosen right:** 0.25 m from the edge, centred on the gap,
  about 0.3 m in front of the closet wall, 63 edge cells in view.
- **It added 0.56 m² of closet** (1.87 m² before the look, 2.44 m² after).
- **The robot stopped 0.49 m short of the look point**, about 0.8 m from the
  wall. Nav2's `xy_goal_tolerance` is 0.5 m and every goal in both runs
  stopped 0.48 to 0.53 m short. The user saw this and wants the robot to go
  right up; **left untuned for now** (2026-12-07).
- **Most of the closet stays unknown either way.** A 0.25 m gap seen from
  0.8 m is a narrow cone.
- **The closet's edges remain at the end** and count as looked at; the run
  still ends `EXPLORED_DONE`.


## TF47.8 — Robot run

### Runs `base2`, `base3` and `base4` (2026-12-08): looks on against two baselines

Split runs, the explorer on the VM, `look_on_the_way_m` 0 in all three.
`base2` was meant as a baseline but ran with `look_pass` on: the
`"look_pass": False` edit was made in the robot's checkout, and the explorer
read the VM's. Each run's `session_start` row records the value it ran with.

| | `base2` (looks on) | `base3` | `base4` |
|---|---|---|---|
| Duration | 502 s | 203 s | 148 s |
| Goals sent / reached | 20 / 19 | 14 / 14 | 7 / 6 |
| Look goals | 11 | 0 | 0 |
| Planned path, total | 65.8 m | 28.8 m | 14.3 m |
| Known area at the last goal | 51.8 m² | 49.7 m² | 45.7 m² |
| Outcome | `EXPLORED_DONE` | `EXPLORED_DONE` | `EXPLORED_DONE` |
| Clusters with no path at the end | 7 of 8 | 9 of 9 | 9 of 13 |

The area is from the map each last goal was picked on, not the final map, so
each is a slight undercount.

- **`base2` in order:** goals 1–8 normal (to 10:01:36), goals 9–19 looks (to
  10:06:59), goal 20 normal, then 14 ticks with nothing usable.
- **The robot stood still 5 to 10 s before each look** (4.9 to 9.9 s), against
  0.4 to 1.8 s before a normal goal. The user saw it as "stopping to think".
- **The look pick is slow:** replayed on the Pi, 2.3 to 3.2 s a pick against
  0.14 s for a normal pick. Not measured on the VM.
- **The rest of each gap is unexplained.** No candidate was rejected and no
  `no_frontier` row was written in the gaps. Not checked: the VM's explorer
  log for "NavigateToPose server not ready", which retries without an event
  and runs the pick again.
- **The looks cost 300 s and 37 m of path over `base3` for about 2 m² more
  map.** The two baselines differ from each other by 4 m², so the 2 m² is
  within the spread.
- **The baselines differ a lot:** `base4` ended on half of `base3`'s goals.
  Its last `no_frontier` row has four clusters refused only for the clearance
  floor (33 cells); `base3`'s has none. Two runs is a thin baseline.
- **Every run ends with 7 to 9 clusters no path reaches** (123 to 207 cells):
  frontiers drawn behind walls, which the user noticed. The markers draw every
  cluster of `min_frontier_size` or more, usable or not.
- **Failures:** `base2` goal 16, a look at (-2.89, 7.69), timed out at 82.9 s,
  0.83 m short. `base4` goal 6 timed out at 47.8 s, 0.65 m short.
- **Start poses differed**, so goal positions do not compare across runs.

Records: explore telemetry on the VM, copied to the robot's `/tmp`
(`explore-2026-12-08-base{2,3,4}*`, lost at a reboot); slam telemetry in
`~/.dome/telemetry/`; bags in `~/bags/base{2,3,4}`; `~/sar_base{2,3,4}.txt`.

**Still to run:** `look_on_the_way_m` 1.0, the step's other half.
