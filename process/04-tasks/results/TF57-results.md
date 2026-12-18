# TF57 results

## TF57.1 — Replay of 14 runs (2026-12-18)

**Source:** the decision files on the Pi of the 14 runs made with path
distance on: `fri01`, `low3`, `low5`, `six1`, `truth1`, `low6`, `low7`,
`i38`, `charlie`, `charlie2`, `firstfloor2`, `firstfloor3`, `thu05`,
`thu09`. 198 goals whose recorded pick is among the replayed candidates.
Script: `scratchpad/tf57_replay.py`.

**What is compared, per goal:** the cell the live scorer picked, and the
cell each cost would pick from the same candidates. `L` is the path length
to the frontier cell. A *long pick* is over 4 m when a candidate was within
2 m. **Replay shows the pick, not what follows it:** it cannot say which
scorer finishes a run sooner.

| Scorer | Long picks | Picks under 1 m | Mean `L` m | Mean opening m | Mean clearance at goal m |
|---|---|---|---|---|---|
| live | 7 | 2 | 2.74 | 11.1 | 0.55 |
| the note's cost (`c_ref` 0.4, `g_cap` 2, `w_g` 0.5) | 0 | 70 | 1.92 | 10.3 | 0.49 |
| `L` only | 0 | 83 | 1.90 | 9.9 | 0.47 |
| no clearance term | 0 | 83 | 1.91 | 10.1 | 0.47 |
| `c_ref` 0.8 | 0 | 61 | 1.95 | 10.3 | 0.51 |
| `g_cap` 10, `w_g` 0.3 | 0 | 81 | 2.02 | 11.9 | 0.47 |
| `g_cap` 20, `w_g` 0.2 | 3 | 82 | 2.08 | 12.7 | 0.48 |

### Findings

- **Every variant removes the long picks** (7 of 198 under the live
  scorer), except the one with the largest size bonus.
- **The cost as written is "nearest frontier by path".** The note's
  constants pick the same cell as `L` alone on 151 of 198 goals, and the
  mean `L` differs by 0.02 m.
  - **The size term is a constant.** Opening length is the cell count
    times 0.05 m: the median candidate is 2.7 m and 56% are over the 2 m
    cap, so most get the same bonus.
  - **The clearance term is small,** as the feature file expected.
- **The large change is short hops, not the long picks.** 70 to 83 picks
  of 198 are under 1 m away, against 2 today. That comes from retiring
  `preferred_goal_distance` (2.0 m), which the live scorer pulls toward.
  - Nav2 stops within 0.5 m of a goal (`xy_goal_tolerance`), so a goal
    under 1 m away is under 0.5 m of driving, and slam adds a scan only
    about every 0.27 m. That is F50's stale-map case, made common.
- **The live scorer's long picks go to the big openings.** The seven went
  to frontiers 12 to 54 m long, 4 to 12.5 m away; the cost's pick each
  time was a frontier 1 to 12 m long, 1 to 1.7 m away.
- **`fri01` goal 9** (one of the three long goals of 2026-12-08): every
  candidate was about 7.7 m away by path. No scorer shortens it; it is not
  a jump.
- **Goals sit a little nearer walls:** mean clearance at the goal 0.47 to
  0.49 m against 0.55 m.

### The seven long picks

| Run, goal | Live: `L`, opening | Cost: `L`, opening |
|---|---|---|
| `fri01` 4 | 5.77 m, 29.7 m | 1.10 m, 3.0 m |
| `low3` 3 | 5.15 m, 18.0 m | 0.99 m, 5.0 m |
| `low7` 4 | 4.29 m, 53.9 m | 1.53 m, 11.5 m |
| `charlie2` 3 | 5.56 m, 34.8 m | 1.31 m, 6.9 m |
| `firstfloor3` 6 | 5.64 m, 28.6 m | 1.04 m, 1.2 m |
| `firstfloor3` 9 | 5.05 m, 22.4 m | 1.74 m, 2.0 m |
| `firstfloor3` 20 | 12.50 m, 12.6 m | 0.99 m, 0.8 m |

## TF57.1, second replay — a minimum reach and a real size bonus (2026-12-18)

Same 198 goals. No clearance term in any row. The size bonus is 0.3 m per
metre of opening, capped at 10 m. *Hard* means cells nearer than the reach
are used only when nothing else is left; *soft* adds
`k * max(0, reach - L)` to the cost.

| Scorer | Long picks | Under 1 m | 1 to 1.5 m | 1.5 to 2.5 m | 2.5 to 4 m | Over 4 m | Mean `L` m |
|---|---|---|---|---|---|---|---|
| live | 7 | 2 | 48 | 78 | 46 | 24 | 2.74 |
| hard, reach 1.0 | 1 | 1 | 124 | 38 | 16 | 19 | 2.11 |
| soft, reach 1.0, `k` 3 | 0 | 47 | 79 | 38 | 16 | 18 | 2.05 |
| soft, reach 1.2, `k` 3 | 0 | 2 | 123 | 39 | 16 | 18 | 2.14 |
| **soft, reach 1.5, `k` 2** | **0** | **2** | **79** | **81** | **18** | **18** | **2.29** |
| soft, reach 1.5, `k` 3 | 1 | 2 | 70 | 89 | 18 | 19 | 2.31 |
| soft, reach 2.0, `k` 2 | 2 | 2 | 37 | 117 | 22 | 20 | 2.54 |

- **A hard minimum only moves the pile:** 124 of 198 picks land between
  1.0 and 1.5 m. It also sends `firstfloor3` goal 20 12 m, because the one
  near frontier was 0.99 m away; every soft row takes the near one.
- **Soft, reach 1.5 m, `k` 2 is the proposal:** no long picks, 2 short
  hops (the same as today), and the picks spread over 1 to 2.5 m. The mean
  path is 0.45 m shorter than today's.
- **This is `preferred_goal_distance` again, one-sided and in metres:** it
  discourages goals nearer than 1.5 m and does nothing to farther ones.
- Size bonus weights of 0.5 (cap 10) and 0.2 (cap 20) brought 4 long picks
  back with a hard reach of 1.0; 0.3 is near the most that stays clear.

## TF57.2 — the built scorer on the same runs (2026-12-18)

- **With `use_metre_cost` off, the scorer reproduces 198 of 198 recorded
  picks.**
- **How far the goal sent is from the robot** (straight line; the goal is
  the frontier cell pulled 0.3 m toward the robot, so it is nearer than
  `L`):

| Scorer | Under 0.8 m | 0.8 to 1 m | 1 to 1.5 m | 1.5 to 2.5 m | 2.5 to 4 m | Over 4 m | Mean m |
|---|---|---|---|---|---|---|---|
| live | 29 | 13 | 52 | 61 | 25 | 18 | 2.13 |
| metre cost, reach 1.5, weight 2 (built) | 21 | 22 | 101 | 28 | 11 | 15 | 1.78 |
| reach 1.8, weight 2 | 19 | 15 | 103 | 31 | 15 | 15 | 1.94 |
| reach 2.0, weight 2 | 19 | 14 | 58 | 76 | 16 | 15 | 2.00 |

- **Goals under 1 m away are already common today** (42 of 198), so the
  new cost is no worse there (43), and the mean drive is 0.35 m shorter.
- **A reach of 2.0 m** gives a spread much like today's with 3 fewer long
  drives; it is a parameter, so the robot runs can try it.
