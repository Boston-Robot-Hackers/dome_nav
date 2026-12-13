# I24 Goals keep returning to the same hard frontier

**Priority**: Medium

**Date Created:** 2026-12-02

## Symptom

Across exploration runs the explorer sends goals to the same
hard-to-reach frontier again after earlier goals there failed.

## What was checked

Recorded as an observation only; no run or goal numbers were written down
with it. The blacklist is cleared once when every target is filtered
(*"clearing blacklist once and retrying"*), which re-admits failed goals.

## Latest theory

Unverified. Either the blacklist radius (0.5 m) is smaller than the
frontier, so a neighbouring cell is picked, or the one-time clearing brings
the frontier back. The planned parking stage of the scorer design
(`design-pass1-scorer.md`, D1) addresses this.

## Findings 2026-12-08

Offline, over every `explore-*.jsonl` in `~/.dome/telemetry/` (2026-11-24
to 2026-12-05), with a scratch script. For each failed goal (`aborted`,
`stuck`, `timeout`, `rejected`), I looked for a later goal in the same
session within 0.5 m of it. A failure counts as blacklisted if the next
`goal_sent` row's `blacklisted` count grew.

**What the data shows**

- **81 failed goals.** 68 were followed by another goal in the same
  session: 52 blacklisted and 16 not.
- **27 later goals landed within 0.5 m of an earlier failure:**
  - **13: blacklisted, no clear in between,** at 0.22 to 0.49 m. Examples:
    `f38demo` goal 11, revisited four times (goals 12, 13, 16, 17);
    `diag5` goal 1 (goals 2, 3); `f41demo1`, `diag2`, `diag4`, `f46run1`.
  - **11: not blacklisted, no clear,** often at 0.0 to 0.1 m (`thu11` goal
    8, `f45run1` goal 7, `f41full2` goals 9 and 14, `fri01` goal 11). These
    are presumably the start-occupied aborts, which are deliberately not
    blacklisted (I14). Unverified per case.
  - **3: after a `blacklist_cleared`** (`wed03` goal 11 → 31 to 33, `diag2`).
- **The one-time clear is a minor cause, 3 of 27.**
- **The main cause of revisiting a blacklisted goal is in the code.**
  `keep_off_blacklist` (`frontier_explorer.py:360`) tests the *raw frontier
  cell* against the blacklist. The blacklist holds the *sent goal*, which is
  `goal_inset_m` (0.3) closer to the robot (`inset_goal_xy`, `:670`). So a
  cell just outside 0.5 m of an entry can produce a goal about 0.2 m from
  it. That matches the 0.22 to 0.49 m seen. `frontier_params.py:152-154`
  already notes the mismatch and only guards `blacklist_radius >
  goal_inset_m`.

**What the data does not show**

- **Whether a revisited goal was really the same hard frontier.** It was a
  goal near a failed one, which is not necessarily the same frontier.
- **Why each unblacklisted failure was not blacklisted.** Start-occupied is
  the likely reason, but the reason is not in the `goal_sent` row.
- **Runs whose telemetry is on the VM** (`base2`–`base4`).

**Candidate fix (a decision, not made):** test the exclusion against the
candidate's goal point (`goal_world_xy`) rather than its raw cell, or widen
the radius by `goal_inset_m`. Either changes which goals are offered.

## Findings 2026-12-10 (sim, `house` world)

dome2 F06's `house` world reproduces it. Run `house1`, on the VM, log
`~/.ros/log/2026-12-10-10-30-17-343404-vm-583080/launch.log`:

- **Goal #27** at map (1.79, 5.17), 12.4 m away: `ABORTED after 21.2s` with
  "failed to plan", then blacklisted. The spot is the 0.4 m pocket between
  bedroom 2's wardrobe and the north wall, which the robot can't enter.
- "Blocked: targets exist but all filtered — clearing blacklist once and
  retrying" (10:42:37).
- **Goal #28** at map (1.78, 5.17), **0.01 m from #27**, `blacklisted=0`:
  aborted the same way. The run then ended `NO_TARGETS_BLOCKED`.
- So this is the one-time clear case, not the inset mismatch. It cost
  about 40 s of a 12-minute run.

## Triage (2026-12-12): do now, after the issue triage

**Decided (user):** test the blacklist against the candidate's goal point
(`goal_world_xy`), not its raw frontier cell. Not a wider radius, which would
also rule out good frontiers nearby. A chore with a regression test.

**Check:** replay the recorded runs and list the goal choices that change,
then close this issue.

**Left alone on purpose:** failures that are not blacklisted (start occupied,
I14), and the one-time clear, which gives a second chance on a grown map.

## Fix written 2026-12-12, not committed

`keep_off_blacklist` now tests the goal point (`goal_world_xy`).

Replayed over the 96 recorded decisions that had a blacklist, old test against
new:

- **Goals within the radius of an earlier failure: 9 before, 0 after.**
- 14 choices change. One of them has no goal left (`wed03` goal 33).
- **5 of the 14 are goals the old test ruled out,** now 0.50 to 0.54 m from a
  failure. A cell's goal shifts as the robot moves, so a cell can come back.

The old test reproduces the recorded goal in only 59 of the 96, because the
explorer has changed since those runs. The counts compare old with new code on
the same maps, not with what the robot did.

Left: confirm in the short exploration (`dome2/process/02-doc/run-sheet-six-issues.md`).

## Robot run `six1`, 2026-12-13: the case did not come up

12 goals, 11 reached, `EXPLORED_DONE`, map saved. Goal #7 was the only failure,
and only because the user pressed *Stop*. Later goals stayed at least 1.38 m
from it. Old and new test pick the same goals in all five decisions that had a
blacklist, so this run neither proves nor disproves the fix.

**Closed 2026-12-13** (user) on the replay of the 96 recorded decisions, the
check set in the triage.

## Seen working on the robot, run `low3`, 2026-12-13

The case came up after this issue was closed. Goal #6 at (-6.97, 1.31) got
stuck, 1.1 m short. Replayed on the decision that followed, the old test goes
back to a goal **0.21 m** from it; the robot, with the new test, went to one
2.11 m away. The run then ended `EXPLORED_DONE`, 9 of 10 goals.
