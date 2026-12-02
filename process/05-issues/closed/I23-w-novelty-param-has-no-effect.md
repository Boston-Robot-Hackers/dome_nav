# I23 `w_novelty` is passed everywhere but does nothing

**Priority**: Low

**Date Created:** 2026-12-02

## Symptom

`w_novelty: 1.0` is set in `dome_nav/launch_units.py`,
`launch/robot_explore.launch.py` and `launch/sim_explore_node.launch.py`, and
appears in every decision record's tuning. It has no effect: the novelty
scorer is only registered when `use_novelty_scoring` is on, and it is off.

## What was checked

Code reading: `frontier_params.py` documents it as *"only when
use_novelty_scoring"*. Not a fault in behaviour; it misleads a reader of the
parameters or of a decision record.

## Latest theory

Leave it until F15's live check (TF15 T05) decides whether novelty scoring
stays. Then either turn it on or remove the weight from the launch
parameters.

## Closed 2026-12-02 — moot

By design, not a fault: the weight applies only when `use_novelty_scoring`
is on, and `tunable_parameters.md` and `frontier_params.py` say so. Whether
novelty scoring stays is tracked by F15 (TF15 T05).
