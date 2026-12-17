# I47 A saved map can be overwritten, or reported saved when it is not

**Priority**: High

**Date Created:** 2026-12-17

## Symptom

- **Overwritten.** When loading a saved map fails, slam starts fresh under the same name,
  and the first `/map` is saved over the old files. It happened on 2026-12-06: `f11f`
  failed to load at 20:35:37 and its pose graph was replaced at 20:37:24.
- **The same before loading has finished:** the first `/map` starts a save without waiting
  for the load's answer.
- **Falsely saved.** `SerializePoseGraph` answers with `result`, 255 for "failed to write".
  `on_save_done` ignores it and announces `map_saved`.
- `.pgm` and `.yaml` are written in place, so a crash midway leaves half a file.

## What was checked

Reproduced the first and third with fake services.

**Not fixable here:** `DeserializePoseGraph` has an empty answer, so a load that slam_toolbox
could not do is still reported as `map_loaded`.

## Theory

The map's own name may be written only when the map is new or its load was answered.
Otherwise this run saves under a name of its own, and the old map is left alone.

## Closed 2026-12-17

- The first `/map` is not saved while a load is unanswered.
- After a failed or unanswered load, the run saves as `<map>-<date>-<time>`.
- A `result` other than success is announced as `map_save_failed`.
- The picture and its yaml are written in one step (`dome_common.files`).

Tested with fakes; not run on the robot.
