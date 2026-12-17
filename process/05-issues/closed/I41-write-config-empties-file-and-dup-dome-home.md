# I41 `write_config` briefly empties its file; `dome_home()` is defined twice

**Priority**: High (user, 2026-12-15)

**Date Created:** 2026-12-15

## Symptom

There are two problems, both raised as chores on 2026-12-13 and recorded together
here as one issue (user, 2026-12-15).

### 1. `write_config` briefly empties its file

- `dome_nav/utils.py`'s `write_config` writes merged config to
  `$DOME_HOME/launch_cache/<hash>.yaml` with `open(path, "w")`.
- `"w"` empties the file first, then writes it. The file name is the hash of its
  contents, so two launches with the same config write the same file.
- A reader that opens the file between those two steps gets an empty or
  half-written YAML. Two launches at once, or a launch while a running
  node re-reads its params, can hit this.
- Callers: `merged_configs.py` (two places).

### 2. `dome_home()` is defined twice

- `dome_nav/utils.py` and
  `dome_telemetry/dome_telemetry/nodes/battery_telemetry_node.py` each
  define it with the same body, `expanduser($DOME_HOME or ~/.dome)`.
- If one changes and the other doesn't, the two packages read different
  homes.

## Tests done

- None. Found by reading the code. No failure has been seen on the robot
  yet.

## Fix to consider

- **(1)** Write to a temporary file in the same directory, then use
  `os.replace()` to swap it in, which is atomic on one filesystem. If the
  file already exists with the right hash, skip the write. Test: the target
  is never empty or partial while a write runs, and a second write of the
  same config leaves it unchanged.
- **(2)** Keep one definition. dome_telemetry should not depend on
  dome_nav, so it needs a shared home (a small common module) or a decision
  to leave both copies with a comment. This needs the user's decision.

## Resolution (2026-12-17)

Fixed by dome2's TF23.3, with the new `dome_common` package:

- **(1)** `write_config` uses `dome_common.files.write_text_safely`, which writes
  a new file and swaps it in. dome_semantic saves its map the same way.
- **(2)** `dome_home()` is defined once, in `dome_common.files`. dome_nav,
  dome_semantic, dome_telemetry and dome2 use it.

Tests: `dome_common/test/test_files.py`, and
`test_a_reader_of_the_same_config_is_not_cut_off` here.
