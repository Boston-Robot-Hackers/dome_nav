# dome_nav — Current Session Handoff

Read at every session start. Shape and size budget (~8 KB / 150 lines) are in
`.claude/process.md`'s *current.md* rules. Done work → `history.md`; durable
facts (architecture, params, launch, commands) → `notes.md`.

## Open

### Pick up here (2026-11-23)

**Process-kit sync, no code behavior change.**

- `.claude/` synced to the canonical `j3` kit, except `settings.local.json`.
- The process folders moved under `process/` (`01-literate` … `05-issues`),
  matching j3 and the `dome_semantic`/`dome_mission` siblings. Path references
  were updated throughout.
- `changelog.md` was renamed `history.md`. This file was cut down to open
  items only, and its reference sections moved to `notes.md`.
- Every feature and task file got a `Date Created` taken from git history.
- The `__pycache__/*.pyc` files that `805f1ae` tracked by mistake are now
  untracked and gitignored.
- Ruff is clean on the 6 `.py` files touched: `ruff format`, safe autofixes,
  `chmod +x`, one merged nested `if`, one dead unpack removed, and one
  justified `noqa: BLE001` in a test. Suite: 241 pass; the 4 known live-stack
  `test_map_validation` tests need a robot.

**Watch out: `uv` is not installed here.** The j3 ruff hook runs
`uv run ruff` and silently skips without uv, so ruff-on-edit is off. Run
`ruff check` / `ruff format --check` by hand on changed files. `/checkpoint`'s
`uv run pytest` won't work either; use `python3 -m pytest`. The user chose
not to change j3 for this.

### Next

1. **I13** — migrate the real Nav2 params to Kilted
   (`nav2_params_real.yaml`, `nav2_params_localization_real.yaml`,
   `nav2_params_explore_real_mini.yaml`). Then rebuild the SLAM params from
   Kilted upstream, re-adding only measured deltas. This gates the Nav2 modes
   of `robot.launch.py`.
2. **Live-verify the Nav2 action-ACK timeouts are gone** on the 8-vCPU dev
   VM (M4 Pro host, 2026-08-21). The old 1-core VM was the suspected cause.
3. **Restore `FootprintApproach` `enabled: true`** in
   `nav2_params_explore_sim.yaml` and `nav2_params_explore_real.yaml`. It was
   disabled for diagnostics.
4. TF15 T05 — live verify, novelty scoring on vs off.
5. Real-robot retest of wall standoff (local `cost_scaling_factor` 5.0→3.0).

### Cross-repo (lives in siblings)

- **F33 semantic exploration, Phase A** is in `dome_semantic`, records
  included. T01–T04 and T06 are done. **T07 is next**: a fake
  `/oak/detections_3d` producer for sim. T08–T10 have not started.
- **Mode B go-to-label** lives in `dome_mission`. It has not been live-verified
  there yet.

### Open features (`process/03-features/notdone/`)

- **F05** rosbag integration test — TF05 written, not started. It also covers
  the F27/F31 heuristic-firing gap (T06).
- **F09** dome_control integration — T04 live smoke pending.
- **F10** exploration — only live verify T06/T07 is open. It is parked behind
  the start-wedge, whose cure F29 is deferred.
- **F15** novelty scoring — code done; T05 live verify pending.
- **F26** survey-algorithms paper — TF26 T01–T05 not started.

### Deferred (`process/03-features/deferred/`)

- F28 reason-tagged exclusion, F29 BackUp escape (start-wedge cure), F30
  path-distance ranking, F32 candidate-source abstraction. None has a task
  file.
- F29 probe artifacts for its revival: `scratchpad/count_footprint_points.py`
  (R=0.17, min_points=6).

### Known-but-unfixed nav tuning

- Planner choice unsettled: real configs use SmacPlanner2D, sim uses NavFn.
- Real-robot MPPI CPU is high; candidates are `batch_size` 1000→500 and
  freq 20→10 Hz.
- Real robot: explore runs but **stalls when started wedged near an
  obstacle** (F29, deferred).

### Open issues

- **I13** real-robot Nav2 params not migrated to Kilted; the SLAM params
  copy is out of step too. See `process/05-issues/open/I13-*.md`.
