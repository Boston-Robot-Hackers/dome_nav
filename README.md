# dome_nav

Navigation and SLAM management package for the DOME robot.

Wraps slam_toolbox and Nav2. Owns all SLAM/navigation config, manages map
persistence across sessions, and exposes navigation **primitives** — including
autonomous exploration as the `ExploreArea` action (`dome_nav_msgs`).

Mission sequencing and go-to-label were extracted to the neutral **dome_mission**
package (F35); dome_nav no longer owns `/intent` or semantic knowledge.

## Related packages

- **dome_mission** — mission FSM; owns `/intent`, drives `ExploreArea` + Nav2.
- **dome_nav_msgs** — the `ExploreArea` action interface (ament_cmake).
- **dome_semantic_msgs** — `SemanticTarget` / `SemanticTargetArray`.

## Quick start

```bash
colcon build --packages-select dome_nav
source install/setup.bash
bl dome_nav robot.launch.py --map_name <name>   # slam unit: SLAM mapping
bl dome2 explore.launch.py --map_name <name>    # explore mode (dome2's base running)
```

dome_nav's launch files start one **unit** each (`--unit slam|nav2|explorer`;
`remote.launch.py` offers `slam` and `explorer`). Modes are combinations of
units chosen in dome2 — see `process/02-doc/spec.md` → *Modes*.

## Map persistence

Maps are saved to `~/.dome/slam_maps/<map_name>.*` when the first map arrives
and on clean shutdown, and resumed on the next run with the same name. The
robot must start at the same physical origin (the dock) each session.

## See also

- `process/02-doc/spec.md` — full interface specification
- `process/02-doc/current.md` — session status and next steps
- `process/02-doc/notes.md` — architecture decisions
