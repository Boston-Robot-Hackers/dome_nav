---
version: "1.1"
generated: "2026-12-15"
covers:
  - dome_nav/merged_configs.py
---

# One Tuned Config, Small Variations: `merged_configs.py`

## What this module does

dome_nav's Nav2 and slam configs are **tuned for exploring**. Driving to a person's goals on a saved map (dome2's `dm nav2`) needs a few values to differ. The tempting fix is a second pair of YAML files. That would mean two tuned configs drifting apart, the first time someone retunes one and forgets the other.

Instead, this module **reads the tuned file, changes only what must differ, and writes a merged copy** to `DOME_HOME`'s launch cache. The launch units pass the copy's path to the node. This is the *base-plus-override* pattern: one source of truth and small, named deltas.

```mermaid
flowchart LR
    N[nav2 params.yaml<br/>tuned for exploring] --> PG[person_goal_params]
    PG -->|tolerances 0.25 m / 0.25 rad| W1[write_config]
    S[slam params.yaml<br/>tuned for mapping] --> LP[localize_params]
    LP -->|mode=localization,<br/>map file, start pose| W2[write_config]
    W1 --> C[(~/.dome/launch_cache/&lt;hash&gt;.yaml)]
    W2 --> C
```

## Person goals: spot and heading both count

The explore config accepts **any heading within 0.5 m**. A frontier is "somewhere over there", and a needless turn on the spot can even graze a post. A person who clicks a spot and drags an arrow means both of them.

```python
PERSON_GOAL_TOLERANCE = {"xy_goal_tolerance": 0.25, "yaw_goal_tolerance": 0.25}

controller = config["controller_server"]["ros__parameters"]
controller["general_goal_checker"].update(PERSON_GOAL_TOLERANCE)
```

The deltas are **module constants**, so they show up in the code and can be imported by tests.

## Localizing on a saved map

`localize_params` turns the mapping config into a localization one. It does four things:

- **`mode="localization"`**: slam_toolbox matches scans against the map and **never changes the saved file**.
- **`map_file_name`**: the map's path without a suffix, as slam_toolbox expects.
- **`map_start_pose=[0, 0, 0]`**: localization mode refuses `map_start_at_dock`, so the pose is given explicitly.
- **`map_start_at_dock=False`**.

### Why (0, 0) is rarely right

The map's origin is **where odometry was zero, usually the last base start, not where mapping began**. So the robot almost never starts there. The operator must set the pose in rviz before the first goal, and dome2's `nav2` target prints that warning. That is a limit of slam_toolbox's localization mode, not of this module.

### Failing early

Before touching the config, the function checks that `.posegraph` and `.data` exist, and raises `FileNotFoundError` naming the missing file. Without this, slam_toolbox would start and fail deep in its own logs. dome2's Makefile performs the same check at the keyboard (`need_saved_map`), so this check is a second line of defence for anyone who runs `bl` directly.

## Where the copies go

`write_config` (chapter 1, `utils.py`) names each file by **a hash of its contents**, so identical configs reuse one file and launches do not pile up temp files. The cost is that two launches with the same config write the same path. `write_config` empties the file before writing it, so a second launch can briefly expose an empty config to the first.

## Observations

- **The YAML paths are hard-coded.** `config["controller_server"]["ros__parameters"]["general_goal_checker"]` raises a bare `KeyError` if the tuned file is restructured. A small helper that names the missing key would make that failure readable.
- **(0, 0) is a known wrong guess.** Saving the robot's last pose beside the map, and starting from it, would usually make the rviz step unnecessary.
