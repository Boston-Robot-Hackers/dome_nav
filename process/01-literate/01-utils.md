---
version: "1.4"
generated: "2026-12-15"
covers:
  - dome_nav/utils.py
---

# Launch Utilities — `utils.py`

Four small helpers for launch code, used by dome_nav and dome2. The module imports no ROS.

## Where DOME keeps its state

Maps, telemetry and the launch cache live under one home folder. Setting `DOME_HOME` redirects every caller at once, which is how tests stay out of the real one.

```python
def dome_home() -> str:
    """Return DOME_HOME path, expanding ~ if needed."""
    return os.path.expanduser(os.environ.get("DOME_HOME", "~/.dome"))
```

## Worlds for the simulation

- **`available_worlds`** lists the `.world` files in a folder.
- **`require_world_name`** raises `ValueError`, naming the worlds that do exist, instead of letting Gazebo fail later with an opaque "file not found". No launch file calls it; only its unit tests do.
- **`world_spawn_xy`** gives a good spot to put the robot in each world, from the `WORLD_SPAWN_XY` table, so a launch file needs only the world's name. An unknown world gets `(0.0, 0.0)`. dome2's `vm_sim.launch.py` uses it.

## `write_config`: a config file named by its content

Some settings must reach a node as a file. The robot's URDF, for example, is too long for a command line: dome2's `vm_sim.launch.py` notes that it hangs the process spawn. A fresh temporary file per launch would pile up, so `write_config` derives the name from the content:

```python
    blob = yaml.dump(data, default_flow_style=False, sort_keys=False)
    digest = hashlib.sha1(blob.encode()).hexdigest()[:16]
    path = os.path.join(cache_dir, f"{digest}.yaml")
    with open(path, "w") as f:
        f.write(blob)
    return path
```

This is *content-addressed storage*, as in Git. Ten identical launches leave one file, and any change to the data gives a different path. A change of key order does too, because the hash is of the YAML text and `sort_keys=False` keeps the caller's order.

There is no "does it exist?" check: the file is written every time, with the same bytes.

## Observations

- **The cache is never cleaned.** It holds one file per distinct config, so it grows as configs change. Deleting old entries at startup would limit it.
- **The short hash is undocumented.** Two configs sharing the same 64 bits would overwrite each other. That is very unlikely, but a comment saying the length is deliberate would help.
