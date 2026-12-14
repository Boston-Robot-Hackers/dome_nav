---
version: "1.2"
generated: "2026-12-13"
---

# Launch Utilities — `utils.py`

`utils.py` holds four small helpers for launch code, in `dome_nav` and in dome2:

- where DOME keeps its files (`dome_home`)
- which Gazebo worlds are installed (`available_worlds`, `require_world_name`)
- where the robot should spawn in a world (`world_spawn_xy`)
- how to turn a Python dict into a YAML file on disk (`write_config`)

It uses only `os`, `hashlib` and `yaml`. It does not import ROS.

## Where DOME keeps its state

DOME stores its files under one home folder: `$DOME_HOME` if that is set, else `~/.dome`. Maps and the launch cache live there. `os.path.expanduser` turns a leading `~` into the real home path.

```python
def dome_home() -> str:
    """Return DOME_HOME path, expanding ~ if needed."""
    return os.path.expanduser(os.environ.get("DOME_HOME", "~/.dome"))
```

A test can set `DOME_HOME=/tmp/test` and redirect every caller of this function at once.

## Failing early on an unknown world

If a launch file names a world that is not installed, Gazebo reports an unhelpful "file not found" after the launch has already started other processes. `require_world_name` checks the name first. If the name is wrong, it raises `ValueError` listing the worlds that do exist.

```python
def available_worlds(worlds_dir: str) -> list[str]:
    """List installed Gazebo world names (without the .world extension)."""
    return sorted(
        f[: -len(".world")] for f in os.listdir(worlds_dir) if f.endswith(".world")
    )


def require_world_name(world_name: str, worlds_dir: str, usage: str) -> str:
    """Validate world_name against the worlds actually installed in worlds_dir.

    Raises ValueError naming the available choices when missing or unknown,
    rather than letting Gazebo fail later with an opaque "file not found".
    """
    choices = available_worlds(worlds_dir)
    if world_name not in choices:
        raise ValueError(
            f"world_name is required and must be one of {choices}"
            f" (got {world_name!r}): {usage}"
        )
    return world_name
```

The caller passes `usage`, a string showing the correct command, and it is appended to the error message.

No launch file calls `require_world_name` today. Its unit tests (`test/test_utils_pure.py`) still cover it.

## Per-world spawn points

Each world has a known good spot to put the robot. `WORLD_SPAWN_XY` stores those spots, so a launch file only needs the world name. A world that is not in the table gets `(0.0, 0.0)`.

```python
# Designed spawn per world, so picking a world need not also mean recalling its origin.
WORLD_SPAWN_XY: dict[str, tuple[float, float]] = {
    "simple_room": (-1.0, -1.0),
    "multi_room": (1.0, 1.0),
    "narrow_door": (1.0, 1.0),
    "house": (7.5, 9.4),  # the hallway (dome2 F06, TF06.11)
}


def world_spawn_xy(world_name: str) -> tuple[float, float]:
    """Return the designed robot spawn (x, y) for a known world name."""
    return WORLD_SPAWN_XY.get(world_name, (0.0, 0.0))
```

`dome2/launch/vm_sim.launch.py` calls this to get its spawn x and y.

## Handing a node a config file

### The problem

`robot_state_publisher` needs the robot's URDF, a long XML text. dome2's `vm_sim.launch.py` has a comment saying that passing it as one command-line argument hangs the process spawn. So the launch file puts the URDF in a YAML *parameters file* and gives the node the file's path.

That needs a file on disk. Python's `NamedTemporaryFile` would create a new file in `/tmp` on every launch, and nothing would delete them. `write_config` avoids that by giving the file a name that depends only on its content.

### What goes in and what comes out

`write_config(data)` takes a dict and returns the path of a YAML file holding it. Here is a small example, run with `DOME_HOME` pointing at a temporary folder:

```python
write_config({"robot_description": "<robot/>", "use_sim_time": True})
# -> "<DOME_HOME>/launch_cache/1d1c6c54422d7902.yaml"
```

The file contains:

```yaml
robot_description: <robot/>
use_sim_time: true
```

The name `1d1c6c54422d7902` is the first 16 hex digits of the SHA-1 hash of that YAML text. Calling the function again with the same keys in the same order gives the same text, the same hash, and the same path. Any change to the data gives a different path. So does a change of key order, because the YAML text is then different.

### How it works

The function does five things:

1. Find (and create if needed) the folder `launch_cache` under `dome_home()`.
2. Turn `data` into YAML text. `sort_keys=False` keeps the keys in the order the caller wrote them.
3. Hash that text with SHA-1 and keep the first 16 hex digits (64 bits).
4. Build the path `launch_cache/<digest>.yaml`.
5. Open the path for writing, write the text, and return the path.

```python
def write_config(data: dict) -> str:
    """Write merged config to a content-addressed file under the DOME_HOME launch cache.

    Keyed by a hash of the rendered YAML so identical configs reuse one file and
    repeated launches do not accumulate temp files (the old NamedTemporaryFile
    approach leaked one file per launch into /tmp).
    """
    cache_dir = os.path.join(dome_home(), "launch_cache")
    os.makedirs(cache_dir, exist_ok=True)
    blob = yaml.dump(data, default_flow_style=False, sort_keys=False)
    digest = hashlib.sha1(blob.encode()).hexdigest()[:16]
    path = os.path.join(cache_dir, f"{digest}.yaml")
    with open(path, "w") as f:
        f.write(blob)
    return path
```

```mermaid
flowchart LR
    A["data dict"] --> B["yaml.dump<br/>(keeps key order)"]
    B --> C["sha1, first 16 hex digits"]
    C --> D["path = launch_cache/digest.yaml"]
    D --> E["open(path, 'w') and write"]
    E --> F["return path"]
```

There is no "does the file exist?" check. The function writes every time. If the file is already there, it is overwritten with the same bytes, so the result is the same either way. This is why ten identical launches leave one file instead of ten, which `test_repeated_identical_writes_do_not_accumulate` checks.

### The name of the technique

Naming a file after a hash of its content is called *content-addressed storage*. Git stores its objects the same way. The name is a function of the content, so the same content always lands on the same file.

The hash is of the YAML text, not of the dict. So the file name always matches what is inside the file.

## Observations and possible improvements

- **Different configs could in theory share a name.** If two different configs had the same 16-digit prefix, the second `write_config` would overwrite the first file, and both callers would get the same path holding the second config. With 64 bits and non-adversarial input this is very unlikely. A comment saying the short hash is a deliberate choice would help.
- **Overwriting is not atomic.** `open(path, "w")` empties the file before writing. A node reading the file at that moment could see it empty or partly written. Writing to a temporary name and then calling `os.replace`, or skipping the write when the file already exists, would avoid it.
- **The cache is never cleaned.** It gets one file per distinct config, not one per launch, but it still grows if configs keep changing. A sweep that deletes old entries on startup would limit it.
- **`dome_home` is copied elsewhere.** `dome_telemetry/nodes/battery_telemetry_node.py` defines its own `dome_home()`. A change to the default folder must be made in both places.
- **`world_spawn_xy` and `available_worlds` can disagree.** A new `.world` file with no entry in `WORLD_SPAWN_XY` spawns at the origin. A test already checks the installed worlds against the table.
