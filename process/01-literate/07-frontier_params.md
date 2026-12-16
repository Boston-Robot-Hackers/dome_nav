---
version: "1.6"
generated: "2026-12-15"
covers:
  - dome_nav/frontier_params.py
---

# Frontier Params — one dataclass as the single source of truth

`frontier_params.py` owns the frontier algorithm's tuning knobs and the per-tick
merge with the node's shared params. The code that turns any tuning
dataclass into ROS parameters lives in `ros_params.py` (appendix X10), and the
field helper `tuning_field` in `explore_context.py`. The failure this avoids
is transcription: written by hand, each knob would appear about four times (the
dataclass, the merged-tuning dataclass, the merge function, and the declare/read
function), and any copy could drift silently.

The design has one idea at its center: **the dataclass is the
only place a knob is ever named**. Everything else — ROS declaration,
descriptors, read-back, and the merged per-tick view — is derived from
`dataclasses.fields()` at runtime.

```mermaid
flowchart LR
    subgraph startup["Startup (once)"]
        FP["FrontierParams<br/>(dataclass + metadata)"]
        DEC["declare_dataclass_params()"]
        ROS["ROS parameter server<br/>(launch / yaml overrides)"]
        FP -->|"fields(): name, default,<br/>descriptor from metadata"| DEC
        DEC -->|"declare_parameter()"| ROS
        ROS -->|"get_parameter() read-back"| FPI["FrontierParams<br/>instance"]
    end
    subgraph tick["Per tick"]
        EP["ExploreParams<br/>(node-shared)"]
        MT["merge_tuning()"]
        FT["FrontierTuning<br/>(inherits FrontierParams)"]
        PURE["pure functions in<br/>frontier_explorer.py"]
        EP --> MT
        FPI --> MT
        MT --> FT --> PURE
    end
```

## Declaring a knob: metadata travels with the field

A tunable field is not a bare dataclass field; it is built by `tuning_field()`
(from `explore_context.py`, shared by both param dataclasses), which attaches
the field's ROS-facing documentation as dataclass metadata. The field and its
description can never drift apart because they are written in the same breath:

```python
def tuning_field(...):
    metadata = {
        "ros_description": desc,
        "ros_important": important,
        "ros_dynamic": dynamic,
    }
    if min_value is not None:
        metadata["ros_min"] = min_value
    return field(default=default, metadata=metadata)
```

The four metadata keys have distinct fates:

- **`ros_description`** is live: it becomes the `ParameterDescriptor`, so
  `ros2 param describe /explore_manager w_clearance` explains the knob to an
  operator. Units are stated in the text (`(m)`, `cells`) because ROS has no
  unit system.
- **`ros_important`** and **`ros_dynamic`** are documentation-only. Nothing
  reads them in code. They record design intent — which knobs an operator
  should touch versus structural ones, and which are *meant* to be
  adjustable mid-run. Every param is read once at startup, so "dynamic" states
  intent, not mechanism. A test asserts
  every field carries both flags so the doc surface cannot silently rot.
- **`ros_min`** is live: it becomes a `FloatingPointRange` on the descriptor,
  so ROS itself — not our code — rejects a negative scorer weight at
  `ros2 param set` time.

## FrontierParams: the single source

The dataclass lists each knob exactly once, with its default and its metadata:

```python
@dataclass
class FrontierParams:
    min_frontier_size: int = tuning_field(
        15, "Minimum cells in a frontier cluster to be a candidate",
        important=True, dynamic=False)
    ...
```

Some of the less obvious ones:

- **`min_goal_dist_m`** (default 0, off): the least distance from the robot to
  the inset goal. The description says to set it above Nav2's
  `xy_goal_tolerance`, because Nav2 counts a goal inside that tolerance as
  reached without moving.
- **`use_path_distance`** (default `False`, dynamic): path length replaces
  straight-line distance (chapter 6).
- **`look_pass`** (default `False`) and its limits **`look_max_count`** (15),
  **`look_max_s`** (300 s) and **`look_on_the_way_m`** (0, off): the pass
  that, before ending, stops near each *settled* edge so the lidar can look in.
  It is off because looks cost a lot for little: 11 of them took 300 s on the robot
  and added about 2 m² of map (a comment on the field).

The same knobs, grouped by what they do to the score:

- **`w_distance`**, **`w_novelty`** and **`w_clearance`** weight the three
  scorers. Scorer outputs are normalized to 0–1, so the weights compare directly.
- **`w_novelty`** only counts when `use_novelty_scoring` is on.
- **`w_clearance` at 0** switches off both the clearance bonus and the clearance
  floor.
- **`robot_radius` + `clearance_margin_m`** is that floor: a goal nearer a wall
  than this is refused.

## FrontierTuning: inheritance as a dedup trick

The pure functions in `frontier_explorer.py` need one flat object per tick:
the frontier knobs *plus* the two node-shared fields they also consult
(`blacklist_radius`, `max_explore_radius`). Restating every field in a second dataclass would invite drift, so it inherits:

```python
@dataclass
class FrontierTuning(FrontierParams):
    blacklist_radius: float = 0.5
    max_explore_radius: float = 0.0
```

Dataclass inheritance appends the subclass's fields to the parent's, so a knob
added to `FrontierParams` appears in `FrontierTuning` with zero edits. The merged
view can't fall out of step with the source, because it *is* the source plus two
fields.

## merge_tuning: derive everything, overlay the exceptions

The merge runs once per tick. Its shape is: validate the one cross-parameter
invariant, then pass every frontier field through mechanically and overlay the
two shared fields explicitly:

```python
def merge_tuning(shared: ExploreParams, frontier: FrontierParams) -> FrontierTuning:
    if shared.blacklist_radius <= frontier.goal_inset_m:
        raise ValueError(
            f"blacklist_radius ({shared.blacklist_radius}) must exceed "
            f"goal_inset_m ({frontier.goal_inset_m}): a cell's goal shifts by "
            "about the inset as the robot moves."
        )
    return FrontierTuning(
        **{
            field_def.name: getattr(frontier, field_def.name)
            for field_def in fields(frontier)
        },
        blacklist_radius=shared.blacklist_radius,
        max_explore_radius=shared.max_explore_radius,
    )
```

The invariant is real, not ceremonial. The blacklist holds goals that were
actually sent, and `keep_off_blacklist` compares a candidate cell's *goal* against
them. A cell's goal lies `goal_inset_m` from the cell toward the robot, so it
shifts by about that much as the robot moves. If `blacklist_radius <= goal_inset_m`,
a failed cell's neighbourhood can stop covering the goal it would get next tick,
and the explorer lets the failed cell back in too easily. The merge is the one
place both parameters meet, so the check lives there, and it raises at the first
tick.

At startup the node passes the algorithm's `tuning_cls` to
`declare_dataclass_params` (appendix X10), which declares each field, reads back
any launch or YAML override, and returns a filled-in instance.

## Programmer's guide

### Add a new tuning knob

Edit **one place** — the owning dataclass: `FrontierParams` for frontier-only
knobs, `ExploreParams` only for knobs the node itself reads for its own policy
(the ownership rule of chapter 4; an algorithm that also wants one declares its own):

```
lookahead_s: float = tuning_field(
    2.0, "Time horizon (s) for the predictive scorer",
    important=False, dynamic=True, min_value=0.0)
```

That is the whole change. The node declares it at startup, launch files and YAML
can override it by name, and the existing tests cover it, because they iterate
`fields()`. Pure code reads it as `ctx.tuning.<name>`.

Rules:

- Type must be plain `bool`, `int`, or `float`, and the default must match
  the annotation (`2.0` for `float`, never `2`).
- Metadata is mandatory — `tuning_field()` forces you to write the
  description; omitting it fails with a `KeyError` at startup, and the
  metadata-completeness test fails even if you bypass the helper.
- Add `min_value=0.0` whenever a negative value is meaningless; let ROS
  reject it for you.

### Tune an existing knob

- **Launch**: set it by name in the unit's params, or in a params YAML
  (chapter 11).
- **Inspect**: `ros2 param describe /explore_manager <name>` shows the
  `ros_description`; `ros2 param get` shows the live value.
- **Mid-run**: `ros2 param set` is accepted by ROS but has **no effect** —
  values are read once at construction. The `ros_dynamic` flags mark which
  knobs could safely be live-adjustable, but nothing makes them so.

## Observations and possible improvements

- **`ros_important` / `ros_dynamic` are write-only.** Nothing consumes them, so
  they are a small tax on every field. Generating a parameter table from them
  would make them pay.
