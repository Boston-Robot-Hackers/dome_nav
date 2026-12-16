---
version: "1.1"
generated: "2026-12-15"
covers:
  - dome_nav/ros_params.py
---

# Appendix — `ros_params.py`

The **ROS side** of the tuning dataclasses. The algorithms describe their knobs
with plain dataclass metadata; this module turns that into ROS parameters, so
the algorithms need no ROS import.

## Metadata to descriptor

Every field carries a description, and optionally a lower bound that ROS then
enforces.

```python
descriptor = ParameterDescriptor(
    description=field_def.metadata["ros_description"],
)
if "ros_min" in field_def.metadata:
    descriptor.floating_point_range = [FloatingPointRange(...)]
```

## Declare and read back

`declare_dataclass_params(node, params_cls)` walks `fields()`, declares each one,
reads it back so launch and YAML overrides apply, and builds the dataclass.

```mermaid
flowchart LR
    C["dataclass fields"] --> T{"bool/int/float with<br/>matching default?"}
    T -->|no| E["TypeError at startup"]
    T -->|yes| D["declare_parameter"] --> R["get_parameter"] --> I["instance"]
```

The type check is deliberate: ROS infers a parameter's type from the default, so
a `float` field with default `2` would silently become an integer parameter.

## Observations and possible improvements

- **Names share one flat namespace.** An algorithm field that repeats a shared
  param name would fail on the second declaration.
- **Startup only.** No parameter-event callback applies later changes.
