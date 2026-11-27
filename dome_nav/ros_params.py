#!/usr/bin/env python3
# ros_params.py — declare tuning dataclasses as ROS parameters (ROS side of F39)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-26
# Updated: 2026-11-26
# Open Source Under MIT license

from dataclasses import fields

from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor

# ROS infers the parameter type from the default's Python type, so the allowed
# field types are pinned deliberately rather than inferred from whatever lands
# in the dataclass.
DECLARABLE_TYPES = (bool, int, float)


def ros_descriptor_for(field_def) -> ParameterDescriptor:
    descriptor = ParameterDescriptor(
        description=field_def.metadata["ros_description"],
    )
    if "ros_min" in field_def.metadata:
        descriptor.floating_point_range = [
            FloatingPointRange(
                from_value=float(field_def.metadata["ros_min"]),
                to_value=float("inf"),
                step=0.0,
            )
        ]
    return descriptor


def declare_dataclass_params(node, params_cls):
    """Declare every field of a tuning dataclass as a ROS param and read it back.

    Each field must be a plain bool/int/float whose default matches its
    annotation and must carry the tuning_field() metadata; violations raise
    loudly at startup rather than declaring a mistyped param.
    """
    values = {}
    for field_def in fields(params_cls):
        is_declarable = field_def.type in DECLARABLE_TYPES and isinstance(
            field_def.default, field_def.type
        )
        if not is_declarable:
            raise TypeError(
                f"{params_cls.__name__}.{field_def.name}: only plain "
                f"bool/int/float fields with matching defaults are "
                f"declarable, got {field_def.type!r}"
            )
        node.declare_parameter(
            field_def.name,
            field_def.default,
            ros_descriptor_for(field_def),
        )
        values[field_def.name] = node.get_parameter(field_def.name).value
    return params_cls(**values)
