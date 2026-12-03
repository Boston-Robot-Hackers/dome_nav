#!/usr/bin/env python3
# nav2_params_vs_upstream — diff our Nav2 config files against upstream's sample
# Author: Pito Salas
# Version: 1
# Created: 2026-12-02
# Updated: 2026-12-02
# Open Source Under MIT license
"""List how config/nav2_params_*.yaml differ from the installed Nav2 sample.

`count` prints, per file, how many parameters match, differ, are added or are
absent. A node name (e.g. `controller_server`) prints one row per parameter
that differs in any file: upstream's value, then each file's value, `=` where
it matches upstream and `·` where the parameter is absent.
"""

import json
import sys
from pathlib import Path

import yaml

UPSTREAM = Path("/opt/ros/kilted/share/nav2_bringup/params/nav2_params.yaml")
CONFIG_DIR = Path(__file__).resolve().parent.parent / "config"
FILES = [
    "explore_real",
    "explore_real_mini",
    "explore_sim",
    "real",
    "localization_real",
]
ABSENT = "·"


def flatten(tree: dict, prefix: str = "") -> dict:
    """Nested YAML to dotted keys, dropping the ros__parameters level."""
    flat = {}
    for key, value in tree.items():
        if key == "ros__parameters":
            flat.update(flatten(value, prefix))
            continue
        dotted = f"{prefix}.{key}" if prefix else str(key)
        if isinstance(value, dict):
            flat.update(flatten(value, dotted))
        else:
            flat[dotted] = value
    return flat


def is_same(ours, theirs) -> bool:
    if isinstance(ours, bool) or isinstance(theirs, bool):
        return ours == theirs
    try:
        return float(ours) == float(theirs)
    except (TypeError, ValueError):
        return str(ours).strip("'\" ") == str(theirs).strip("'\" ")


def shorten(value) -> str:
    text = value if isinstance(value, str) else json.dumps(value)
    return text if len(text) <= 26 else text[:23] + "..."


def print_counts(upstream: dict, configs: dict) -> None:
    for name, config in configs.items():
        changed = [
            k for k in config if k in upstream and not is_same(config[k], upstream[k])
        ]
        added = [k for k in config if k not in upstream]
        absent = [k for k in upstream if k not in config]
        same = len(config) - len(changed) - len(added)
        print(
            f"{name:<20} same {same} | changed {len(changed)} | "
            f"added {len(added)} | absent {len(absent)}"
        )


def print_node(node: str, upstream: dict, configs: dict) -> None:
    keys = sorted(set(upstream).union(*configs.values()))
    for key in keys:
        if not key.startswith(node + "."):
            continue
        theirs = upstream.get(key, ABSENT)
        cells = []
        for config in configs.values():
            ours = config.get(key, ABSENT)
            is_match = ABSENT not in (ours, theirs) and is_same(ours, theirs)
            cells.append("=" if is_match else shorten(ours))
        if all(cell == "=" for cell in cells):
            continue
        row = " | ".join(f"{cell:<12}" for cell in cells)
        print(f"{key[len(node) + 1 :][:62]:<62} up={shorten(theirs):<14} | {row}")


def main() -> None:
    upstream = flatten(yaml.safe_load(UPSTREAM.read_text()))
    configs = {
        name: flatten(
            yaml.safe_load((CONFIG_DIR / f"nav2_params_{name}.yaml").read_text())
        )
        for name in FILES
    }
    if sys.argv[1] == "count":
        print(f"upstream: {len(upstream)} parameters")
        print_counts(upstream, configs)
    else:
        print_node(sys.argv[1], upstream, configs)


if __name__ == "__main__":
    main()
