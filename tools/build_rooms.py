#!/usr/bin/env python3
# build_rooms.py — write the rooms-and-doors file and picture of a saved map (F48)
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-12-08
# Updated: 2026-12-17
# Open Source Under MIT license
#
# Usage:
#   python3 tools/build_rooms.py <map_name> [--maps-dir DIR] [--out-dir DIR]
"""Find the doors and rooms of a saved map; write `<map>.rooms.yaml` and `.rooms.png`.

The saved map's own files are only read. Both products go beside it unless
--out-dir is given.
"""

import argparse
import datetime
import os
import sys
from pathlib import Path

import cv2
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from dome_common.files import dome_home

from dome_nav.room_builder import build_rooms, product_document
from dome_nav.room_map import load_saved_map
from dome_nav.room_picture import draw_rooms


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_name", help="name of a saved map, without extension")
    parser.add_argument("--maps-dir", type=Path, default=dome_home() / "slam_maps")
    parser.add_argument("--out-dir", type=Path, help="default: the maps directory")
    args = parser.parse_args()
    out_dir = args.out_dir or args.maps_dir
    try:
        saved = load_saved_map(args.maps_dir, args.map_name)
    except FileNotFoundError as error:
        sys.exit(f"Map {args.map_name} cannot be built: {error}")
    product = build_rooms(saved)
    today = datetime.datetime.now().astimezone().date()
    document = product_document(product, today.isoformat())
    yaml_path = out_dir / f"{args.map_name}.rooms.yaml"
    yaml_path.write_text(yaml.safe_dump(document, sort_keys=False))
    picture_path = out_dir / f"{args.map_name}.rooms.png"
    cv2.imwrite(str(picture_path), draw_rooms(saved, document))
    print(f"{args.map_name}: {len(product.rooms)} rooms, {len(product.doors)} doors")
    if not product.doors:
        print("No door found: the floor is one room, or its walls are not clean.")
    for room in product.rooms:
        if not room.is_centroid_in_room:
            print(f"Warning: the centroid of {room.room_id} lies outside the room.")
    print(f"Wrote {yaml_path} and {picture_path}")


if __name__ == "__main__":
    main()
