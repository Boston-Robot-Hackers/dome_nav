"""TF49.1 candidate pictures: frontier cleanup on saved maps, over a grid of
near-obstacle distances and pocket sizes. Same cleanup steps as
scratchpad/frontier_cleanup_trial.py (fill pockets, drop near-obstacle cells,
keep the largest free component), read from the saved trinary .pgm maps.

Usage: python3 cleanup_sheets.py <out_dir> <map.pgm>...
Writes <name>_sheet.png per map and prints a JSON summary line per map.
"""

import json
import sys
from pathlib import Path

import cv2
import numpy as np

K4 = np.array([[0, 1, 0], [1, 0, 1], [0, 1, 0]], np.uint8)
RES_M = 0.05
MIN_CLUSTER_CELLS = 10
DISTANCES_M = (0.0, 0.05, 0.10, 0.15, 0.20)
POCKET_CELLS = (0, 30, 60, 120)
SCALE = 3
PGM_FREE, PGM_OCCUPIED = 254, 0


def load_pgm(path: Path) -> np.ndarray:
    """Trinary pgm -> grid with 0 free, 100 occupied, -1 unknown (rows top-down)."""
    img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    grid = np.full(img.shape, -1, np.int8)
    grid[img == PGM_FREE] = 0
    grid[img == PGM_OCCUPIED] = 100
    return grid


def frontier(grid):
    return (grid == 0) & (cv2.dilate((grid == -1).astype(np.uint8), K4) > 0)


def fill_pockets(grid, max_cells):
    grid = grid.copy()
    if max_cells <= 0:
        return grid
    n, lab, st, _ = cv2.connectedComponentsWithStats(
        (grid == -1).astype(np.uint8), connectivity=4
    )
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] <= max_cells:
            grid[lab == i] = 0
    return grid


def drop_near_obstacle(grid, front, radius_m):
    if radius_m <= 0:
        return front
    dist_m = cv2.distanceTransform((grid <= 0).astype(np.uint8), cv2.DIST_L2, 5)
    return front & (dist_m * RES_M > radius_m)


def keep_reachable(grid, front):
    # Stand-in for "reachable from the robot": the largest free component.
    _n, lab, st, _ = cv2.connectedComponentsWithStats(
        (grid == 0).astype(np.uint8), connectivity=4
    )
    return front & (lab == 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA])))


def big_clusters(front):
    n, lab, st, _ = cv2.connectedComponentsWithStats(
        front.astype(np.uint8), connectivity=8
    )
    keep = [i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= MIN_CLUSTER_CELLS]
    return len(keep), np.isin(lab, keep)


def cleaned(grid, radius_m, pocket_cells):
    filled = fill_pockets(grid, pocket_cells)
    front = drop_near_obstacle(filled, frontier(filled), radius_m)
    return keep_reachable(filled, front)


def panel(grid, raw_mask, kept_mask, label):
    img = np.full(grid.shape + (3,), 128, np.uint8)
    img[grid == 0] = 255
    img[grid > 0] = 0
    img[raw_mask & ~kept_mask] = (0, 170, 255)  # orange: removed
    img[kept_mask] = (0, 0, 255)  # red: kept
    img = cv2.resize(img, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_NEAREST)
    img = cv2.copyMakeBorder(img, 22, 4, 4, 4, cv2.BORDER_CONSTANT, value=(40, 40, 40))
    cv2.putText(img, label, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return img


def sheet(grid):
    raw_n, raw_mask = big_clusters(frontier(grid))
    counts = {}
    rows = []
    for radius_m in DISTANCES_M:
        cells = []
        for pocket in POCKET_CELLS:
            n, mask = big_clusters(cleaned(grid, radius_m, pocket))
            counts[f"{radius_m:.2f}m/{pocket}"] = n
            cells.append(
                panel(grid, raw_mask, mask, f"d={radius_m:.2f} p={pocket} n={n}")
            )
        rows.append(np.hstack(cells))
    return raw_n, counts, np.vstack(rows)


def main():
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)
    for pgm in sys.argv[2:]:
        path = Path(pgm)
        grid = load_pgm(path)
        raw_n, counts, img = sheet(grid)
        cv2.imwrite(str(out_dir / f"{path.stem}_sheet.png"), img)
        print(
            json.dumps({"map": path.stem, "shape": grid.shape, "raw": raw_n, **counts})
        )


if __name__ == "__main__":
    main()
