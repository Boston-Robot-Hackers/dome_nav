---
version: "1.0"
generated: "2026-12-15"
covers:
  - dome_nav/floor_clutter.py
  - dome_nav/floor_clutter_node.py
---

# Flat Things on the Floor: `floor_clutter.py` and `floor_clutter_node.py`

## What these modules do

A sock or a cable is too flat for the lidar, and too flat for the depth camera's 4 cm limit (chapter 14). These modules look for such things in the **colour image**: whatever doesn't look like open floor is *clutter*, and the costmap marks it.

`floor_clutter.py` holds the rule, with no ROS in it. `floor_clutter_node.py` feeds it images and publishes the result. The unit that starts the node is optional.

**Nothing is recognised by name, and no picture of a clean floor is stored.** Either would tie the rule to known rooms or objects. Instead it relies on what floors have in common: open floor is a large, even region.

```mermaid
flowchart LR
    I[colour image] --> F[block_features<br/>colour + texture per block]
    F --> R[region_labels<br/>join alike neighbours]
    R --> C[is_clean_region<br/>large, wide, thick, at a side]
    C --> B[is_boundary<br/>forgive carpet edges]
    B --> S[without_small_groups<br/>drop specks]
    S --> M[clutter blocks]
    M --> P[floor points<br/>marks + clear]
```

## The rule

### Blocks, not pixels

The floor part of the image is cut into 8 × 8 pixel blocks. Each block has four numbers: its mean colour in **Lab** (lightness, plus two colour axes) and its **texture**, the mean gradient of the lightness.

Lab is used because it separates lightness from colour. Light changes a lot across a floor and colour doesn't, so the rule can allow a lightness step of 10 but a colour step of only 4.

The averaging is one numpy reshape, with no loop over blocks:

```python
whole_blocks = pixels[: rows * block_px, : columns * block_px]
return whole_blocks.reshape(rows, block_px, columns, block_px, 4).mean((1, 3))
```

### Regions: joining neighbours that look alike

Two neighbouring blocks belong together if their lightness, colour and texture are close (`is_alike`). Joining only *neighbours* matters: a floor that darkens slowly with distance stays one region, though its near and far ends differ a lot.

That is connected components on a graph, where the links are "alike" and not just "touching". OpenCV's `connectedComponents` knows only touching pixels, so `region_labels` draws the graph as an image of twice the size:

```python
linked = np.zeros((2 * rows - 1, 2 * columns - 1), dtype=np.uint8)
linked[::2, ::2] = 1
linked[::2, 1::2] = is_alike(features[:, :-1], features[:, 1:], rule)
linked[1::2, ::2] = is_alike(features[:-1], features[1:], rule)
_, labels = cv2.connectedComponents(linked, connectivity=4)
return labels[::2, ::2]
```

Blocks sit on the even cells, and the links between them on the odd cells. Two blocks connect only if the cell between them is set.

### Which regions are open floor

A region is *clean* if it passes all four tests in `is_clean_region`:

- **It touches the left or right edge of the picture.** Floor runs out of view; an object usually doesn't.
- **It covers at least 4% of the blocks.**
- **It spans at least 40% of the width.**
- **It is at least 3 blocks thick somewhere.** Thickness is the peak of a distance transform, so a long thin strip fails however large it is.

The side test and the thickness test stop a shoe seen close up from counting as a floor of its own. At that distance it can span the width.

### Two exceptions

- **A boundary between two floors is not clutter.** Where a carpet meets wood, the blocks along the edge match neither. `is_boundary` forgives a block if two clean regions of clearly different colour lie within 3 blocks of it. Colours are compared near the block only, because one floor changes colour with distance.
- **Specks are noise.** `without_small_groups` drops groups of fewer than 5 touching blocks.

## From blocks to floor points

The costmap needs positions in metres, but a colour image has no depth. The trick is to **assume the floor is flat**: a ray through a pixel meets the floor at exactly one point, which follows from the camera's height and tilt.

```python
def depths_to_floor_m(floor_rays: np.ndarray, camera_height_m: float) -> np.ndarray:
    return -camera_height_m / floor_rays[..., 2]
```

This is *inverse perspective mapping*. `floor_zone` works it out once, for the centre of every block, because the camera is fixed to the robot. It also decides which rows are judged: those that see floor within `max_range_m` (0.7 m by default). If too few rows remain to judge, it raises `ValueError`.

The assumption suits flat things: a sock lies on the floor, so its position comes out right. A tall object is placed too far away, where the ray through it would meet the floor behind it.

## Clearing without erasing

The node publishes two clouds for every judged image, even when they are empty:

- **`marks`**: one point per clutter block.
- **`clear`**: one point per clean block that has *no clutter nearer to the robot* in its column.

The second condition is needed because the costmap clears along the whole ray to a point. A clean block *behind* a sock would erase the sock's mark. `clear_blocks` finds the safe blocks with a running AND, starting from the nearest row:

```python
return np.logical_and.accumulate(~is_clutter[::-1], axis=0)[::-1]
```

In the Nav2 config these clouds feed a costmap layer of their own, `clutter_layer`. The lidar and the depth camera both see over a sock, so in a shared layer they would clear its mark.

## The node

- **Rate limit.** At most `max_rate_hz` (4) images are judged per second; the rest are dropped on arrival.
- **Start-up.** Until the camera info and the camera's pose are known, images are dropped with a warning.
- **Wrong size.** An image that can't be decoded, or doesn't match the camera info, raises `ValueError`. Silently judging it would put marks in the wrong places.
- **Overlay.** `overlay/compressed` shows the image with clutter in red and a green line at the far limit. It is drawn only while something subscribes, so it costs nothing otherwise.

Only `max_range_m`, `max_rate_hz`, `floor_frame` and `min_clutter_blocks` are ROS parameters. The other thresholds are the defaults of `ClutterRule`, tuned on the robot's own floors.

## Observations

- **The rule has no unit tests.** Every function in `floor_clutter.py` is pure, so small drawn images (a plain floor, a floor with a strip, two floors meeting) would cover it cheaply.
- **The thresholds fit the floors they were tuned on.** A strongly patterned rug may split into many small regions and be marked as clutter everywhere. Nothing reports that the whole view was judged clutter, which would be a useful warning sign.
- **`rotation_matrix` exists twice**, here and in `depth_filter.py`, with the same formula. This module already imports `CameraModel` from there, so it could import this too.
- **The pose is read once.** If the robot tips on a rug edge, the block positions are wrong until it is level again.
