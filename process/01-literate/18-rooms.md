---
version: "1.0"
generated: "2026-12-15"
covers:
  - dome_nav/room_map.py
  - dome_nav/room_doors.py
  - dome_nav/room_builder.py
  - dome_nav/room_picture.py
---

# Rooms and Doors From a Saved Map: `room_map.py`, `room_doors.py`, `room_builder.py`, `room_picture.py`

## What these modules do

A saved SLAM map is a picture of walls. People think in rooms and doors. These four modules turn the first into the second: a YAML file listing each room's area and centre and each door's position and width, plus a picture to check it by.

They run offline, on a map that is already saved. The command-line tool is `tools/build_rooms.py` (appendix X15).

```mermaid
flowchart LR
    M[map.pgm + map.yaml] -->|load_saved_map| S[SavedMap]
    S -->|cleaned_floor| C[cleaned floor]
    C -->|find_doors| D[door cuts]
    S --> B[build_rooms]
    D --> B
    B -->|product_document| Y[rooms.yaml]
    Y --> P[draw_rooms]
    S --> P
    P --> G[rooms.png]
```

The central idea is to **find the doors, then get the rooms by cutting the floor at them**. Looking for rooms directly would need a definition of a room's shape. A door is simpler: it is a narrow place whose removal separates two large areas.

## `room_map.py`: the map, and a cleaned copy

`load_saved_map` reads the image and its YAML into boolean arrays. It flips the image so that **row 0 is the bottom of the map**. Map coordinates grow upwards and image rows grow downwards; flipping once, here, spares every later step from handling it.

Lidar maps have flaws that look like doors. A chair leg leaves a narrow gap beside it, and a pocket of unseen cells pinches the floor. `cleaned_floor` removes both:

- **`clutter_removed`** turns a small occupied group into floor if it is at most 0.3 m across and more than 70% of its border is free. A wall stub of the same size usually fails the border test, because unknown space lies behind it.
- **`holes_filled`** fills enclosed pockets of up to 0.15 m² that are mostly unknown, not occupied.
- Only the **largest connected piece** is kept.

The cleaned floor is used **only to find doors**. Areas are counted on the map's own free cells, so cleaning can't change a room's size.

## `room_doors.py`: finding doors

### A door is a cut that separates rooms

A *cut* is a straight line from wall to wall through a narrow place. It is a candidate door only if removing it leaves **exactly two parts of at least 4 m²** (`ROOM_MIN_M2`).

That test is what tells doors from furniture. The gap between a table and a wall is just as narrow as a door, but cutting it separates nothing, because the floor stays joined round the table's other side.

### Where to try cuts

Trying a cut at every cell would be slow and repetitive. `thinned` reduces the floor to its **skeleton**, the one-cell-wide line down the middle of every passage, using **Zhang–Suen thinning**. That algorithm peels cells off the edges in two alternating passes, and keeps any cell whose removal would break a connection.

Only skeleton cells of a plausible width are tried: between the robot's radius (0.17 m) and half the widest door (0.8 m) from the nearest wall. A distance transform gives that figure for every cell at once.

`cut_through` finds the line's direction by looking for the nearest wall cell, then walks both ways until it leaves the floor.

### One passage, one door

A doorway yields many cuts, one per skeleton cell along it, and each is a valid candidate. `passages` groups them by **what they separate**: two cuts whose sides differ by less than a room's area belong to the same passage.

```python
is_same_split = any(
    (side ^ reference_side).sum() < room_min_cells
    for side in candidate.sides
)
```

The `^` is the exclusive-or of two masks, so its sum counts the cells on which the two splits disagree. Both of the candidate's sides are tried, because which side comes first is arbitrary.

Each passage then gives one door, its **narrowest cut**. Every cut is tried, not only the locally narrowest ones, so the door lands in the same place on different maps of the same floor.

### The known gap

**Two doors joining the same two rooms are not found.** Cutting either one leaves the floor joined through the other, so neither cut separates anything. The two rooms are then reported as one.

## `room_builder.py`: from cuts to a product

`build_rooms` cuts the map's own free floor at every door and labels the connected parts. Each part of at least 4 m² is a room, largest first: `R1`, `R2` and so on. Smaller parts belong to no room. If no part is that large, the largest one counts as a room, so even a tiny map has one.

A door *joins* the rooms that have cells within 3 cells of its cut.

**The file can be checked.** It stores both ends of every door, so anyone can repeat the cut on the saved map and get the same areas. A test does exactly that (`test_areas_in_the_file_can_be_recomputed_from_the_file`).

### Centroids that fall outside

A room is located by its centroid, the mean position of its cells. In an L-shaped room that point can lie in another room, or in a wall. `is_centroid_in_room` records whether the free cell nearest the centroid belongs to the room, and the command-line tool warns when it doesn't.

Ids hold **within one map only**. Rooms are numbered by size and doors by position, so mapping the same floor again can renumber them.

## `room_picture.py`: a picture that can't disagree

`draw_rooms` takes the saved map and the **document**, not the builder's internal results. It repeats the cut from the door ends in the file and tints the part round each centroid.

So the picture shows what the file says. It can also be redrawn after the file is edited by hand, which makes it a check on the edit.

Each room gets a tint, its id and its area. Each door gets its line, id and width. A 1 m bar and the map's origin complete the picture. The tints repeat after four rooms, so in a larger map two rooms can share a colour.

## Observations

- **Two doors between the same rooms hide both.** Trying pairs of cuts when a single one doesn't separate the floor would find them, at a quadratic cost that is bearable offline.
- **The centroid warning doesn't reach the file.** `product_document` leaves out `is_centroid_in_room`, so a program reading the YAML can't tell that a centroid is unreliable. A point certain to be inside the room, such as its cell farthest from any wall, would avoid the problem.
- **Closed doors are walls.** The map shows the floor as it was when mapped, so a door that was shut doesn't appear, and the room behind it may be missing.
- **`splitting_cuts` labels the whole floor once per skeleton cell.** That is fine for a house. On a large building, testing one cell in three first would cut the time.
