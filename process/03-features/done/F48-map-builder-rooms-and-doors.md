# F48 — Map builder: rooms and doors from a finished map

**Priority**: High

**Date Created:** 2026-12-08

**Done:** yes

**Tasks File Created:** yes

**Tests Written:** yes

**Test Passing:** yes

**Description**: The first piece of the *hierarchical map*
(`process/02-doc/design-survey.md`, layer 3). Given a saved map, find its
doors and rooms and write them to a file beside the map, with a picture.

It runs offline, on a finished map. It adds no node and no ROS interface
(spec, *Map products*).

## The rule

- **A door** is a narrow place whose wall-to-wall cut splits the free floor
  into two parts of at least 4 m² each.
- **A room** is a part of the free floor left when every door is cut.
- **A gap between furniture is not a door**, because the floor stays joined
  round the furniture. This is what the first probe got wrong: it took any
  narrow place that widens on both sides, and gave four different answers on
  four maps of one floor.

## What the probe showed (2026-12-08)

Scratch code: `scratchpad/room_probe/rooms_cut.py`. Seven saved maps of the
same floor; the user confirmed the split is the real one.

| Map | Door width | Rooms |
|---|---|---|
| `fri01` | 1.14 m | 23.7, 18.1 m² |
| `base2` | 1.45 m | 23.8, 21.0 m² |
| `base3` | 1.12 m | 22.5, 21.5 m² |
| `base4` | 1.10 m | 22.6, 19.3 m² |
| `thu08` | 1.06 m | 22.8, 18.7 m² |
| `thu11` | 1.10 m | 22.8, 18.3 m² |
| `base1` | none found | 45.6 m², one room |

Wider limits (cut up to 2.2 m, neck up to 2 m) found the same doors.

## The output, agreed 2026-12-08 (TF48.1)

Prototype: `scratchpad/room_probe/tf481/base3.rooms.yaml` and `.png`, made
by `tf481_proto.py` and redrawn by `tf481_regen.py`.

- **Two files beside the saved map:** `<map>.rooms.yaml` and
  `<map>.rooms.png` in `~/.dome/slam_maps/`. The map's own files are never
  changed.
- **YAML**, all positions in metres in the map frame.
- **A room:** `id`, `area_m2`, `centroid`, `doors`. **A room is designated
  by its centroid.** Ids (`R1` the largest) hold within one map only;
  matching rooms between maps is left for later.
- **A door:** `id`, `width_m`, `centre`, `ends` (the two ends of its cut),
  `joins`.
- **No outline in the file. The picture carries the shape**, and it can be
  redrawn from the saved map and the file alone: cut the free floor at each
  door's `ends`; the floor around each `centroid` is that room. Checked on
  six maps.
- **The picture:** rooms tinted, id and area at the centroid, each door's cut
  with its id and width, a 1 m bar, the map origin.

Two things found while making it, **both settled in TF48.3 (2026-12-08):
the file carries the recomputable area, and the command reports a centroid
that lies outside its room.** As first written:

- **Which area goes in the file.** The probe counts the cleaned floor
  (clutter erased, small holes filled); redrawing from the file counts raw
  free cells and gives 0.3 to 0.6 m² less. The file should carry the figure
  that can be recomputed from it.
- **A centroid can fall outside its own room** (a C-shaped room). The
  redraw takes the free cell nearest the centroid, which is right on these
  maps; the builder must check it and say so when it is not.

## Open questions

**All closed 2026-12-08.** The two limits below stay as they are, by the
user's decision (`TF48-results.md`, TF48.5); a smeared map now gives a wider
door rather than none. As first written:

- **A passage has two ends.** The neck on this floor is a short passage. The
  cut lands at its lower end in `base2` and its upper end elsewhere, so about
  2 m² changes rooms. Options: always the narrowest cut; the cut nearest the
  smaller room; or the passage as a piece of its own.
  **Tried on six maps 2026-12-08 (TF48.2, `TF48-results.md`): the narrowest
  of *all* the cuts that split the floor lands at the same end on every map,
  `base2` included.** The flip came from trying only some cuts. **Chosen
  by the user 2026-12-08: rule A, the narrowest cut**, searched among all
  the splitting cuts of a passage. The passage's floor goes to the room on
  its side of that cut.
- **Two doors between the same two rooms** read as one room. No map here has
  that case.
- **A smeared map finds no door** (`base1`, doubled walls). Report it as "no
  door found", or try to clean the map first?

## Out of scope

- Obstacles, the depth layer and "floor checked" (later builder features).
- Doors too narrow to enter and the *not entered* list (F47, deferred).
- Naming rooms (dome_semantic).
- Running during exploration, or on the robot.

## How to Demo

**Setup**: a saved map with a `.pgm` and `.yaml` in `~/.dome/slam_maps/`
(`base3` is the reference). No robot and no ROS nodes running.

**Steps**:
1. Run the builder command on `base3` (the command is named in TF48.4).
2. Open the rooms file and the picture it writes.
3. Run it on `fri01`, `base2`, `base4`, `thu08` and `thu11`.

**Expected output**: for `base3`, one door about 1.1 m wide at the neck and
two rooms of about 22 m² each. The other five maps give the same two rooms
within a few m². `base1` reports no door, and says so plainly.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
