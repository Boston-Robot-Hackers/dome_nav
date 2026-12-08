# TF48 results

## TF48.2 — Settle where a passage is cut

### Method (2026-12-08)

Scratch script `scratchpad/room_probe/tf482_options.py`; pictures in
`scratchpad/room_probe/tf482/` (`sheet.png` has all six maps).

The earlier probe tried only the *local minima* of clearance along the
skeleton, narrowest first, and kept the first one that split the floor. This
script instead finds **every** wall-to-wall cut, at every second skeleton
cell with clearance up to 0.75 m, that is at most 1.6 m wide and splits the
floor into two parts of 4 m² or more. Cuts whose splits differ by less than
4 m² of floor belong to one *passage*. Three rules then choose among a
passage's cuts:

- **A, the narrowest cut** of the passage.
- **B, the passage goes to the larger room:** the end cut on the side of the
  smaller room, the rooms measured without the passage.
- **C, the passage is a piece of its own:** both end cuts.

### What was found

Every map with a door has **one passage of 17 to 30 splitting cuts, 1.03 to
1.58 m wide, with 2.2 to 3.2 m² of floor between its end cuts.** `base1`
(smeared) has no splitting cut.

Areas in m², upper room / lower room (/ passage):

| Map | Cuts | A narrowest | A cut width | B larger room | C own piece |
|---|---|---|---|---|---|
| `base2` | 24 | 23.1 / 21.7 | 1.05 m | 25.3 / 19.4 | 22.3 / 19.4 / 3.0 |
| `base3` | 28 | 22.7 / 21.4 | 1.07 m | 25.4 / 18.7 | 22.3 / 18.7 / 3.1 |
| `base4` | 25 | 22.7 / 19.2 | 1.06 m | 25.1 / 16.8 | 22.0 / 16.8 / 3.1 |
| `fri01` | 30 | 23.2 / 18.5 | 1.06 m | 25.5 / 16.3 | 22.4 / 16.3 / 3.1 |
| `thu08` | 17 | 22.9 / 18.6 | 1.03 m | 24.6 / 16.9 | 22.5 / 16.9 / 2.1 |
| `thu11` | 23 | 22.7 / 18.4 | 1.05 m | 24.9 / 16.2 | 22.0 / 16.2 / 2.9 |

- **Rule A lands at the same end on all six maps**, the upper end of the
  passage, with a width of 1.03 to 1.07 m. The upper room comes out at 22.7
  to 23.2 m² on every map. `base2` no longer differs.
- **`base2`'s flip was the search, not the map.** The narrowest cut was not
  among the local minima the earlier probe tried, so which end won depended
  on the order of near-equal candidates.
- **The lower room's area varies by 3 m² between maps under every rule**
  (18.4 to 21.7 m² under A). That is how much of the lower room each run
  mapped, not the cut.
- **The lower end of the passage is not a clean line.** Its end cut is 1.32
  to 1.50 m wide and slants differently from map to map, because the
  passage opens into the lower room through a notch. So B and C depend on a
  less repeatable cut than A does; `thu08`'s passage is 2.1 m² against 2.9
  to 3.1 m² elsewhere.
- **B's "larger room" is steady here** (the upper room on all six), but
  only because the two rooms differ by more than the passage. On a floor
  with two near-equal rooms it would flip.

### Chosen by the user 2026-12-08: rule A

**Rule A, with the search changed to all splitting cuts.** It is the only
one that gives the same door on all six maps, it matches the agreed output
(one door, two rooms), and its door is the place a person would point to.
Rule C says something true, that the passage is neither room, but it needs a
third kind of thing in the file and rests on the unsteady lower cut.

The task's test is met by A: `base2`'s cut is at the same end as the other
five.

## TF48.3 — Door and room modules

**Built 2026-12-08:** `room_map.py` (load, clean), `room_doors.py` (cuts,
passages, the narrowest cut), `room_builder.py` (rooms, the file's content).

- **`networkx` is not needed.** The probe built a graph of the skeleton to
  walk its branches. With rule A every narrow skeleton cell is tried, so the
  graph and its pruning are gone. New declared dependencies: `python3-numpy`,
  `python3-opencv`, `python3-yaml`.
- **Areas are counted on the map's own free cells**, cut at the doors, so
  they can be recomputed from the file (the first of TF48.1's two points).
  On `base3`: 22.6 and 20.8 m², against the probe's 22.5 and 21.5.
- **A centroid outside its room is checked and reported** by the command
  (the second point). None of the saved maps has one.
- **A map too small for a room-sized part still has one room**, its largest
  part. Without that, six small maps came out with no room at all.
- **The whole build takes about 0.5 s a map on the Pi.**

## TF48.5 — Record the known limits

### Every saved map with a `.pgm` (2026-12-08)

Pictures and files: `scratchpad/room_probe/tf485/`. Nothing was written
beside the saved maps.

| Map | Free m² | Rooms m² | Door widths m |
|---|---|---|---|
| `base1` | 47.3 | 23.4, 20.7 | 1.51 |
| `base2` | 45.2 | 22.8, 21.1 | 1.05 |
| `base3` | 43.8 | 22.6, 20.8 | 1.06 |
| `base4` | 44.4 | 22.4, 18.6 | 1.04 |
| `f11b` | 42.6 | 19.1, 18.5, 4.0 | 1.50, 1.06 |
| `f11c` | 44.2 | 23.0, 19.8 | 1.02 |
| `f11d` | 42.2 | 22.8, 18.9 | 1.06 |
| `f11e` | 42.3 | 23.0, 18.8 | 1.07 |
| `fri01` | 41.2 | 22.7, 18.1 | 1.06 |
| `thu08` | 41.3 | 22.5, 18.2 | 1.03 |
| `thu11` | 40.8 | 22.4, 18.0 | 1.05 |
| `kitchen` | 39.3 | 22.9, 8.6, 7.0 | 1.05, 1.56 |

`f11`, `f11f`, `survey1`, `survey2`, `test1` and `tue01` are maps of 3 to
5 m² and come out as one room with no door. `f112` has no `.pgm`.

- **The same door on ten maps of this floor:** 1.02 to 1.07 m wide, with
  the upper room at 22.4 to 23.0 m².
- **`base1` is no longer the example of "no door found".** The smeared map
  now splits at the right place, but by a single cut 1.51 m wide, close to
  the 1.6 m limit. A little more smear and it would find nothing. It is the
  example of *a smeared map gives a wider door*.
- **Two results were put to the user:** `kitchen`'s second door (1.56 m,
  cutting off a 7.0 m² part) and `f11b`'s extra door (1.50 m, cutting off a
  part of exactly 4.0 m²). Both sit at the limits, so either limit moved a
  little would remove them. **The user confirmed both are real doors (2026-12-08).**

### Two doors between the same two rooms

A drawn floor of two 3 m rooms joined by two 0.8 m openings gives **no door
and one room**: neither cut splits the floor alone. Kept as a test
(`test_two_doors_between_the_same_rooms_read_as_one_room`), so a change to
this limit is noticed.

**Decided by the user 2026-12-08: both limits stay as they are.** No
follow-on issue and no caution in the command.

## TF48.6 — Write the tests

**Result 2026-12-08:** 14 tests in `test/test_room_builder.py`; the suite is
523 passed, 5 `manual` deselected.

**Decided here: the real maps are not kept as fixtures.** The tests draw
their floors (two rooms and a doorway, a table beside it, a chair leg in
it, a passage with a neck, one open room, two doors), which say what is
being checked and keep 600 KB of maps out of the repo. The ten real maps
are the table above, redone by hand when the rule changes.

## First real `.rooms.yaml` files

**Result 2026-12-08:** `python3 tools/build_rooms.py <map>` run on eight
saved maps in `~/.dome/slam_maps/`. Each now has a `.rooms.yaml` and
`.rooms.png` beside it.

| Map | Rooms | Doors |
|---|---|---|
| `fri01` | 2 | 1 (1.06 m) |
| `thu11` | 2 | 1 |
| `kitchen` | 3 | 2 (1.05 m, 1.56 m) |
| `survey1` | 1 | 0 |
| `survey2` | 1 | 0 |
| `base2`, `base3`, `base4` | 2 each | 1 each |

**Checked by the user 2026-12-08: the pictures are correct,** including
`kitchen` D2, the one-room result of `survey1` and `survey2`, and `thu11`.
This is the first evidence of the builder on real maps beyond the ten
probe maps.
