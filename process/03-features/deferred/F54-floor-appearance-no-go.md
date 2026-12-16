# F54 — No-go zones from the floor's appearance

**Priority**: Medium

**Date Created:** 2026-12-10

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: Mark the floor just ahead of the robot as no-go when it
does not look like open floor, without knowing what is there or how tall it
is. This is for flat things depth cannot see: a sock, a cable, a threshold
strip (spec, *Floor hazards*).

## The idea

- **Look at the colour image, not the depth.** F37 covers things 4 cm and
  taller; this covers what is flatter than that.
- **Free means "looks like floor the robot has already driven over".** A
  plain test for uniformity would fail on wood grain, tile joints and
  patterned rugs.
- **A patch that differs is a hazard** if it is small or irregular.
- **A carpet edge is not a hazard:** a straight boundary with one surface on
  one side and a different, large, even surface on the other. The robot may
  cross it.
- **A thin straight line with the same floor on both sides is a hazard**
  (a cable across a doorway, a threshold strip).

## Scope

- The zone judged is what the camera sees of the floor: from about 0.44 m
  ahead to roughly 1 m (measured in TF37.0; the far limit is to be set).
- Output is a costmap source, alongside F37's, in the local costmap. A mark
  must outlast the object leaving the bottom of the image, as F37's does.
- Nav2 must still run with this source absent.

## Not in scope

- Naming the object. Open-ended object discovery (dome2
  `design-object-discovery.md`) may later do that.
- Treating carpet differently once on it (spec open decision 7).
- The rear and the first 0.44 m, where the camera is blind.

## Known risks

- **Light.** A small hard shadow or a reflection reads as clutter and stops
  the robot for nothing. A sun patch reads as a carpet edge, which is
  harmless.
- **Camera exposure** changing between "floor already driven" and "floor
  ahead".
- **Busy floors** (a patterned rug) may never match themselves.

## Open decisions

1. **Where the image work runs.** The spec says dome_nav does not run a
   detector. If this goes in dome_vision, the feature spans two repos and
   belongs in dome2. Decide after TF54.1, when the method is known.
2. **Behaviour at a hazard:** steer around (costmap only), or also stop.

## Taken over from F37 (user, 2026-12-14)

**The rug edge as the depth camera sees it.** F37's depth marks (`LOW=1`) still mark
a rug's edge, in the `low5` replay. It tops out near 5 cm, like a can on its side,
so no height limit separates the two. F37 closes without solving it. Any answer
here has to cover both sources: the colour image and the depth marks.

## How to Demo

**Setup**: base, dome_vision, and Nav2 running on the robot; a sock and a
cable on the floor; a carpet or mat edge.

**Steps**:
1. Put the sock 0.7 m ahead of the robot on bare floor.
2. Replace it with a cable lying across the robot's path.
3. Point the robot at the carpet edge with nothing on it.

**Expected output**: the local costmap marks the sock and the cable and
keeps the mark as the robot approaches; nothing is marked at the carpet
edge or on bare floor.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.

## Deferred (user, 2026-12-15)

**The colour method gives too many false positives.** On the real camera
(2026-12-12, `results/TF54-results.md`) it marked white tape across the floor
and the carpet beyond it, so Nav2 got stuck; a rug blocked the robot; and a
black shoe filling the view was taken for floor while the carpet beside it
was marked. The proposed fix (mark only small or thin things surrounded by
floor) was not tried.

**The code stays in place, off by default:** `floor_clutter`, `clutter_layer`
and `dm explore CLUTTER=1`. Removing it is a separate chore, if wanted.

**The rug edge** that F37 handed over is not solved here either; F37 records
it as a known limitation.
