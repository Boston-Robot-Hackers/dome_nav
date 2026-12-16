# TF54 Tasks for Feature F54 — no-go zones from the floor's appearance

**Date Created:** 2026-12-10

The first two steps are done by hand on captured images. Nothing is designed
or built until the user has seen the pictures from TF54.1 and said the
method is settled.

## Status

| Step | Title | Status |
|---|---|---|
| TF54.0 | Capture a set of floor images | done 2026-12-11: carpet, hardwood, rugs and objects; no tile, sun patch or plain mat. Frames lost in a reboot |
| TF54.1 | Try the comparison by hand, show the pictures | done 2026-12-11: the user drove with it live and said it is worth proceeding |
| TF54.2 | Decide the method and where it runs | done 2026-12-11: approved by the user |
| TF54.3 | Build the hazard source | built 2026-12-11 (`floor_clutter` unit); ran on the real camera 2026-12-12, rugs and tape block the robot |
| TF54.4 | Add it to the local costmap | built 2026-12-11 (`clutter_layer`); a cable's marks held on the robot 2026-12-12 |
| TF54.5 | Tests | dropped (user, 2026-12-15): F54 deferred |
| TF54.6 | Robot demo | dropped (user, 2026-12-15): F54 deferred |

## TF54.0 — Capture a set of floor images

**Description**: With the robot standing still, save colour frames from
dome_vision for about a dozen scenes the user sets up:

- bare floor, in two rooms and two kinds of light
- a sock, a cable (coiled and straight across), a threshold strip
- a carpet or mat edge, square-on and at an angle
- a sun patch or hard shadow, and a shiny spot if there is one

Record for each: what is in it and where. First find which colour topic and
size dome_vision publishes, and what it costs to subscribe.

**Test**: none; this is data collection. The frames and a list of them go in
`process/04-tasks/results/TF54-results.md` (images outside the repo).

## TF54.1 — Try the comparison by hand, show the pictures

**Description**: In a scratch script, on the saved frames only:

- cut out the floor region using the camera's height and pitch
- compare each small block with a reference taken from bare floor
- separate "small or irregular" from "straight edge with a large even
  region beyond" and from "thin straight line"

Produce one annotated picture per scene showing what would be marked. Change
it with the user until they say it is settled, or that it does not work.

**Test**: none yet; the pictures are the check.

## TF54.2 — Decide the method and where it runs

**Description**: With the user, settle F54's open decisions: dome_nav or
dome_vision (and so whether the feature moves to dome2), the message that
carries a hazard, the far limit of the zone, and steer-around versus stop.
Update the spec.

**Test**: none; a decision.

## TF54.3 — Build the hazard source

**Description**: The method from TF54.1 as a node, publishing hazards in a
form the costmap can take, with the floor reference updated from floor the
robot has driven over.

**Test will check**: on the saved frames, the sock, cable and strip are
reported and bare floor and the carpet edge are not; the reference update
on synthetic frames.

## TF54.4 — Add it to the local costmap

**Description**: A launch unit and a costmap source for the hazards. Marks
persist while the object is under the camera's view; they clear when the
floor is seen empty.

**Test will check**: the unit starts the node with the right topics; the
costmap config names the source; Nav2 config still loads without it.

## TF54.5 — Tests

**Description**: Write the tests described in TF54.3 and TF54.4, once the
behaviour has settled.

## TF54.6 — Robot demo

**Description**: The demo in F54, on the robot. It moves the robot; the user
launches it. Record false marks over a few minutes of driving on bare floor.

**Test**: not automatable; results in `TF54-results.md`.

## Deferred (user, 2026-12-15)

F54 was deferred: the colour method gives too many false positives (white
tape, a rug, the carpet beside a shoe). See the feature file.
