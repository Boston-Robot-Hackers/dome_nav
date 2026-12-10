# TF37 results

## TF37.0 — Survey the depth stream on the robot (2026-12-10)

dome_vision ran alone (no base, no Nav2), robot stationary, one scene.
Summary and durable facts: `process/02-doc/notes.md`, *OAK-D depth stream*.

### Stream

| | |
|---|---|
| `/oak/depth` | 1920x1080, `16UC1` (mm), 4,147,200 bytes, frame `camera_link` |
| Rate | 9.8 Hz (146 messages in 15 s) |
| QoS | best-effort, volatile |
| `/oak/camera_info` | 512x512, `fx` = `fy` = 493.9, `cx` 257.1, `cy` 255.7, no distortion |
| Valid pixels | 84% (60% in the bottom sixth of the image) |
| Depth range in scene | min 0.311 m, median 1.71 m, 99th percentile 4.89 m |

### Floor check

**Corrected 2026-12-10.** The first version of this table used intrinsics
scaled from `/oak/camera_info`, whose focal length is wrong (dome_vision
I08), and concluded the camera was 4 cm higher than the URDF says. It is
not. Redone with the camera's calibration for 1920x1080 (`fx` 1373.1, `cx`
963.1, `cy` 539.1); the frame is a 21-frame median of the same scene.

A plane fitted to the floor: camera **0.142 m** above it (URDF 0.145),
pitched **3.9 degrees** down (URDF 5.0), residual 1.2 mm.

Floor height above where the URDF puts the floor, by distance ahead of
`base_link`:

| Distance | With the URDF pitch (5.0): median (5th to 95th) | With the fitted pitch (3.86) |
|---|---|---|
| 0.2 to 0.5 m | -0.004 m (-0.006 to -0.002) | +0.003 m (0.000 to +0.005) |
| 0.5 to 1.0 m | -0.008 m (-0.013 to -0.004) | +0.003 m (+0.001 to +0.005) |
| 1.0 to 1.5 m | -0.018 m (-0.029 to -0.012) | +0.003 m (-0.005 to +0.007) |
| 1.5 to 2.5 m | -0.024 m (-0.042 to +0.063) | +0.008 m (-0.013 to +0.062) |

- Nearest floor point: 0.44 m ahead of `base_link`.
- The upper percentiles past 1.5 m may include real objects; the scene was
  not controlled.
- Neither the height nor the pitch was checked with a physical measurement.

### CPU (percent of one core)

| | dome_vision | subscriber |
|---|---|---|
| No depth subscriber | 12 | |
| One Python subscriber, strides the image by 8 | 23 | 16 |

### What this changes in the plan

- **TF37.1 as written does not work.** `point_cloud_xyz` needs a
  `CameraInfo` that matches the depth image, and there is none.
- **The camera pitch needs settling before TF37.2.** One degree of pitch
  error is 2 cm of floor height at 1.5 m.
- **A 2-megapixel cloud at 10 Hz is not affordable.** The depth has to be
  made small before it crosses DDS, which only dome_vision can do.
- **Not measured:** TF `base_link` to `camera_link` live (base was not
  running; the URDF was read instead), and CPU with Nav2 running.

## TF37.1 — Depth → point cloud (2026-12-10)

`bl dome_nav robot.launch.py --unit depth_cloud`, with dome_vision running
alone (no base, so no TF and no costmap yet).

| | |
|---|---|
| `/dome_nav/depth_points` | 320x180 organised cloud, `x y z` floats, frame `camera_link` |
| Rate | 10.0 Hz |
| Size | 921,600 bytes a message; invalid pixels are NaN (about 45,900 real points) |
| Nearest point | 0.197 m |
| CPU, percent of one core | cloud node 2.4, dome_vision 13.8, a Python subscriber 2.6 |

Three things had to be right before any cloud came out:

- **Topic names.** On Kilted the node subscribes to `image_rect` and
  `camera_info`, not `depth/image_rect`.
- **The camera info trap.** The node looks for camera info beside the
  image, which for `/oak/depth_small` is `/oak/camera_info`: the colour
  preview's. It subscribed to that without complaint. The unit remaps
  `/oak/camera_info` to `/oak/depth_small/camera_info`, and a test holds it.
- **QoS.** The node subscribes to camera info *reliably*, and dome_vision
  published it best-effort, so the two never paired (10 images, 0 camera
  infos). dome_vision now publishes that one topic reliably.

**Not measured:** the cloud in `base_link` (needs base for TF), and CPU
with Nav2 reading it. The cloud is eight times the size of the depth image
it comes from; if moving it to the costmap costs too much, the options are
a larger `depth_small_factor` in dome_vision or loading the node into
Nav2's container.

