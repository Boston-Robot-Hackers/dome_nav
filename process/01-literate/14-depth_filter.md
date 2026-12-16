---
version: "1.1"
generated: "2026-12-15"
covers:
  - dome_nav/depth_filter.py
  - dome_nav/depth_cloud_node.py
---

# From a Depth Image to Obstacle Marks: `depth_filter.py` and `depth_cloud_node.py`

## What these modules do

The lidar sits about 17 cm up and **misses everything below it**: a shoe, a can on its side, a cable box. The OAK-D camera's depth image fills that gap: Nav2's local costmap marks the low things it shows. The `depth_cloud` node does the ROS work. **`depth_filter.py` holds the arithmetic, with no ROS in it**, so it can be tested on recorded frames.

The pipeline has four steps. Each step throws away readings that the previous one let through:

```mermaid
flowchart LR
    D[depth image, mm] --> P[optical_points_m<br/>one 3-D point per pixel]
    P --> H[heights_m<br/>height above the assumed floor]
    H --> B[is_in_band<br/>4–30 cm high, within range]
    B --> S[SteadyPlaces<br/>same place in odom for N frames]
    S --> A[is_in_solid_patch<br/>enough surface in touching squares]
    A --> C[points published to the costmap]
```

## Step 1: back-projecting pixels

A depth camera is a **pinhole camera with a distance per pixel**. Inverting the pinhole projection gives each pixel's 3-D point in the *optical frame*, where z points forward, x right and y down:

- x = (u − cₓ) · z / fₓ
- y = (v − c_y) · z / f_y

The code does this for the whole image at once with **numpy broadcasting**. A row vector of x factors and a column vector of y factors are each multiplied by the depth image, with no Python loop over pixels.

```python
right = (np.arange(columns, dtype=np.float32) - camera.centre_x_px) / (
    camera.focal_x_px
)
down = (np.arange(rows, dtype=np.float32) - camera.centre_y_px) / (
    camera.focal_y_px
)
return np.stack([right[None, :] * depth_m, down[:, None] * depth_m, depth_m], -1)
```

A pixel with no reading has depth 0, so its point is (0, 0, 0). Later steps drop it with `z > 0`.

## Step 2: height above an assumed floor

`rotation_matrix` is the standard **quaternion-to-matrix formula**. Its rows are the floor frame's axes (forward, left, up) as the camera sees them. So a point's height is one dot product with the "up" row, plus the camera's height:

```python
def heights_m(points_m: np.ndarray, up: np.ndarray, camera_height_m: float):
    return points_m @ up + camera_height_m
```

**The floor is assumed, not detected.** It is a flat plane placed by the camera's height and tilt from the URDF. This choice is cheap and deterministic, but it has known costs, which the module docstring records:

- A plane fitted to real floor readings has **about 1° less tilt** than the URDF. So the floor reads about 2 cm low at 1–1.5 m, and a 4 cm limit behaves like 6 cm there.
- **A robot that tips**, on a rug edge or a ramp, sees the floor ahead rise. That can produce false marks.

## Step 3: the marking band

`MarkingBand` mirrors the costmap marking source's own limits: a minimum and a maximum height, and a maximum range. The **range is measured level**, as `hypot(x, z)`, ignoring the vertical, so the limit means the same distance across the floor however the camera is tilted.

Applying the band here, before the costly steps, keeps the next steps' inputs small.

## Step 4a: steady places, not steady pixels

### Why stereo depth needs this

Stereo depth on an empty floor produces **readings that float above it and flicker**. A real object stays put. So a reading counts only if **each of the last N−1 frames also had a reading near the same place**.

### Why "place" means the room, not the image

When the robot turns, the image slides sideways and an object leaves its pixels. Compared pixel by pixel, it would never look steady: that rule misses a can on its side that a turning robot passes 0.4 m away.

`SteadyPlaces` therefore compares points in **`odom`, a frame fixed to the room**. The node transforms them before calling `update`.

### The data structure: a k-d tree per frame

Each earlier frame is stored as a **`scipy.spatial.cKDTree`**, kept in a `deque(maxlen=N−1)` that drops the oldest frame by itself. A k-d tree answers "is there a point within r?" in about O(log n) per query, instead of O(n) for a scan. With thousands of points per frame, that is the difference between real time and not.

```python
for frame in self.earlier_frames:
    candidates = np.flatnonzero(is_steady)
    distance_m, _ = frame.query(
        room_points_m[candidates], distance_upper_bound=self.tolerance_m
    )
    is_steady[candidates] = np.isfinite(distance_m)
self.earlier_frames.append(cKDTree(room_points_m))
```

Two details make it fast and correct:

- **`distance_upper_bound`** makes the tree stop searching past the tolerance. A miss comes back as `inf`, hence `isfinite`.
- **Short-circuiting:** a point that failed one earlier frame is not looked up in the others.

Until the deque is full, every point is "not steady", so **nothing is marked in the first N−1 frames**. Each frame's tree is built from *all* the in-band points, steady or not, so a new object can become steady.

## Step 4b: solid patches, measured by area

Some false readings are steady, too. The last rule groups the steady points into **patches** and drops a patch that shows too little surface to the camera (10 cm² by default).

### Grouping: connected components on a floor grid

1. Each point is projected onto the floor (forward and left) and binned into **5 cm squares**.
2. The occupied squares become a small binary image.
3. **`cv2.connectedComponents` with 8-connectivity** labels the groups of touching squares, corners included.

That reuses an image-processing primitive for clustering. It is linear in the grid size and needs no distance threshold beyond the square size.

### Area, not count

A pixel at depth z covers **z² / (fₓ · f_y)** of surface facing the camera. The same can covers four times as many pixels at half the distance, so a count of readings would favour near objects. Summing **area** with `np.bincount(labels, weights=area)` makes the threshold mean the same at any range.

```python
pixel_area_m2 = points_m[:, 2] ** 2 / (camera.focal_x_px * camera.focal_y_px)
patch_area_m2 = np.bincount(patch_of_point, weights=pixel_area_m2)
return patch_area_m2[patch_of_point] >= min_area_m2
```

The floor decides only the grouping. The area comes from the camera's view.

## The node: two clouds, not one

`depth_cloud_node.py` subscribes to the depth image and publishes two point clouds:

- **`points`**: every reading, the floor included. The costmap **clears** with it: a ray that reaches the floor shows that nothing stood in its way.
- **`marks`**: only the readings that pass all the steps above. The costmap **marks** with it.

One cloud could not do both jobs. Filtering it would let the filter erase real objects, and leaving it unfiltered would put stray marks on an empty floor.

The band's limits (`min_height_m`, `max_height_m`, `max_range_m`) repeat those of the costmap's `depth_mark` source. A test, `test_the_node_and_the_costmap_use_the_same_limits`, keeps the two equal.

### Waiting for the camera's pose

The node needs two poses:

- **Camera over the floor.** The mount is fixed, so it is read from TF once. Until it and the camera info arrive, images are dropped with a warning.
- **Camera in the room (`odom`).** It is needed for every image, and arrives 10 to 70 ms *after* the image.

A lookup that blocks would need a second thread, which the docstring measures at 69% of a core instead of 28%. So the node parks the newest readings and lets a 20 ms timer look for the pose:

```python
in_band = is_in_band(points_m, heights, self.band)
self.waiting_readings = (msg.header, points_m[in_band])
self.pose_timer.reset()
```

`mark_when_posed` returns at once if the pose isn't there. When it is, it stops the timer, filters, and publishes. There is **one waiting slot, not a queue**: if the next image comes first, it replaces the waiting one, which then marks nothing and logs a warning. For obstacles, the newest view matters more than a complete record.

## Observations

- **The assumed floor is the largest error source.** The 1° tilt error is documented but not corrected. Calibrating the URDF tilt from a fitted plane, or fitting the plane on the fly when enough floor is visible, would tighten the 4 cm limit.
- **`SteadyPlaces` depends on odometry.** Points are compared in `odom`, so wheel slip during a turn blurs places and can drop a real object for a frame or two. The tolerance absorbs some of it, but nothing measures how much.
- **A new k-d tree every frame.** The build is O(n log n). If CPU on the Pi becomes tight, a voxel hash set at the tolerance size would give O(1) lookups at a small cost in precision.
- **`is_in_solid_patch` allocates a grid as large as the points' spread.** One far outlier makes the grid large. The band's range limit keeps it bounded in practice, but only the node enforces that, so a comment saying so would help.
