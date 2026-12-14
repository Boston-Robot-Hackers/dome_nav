"""I39: robot-to-post clearance in run low6. Usage: clearance.py <mcap file> <out.png>"""

import bisect
import collections
import datetime
import itertools
import math
import sys

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

LASER_X = -0.08  # base_link -> laser, from /tf_static; yaw is -90 degrees
GOAL = (2.118, -1.15)
T0 = datetime.datetime(2026, 12, 14, 12, 39, 50).timestamp()


def clock(t):
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-4]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


reader = rosbag2_py.SequentialReader()
reader.open(
    rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"),
    rosbag2_py.ConverterOptions("", ""),
)
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
reader.set_filter(
    rosbag2_py.StorageFilter(topics=["/scan", "/tf", "/plan", "/cmd_vel"])
)
data = collections.defaultdict(list)
while reader.has_next():
    topic, raw, t = reader.read_next()
    if T0 < t / 1e9 < T0 + 20:
        data[topic].append((t / 1e9, deserialize_message(raw, types[topic])))

tf = collections.defaultdict(list)
for _, msg in data["/tf"]:
    for q in msg.transforms:
        a, st = q.transform, q.header.stamp
        tf[q.header.frame_id, q.child_frame_id].append(
            (
                st.sec + st.nanosec / 1e9,
                a.translation.x,
                a.translation.y,
                yaw(a.rotation),
            )
        )


def at(key, t):
    rows = tf[key]
    return rows[min(bisect.bisect([r[0] for r in rows], t), len(rows) - 1)][1:]


track, cloud = [], []
for t, s in data["/scan"]:
    st = s.header.stamp.sec + s.header.stamp.nanosec / 1e9
    m, o = at(("map", "odom"), st), at(("odom", "base_footprint"), st)
    c, n = math.cos(m[2]), math.sin(m[2])
    x, y, h = m[0] + c * o[0] - n * o[1], m[1] + n * o[0] + c * o[1], m[2] + o[2]
    r = np.array(s.ranges)
    ang = s.angle_min + np.arange(len(r)) * s.angle_increment - math.pi / 2
    ok = np.isfinite(r) & (r > s.range_min)
    px, py = LASER_X + r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
    d = np.hypot(px, py)
    mx, my = x + np.cos(h) * px - np.sin(h) * py, y + np.sin(h) * px + np.cos(h) * py
    i = d.argmin()
    track.append((t, x, y, h, d[i], mx[i], my[i]))
    cloud.append(np.c_[mx, my])

print("goal-10 plans: time, poses, last pose x y yaw")
for t, p in data["/plan"][:30:6]:
    e = p.poses[-1].pose
    print(
        clock(t),
        len(p.poses),
        round(e.position.x, 3),
        round(e.position.y, 3),
        round(math.degrees(yaw(e.orientation))),
    )
print("time x y yaw goal_dist centre_to_obstacle obstacle_xy")
for t, x, y, h, d, ox, oy in track[::5]:
    if T0 + 1 < t < T0 + 17.5:
        print(
            clock(t),
            f"{x:.2f} {y:.2f} {math.degrees(h) % 360:.0f}",
            f"{math.hypot(x - GOAL[0], y - GOAL[1]):.2f} {d:.3f} ({ox:.2f},{oy:.2f})",
        )
best = min((k for k in track if k[0] > T0 + 10), key=lambda k: k[4])
print("closest", clock(best[0]), [round(v, 3) for v in best[1:]])
still = np.vstack(cloud[-15:])
post = still[
    (abs(still[:, 0] - 2.0) < 0.25) & (still[:, 1] > -1.05) & (still[:, 1] < -0.55)
]
print(
    "post returns from the final pose: x",
    post[:, 0].min(),
    post[:, 0].max(),
    "y",
    post[:, 1].min(),
    post[:, 1].max(),
    len(post),
)

SCALE, X0, Y0, W, H = 400, 1.1, -2.1, 2.3, 2.3
img = np.full((int(H * SCALE), int(W * SCALE), 3), 255, np.uint8)


def px(x, y):
    return int((x - X0) * SCALE), int((Y0 + H - y) * SCALE)


for x, y in np.vstack(cloud[70:]):
    if X0 < x < X0 + W and Y0 < y < Y0 + H:
        cv2.circle(img, px(x, y), 1, (0, 0, 0), -1)
for a, b in itertools.pairwise(track):
    cv2.line(img, px(*a[1:3]), px(*b[1:3]), (255, 80, 0), 2)
for k in track[::5]:
    tip = k[1] + 0.07 * math.cos(k[3]), k[2] + 0.07 * math.sin(k[3])
    cv2.arrowedLine(img, px(*k[1:3]), px(*tip), (255, 80, 0), 1, tipLength=0.4)
cv2.circle(img, px(*best[1:3]), int(0.16 * SCALE), (0, 0, 255), 2)
cv2.circle(img, px(*GOAL), int(0.5 * SCALE), (0, 150, 0), 1)
cv2.circle(img, px(*GOAL), 6, (0, 150, 0), -1)
for i, (text, colour) in enumerate(
    [
        (f"low6 goal 10, closest at {clock(best[0])}", (0, 0, 0)),
        ("black: lidar   blue: robot centre and heading", (255, 80, 0)),
        ("red: robot, 16 cm radius, at the closest moment", (0, 0, 255)),
        ("green: the goal and 0.5 m round it", (0, 150, 0)),
    ]
):
    cv2.putText(img, text, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1)
cv2.imwrite(sys.argv[2], img)
