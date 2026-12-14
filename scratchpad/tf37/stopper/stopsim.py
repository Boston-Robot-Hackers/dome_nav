"""Replay: when would an 'approach' circle fed by depth_marks have acted?"""

import datetime
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2 as pc

r = rosbag2_py.SequentialReader()
r.open(
    rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"),
    rosbag2_py.ConverterOptions("", ""),
)
T = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
r.set_filter(
    rosbag2_py.StorageFilter(
        topics=["/dome_nav/depth_marks", "/cmd_vel", "/odom", "/scan"]
    )
)
t0 = datetime.datetime.fromisoformat("2026-12-14T" + sys.argv[2]).timestamp()
t1 = datetime.datetime.fromisoformat("2026-12-14T" + sys.argv[3]).timestamp()
x, y, z, w = 0.517, -0.517, 0.482, -0.482
nn = math.sqrt(x * x + y * y + z * z + w * w)
x, y, z, w = [v / nn for v in (x, y, z, w)]
C = np.array(
    [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
)
f = lambda t: datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-5]
cm = (0, 0)
od = None
sc = None
F = []
while r.has_next():
    k, raw, t = r.read_next()
    t /= 1e9
    if not t0 < t < t1:
        continue
    m = deserialize_message(raw, T[k])
    if k == "/cmd_vel":
        m = getattr(m, "twist", m)
        cm = (m.linear.x, m.angular.z)
    elif k == "/odom":
        p = m.pose.pose
        od = (
            p.position.x,
            p.position.y,
            2 * math.atan2(p.orientation.z, p.orientation.w),
        )
    elif k == "/scan":
        q = np.array(m.ranges)
        a = m.angle_min + np.arange(len(q)) * m.angle_increment - math.pi / 2
        o = np.isfinite(q) & (q > m.range_min)
        sc = np.c_[-0.08 + q[o] * np.cos(a[o]), q[o] * np.sin(a[o])]
    elif od and sc is not None:
        P = (
            (
                pc.read_points_numpy(m, ["x", "y", "z"], skip_nans=True).reshape(-1, 3)
                @ C.T
                + np.array([0.13, 0, 0.145])
            )
            if m.width * m.height
            else np.zeros((0, 3))
        )
        F.append((t, cm, od, P, sc))
print("frames", len(F))
allr = np.concatenate([np.hypot(p[:, 0], p[:, 1]) for _, _, _, p, _ in F if len(p)])
fw = np.concatenate([p[:, 0] for _, _, _, p, _ in F if len(p)])
lo = np.concatenate([p[:, 2] for _, _, _, p, _ in F if len(p)])
print(
    f"nearest marks: forward distance from centre, min {fw.min():.2f}, 1st pct {np.percentile(fw, 1):.2f}; marks under 10 cm high: min {fw[lo < 0.10].min():.2f}"
)


def hit(P, v, w, T, R, n):
    X = Y = H = 0
    for s in range(round(T / 0.1) + 1):
        if (np.hypot(P[:, 0] - X, P[:, 1] - Y) < R).sum() >= n:
            return s * 0.1
        X += v * math.cos(H) * 0.1
        Y += v * math.sin(H) * 0.1
        H += w * 0.1
    return None


for mem in (0, 1):
    for TT in (0.6, 1.0, 1.5):
        for R in (0.14, 0.17):
            ev = []
            held = np.zeros((0, 3))
            for t, (v, w), o, P, sc in F:
                Q = P
                if mem:  # keep marks in odom that have gone out of view, for things now within 0.6 m
                    c, s = math.cos(o[2]), math.sin(o[2])
                    if len(P):
                        held = np.vstack(
                            [
                                held,
                                np.c_[
                                    o[0] + c * P[:, 0] - s * P[:, 1],
                                    o[1] + s * P[:, 0] + c * P[:, 1],
                                    np.full(len(P), t),
                                ],
                            ]
                        )
                    held = held[held[:, 2] > t - 3]
                    dx, dy = held[:, 0] - o[0], held[:, 1] - o[1]
                    Q = np.c_[c * dx + s * dy, -s * dx + c * dy, held[:, 2]]
                if abs(v) + abs(w) < 0.02 or not len(Q):
                    continue
                h = hit(Q, v, w, TT, R, 6)
                if h is not None:
                    q = Q[np.hypot(Q[:, 0], Q[:, 1]).argmin()]
                    ev.append(
                        (
                            t,
                            h,
                            v,
                            w,
                            round(float(np.hypot(*q[:2])), 2),
                            round(float(np.hypot(*(sc - q[:2]).T).min()), 2),
                        )
                    )
            g = []
            for e in ev:
                if g and e[0] - g[-1][-1][0] < 1:
                    g[-1].append(e)
                else:
                    g.append([e])
            print(
                "memory" if mem else "live  ",
                "T",
                TT,
                "R",
                R,
                "frames",
                len(ev),
                "episodes",
                len(g),
                [
                    (
                        f(a[0][0]),
                        len(a),
                        f"v{a[0][2]:.2f}",
                        "near",
                        min(b[4] for b in a),
                        "to lidar",
                        a[0][5],
                    )
                    for a in g
                ][:14],
            )
