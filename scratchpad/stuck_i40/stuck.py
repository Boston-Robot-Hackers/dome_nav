import collections
import datetime
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

h0, h1, gx, gy = sys.argv[2], sys.argv[3], float(sys.argv[4]), float(sys.argv[5])
T0, T1 = [
    datetime.datetime.fromisoformat("2026-12-14T" + v).timestamp() for v in (h0, h1)
]
r = rosbag2_py.SequentialReader()
r.open(
    rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"),
    rosbag2_py.ConverterOptions("", ""),
)
T = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
r.set_filter(
    rosbag2_py.StorageFilter(
        topics=[
            "/cmd_vel_nav",
            "/cmd_vel_nav2",
            "/cmd_vel",
            "/odom",
            "/plan",
            "/global_costmap/costmap",
            "/behavior_tree_log",
            "/rosout",
        ]
    )
)
D = collections.defaultdict(list)
while r.has_next():
    k, x, t = r.read_next()
    if T0 < t / 1e9 < T1:
        D[k].append((t / 1e9, deserialize_message(x, T[k])))
f = lambda t: datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-5]
for k in ("/cmd_vel_nav", "/cmd_vel_nav2", "/cmd_vel"):
    v = np.array(
        [
            [a, getattr(m, "twist", m).linear.x, getattr(m, "twist", m).angular.z]
            for a, m in D[k]
        ]
    )
    if len(v):
        print(
            k,
            len(v),
            f"vx {v[:, 1].min():.3f}..{v[:, 1].max():.3f} mean {v[:, 1].mean():.3f} | wz {v[:, 2].min():.2f}..{v[:, 2].max():.2f} mean {v[:, 2].mean():.3f}",
        )
c = collections.Counter()
for t, m in D["/behavior_tree_log"]:
    for e in m.event_log:
        c[e.node_name, e.current_status] += 1
print(
    {
        k: v
        for k, v in c.items()
        if k[0] in ("FollowPath", "Spin", "BackUp", "Wait") or k[1] == "FAILURE"
    }
)
for t, m in D["/rosout"]:
    if m.level >= 30:
        print(f(t), m.name, m.msg[:130])
P = D["/plan"]
G = D["/global_costmap/costmap"]
for t, p in P[:: max(1, len(P) // 4)]:
    q = np.array([(a.pose.position.x, a.pose.position.y) for a in p.poses])
    g = min(G, key=lambda a: abs(a[0] - t))[1]
    A = np.array(g.data, np.int16).reshape(g.info.height, g.info.width)
    co = [
        int(
            A[
                int((y - g.info.origin.position.y) / g.info.resolution),
                int((x - g.info.origin.position.x) / g.info.resolution),
            ]
        )
        for x, y in q
    ]
    print(
        f(t),
        "plan",
        len(q),
        f"len {np.hypot(*np.diff(q, axis=0).T).sum():.2f}",
        f"start->goal line {math.dist(q[0], (gx, gy)):.2f}",
        "costs",
        co[::2],
        "first pts",
        q[:3].round(2).tolist(),
    )
