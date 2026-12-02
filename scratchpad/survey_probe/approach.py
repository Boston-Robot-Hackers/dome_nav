import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
H, BR = 0.145, 0.078
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=["/oak/depth", "/odom"]))
Od, Im = get_message(types["/odom"]), get_message(types["/oak/depth"])
rows = np.arange(600, 1000); v = np.arange(1080)[:, None]
n = 0; od = None; last = (0.004958, -2.152); out = []
while r.has_next():
    topic, data, t = r.read_next()
    if topic == "/odom":
        m = deserialize_message(data, Od); p, q = m.pose.pose.position, m.pose.pose.orientation
        od = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))); continue
    n += 1
    if n - 1 < 1380 or od is None: continue
    m = deserialize_message(data, Im)
    d = np.frombuffer(m.data, np.uint16).reshape(1080, 1920)[:, 660:1260].astype(np.float64) / 1000; d[d <= 0.365] = np.nan
    inv = np.nanmedian(1 / d[600:1000, 100:500], axis=1); ok = np.isfinite(inv); fit = False
    if ok.sum() > 200:
        for _ in range(4):
            a, b = np.polyfit(rows[ok], inv[ok], 1); res = inv - (a * rows + b); ok = np.isfinite(inv) & (np.abs(res) < 0.05)
            if ok.sum() < 150: break
        if ok.sum() >= 300 and 400 < -b / a < 520 and 180 < 1 / a < 225: last = (a, b); fit = True
    a, b = last
    np.save(f"/dev/null", np.zeros(1)) if False else None
    out.append((n - 1, t / 1e9, *od, a, b, fit)); np.save(f"ap_{n-1:04d}.npy", (d * 1000).astype(np.uint16)[:, ::2])
np.save("approach_meta.npy", np.array(out, float)); print("saved", len(out))
