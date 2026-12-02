import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=["/oak/depth", "/odom", "/oak/image_compressed"]))
Od, Im, Cm = (get_message(types[k]) for k in ("/odom", "/oak/depth", "/oak/image_compressed"))
n = 0; od = None; rgb = None; meta = []
while r.has_next():
    topic, data, t = r.read_next()
    if topic == "/odom":
        m = deserialize_message(data, Od); p, q = m.pose.pose.position, m.pose.pose.orientation
        od = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), m.twist.twist.linear.x)
    elif topic == "/oak/image_compressed": rgb = data
    elif od is not None:
        m = deserialize_message(data, Im)
        d = np.frombuffer(m.data, np.uint16).reshape(1080, 1920)
        np.save(f"d_{n:04d}.npy", d[:, 480:1440:2])
        if n % 5 == 0 and rgb is not None: open(f"rgb_{n:04d}.jpg", "wb").write(bytes(deserialize_message(rgb, Cm).data))
        meta.append((n, t / 1e9, *od)); n += 1
np.save("meta.npy", np.array(meta)); print("frames", n)
