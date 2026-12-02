import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=["/oak/depth", "/oak/camera_info", "/tf_static", "/oak/image_compressed"]))
n = 0; t0 = None; ci = False; last_rgb = None; stats = []
while r.has_next():
    topic, data, t = r.read_next()
    if t0 is None: t0 = t
    if topic == "/oak/image_compressed":
        last_rgb = data; continue
    m = deserialize_message(data, get_message(types[topic]))
    if topic == "/tf_static":
        for x in m.transforms:
            tr, q = x.transform.translation, x.transform.rotation
            print("TF", x.header.frame_id, "->", x.child_frame_id, [round(v, 4) for v in (tr.x, tr.y, tr.z)], [round(v, 4) for v in (q.x, q.y, q.z, q.w)])
    elif topic == "/oak/camera_info" and not ci:
        ci = True
        print("CI", m.header.frame_id, m.width, m.height, "K", [round(v, 2) for v in m.k], "D", list(m.d), m.distortion_model)
    elif topic == "/oak/depth":
        if n == 0: print("DEPTH", m.header.frame_id, m.width, m.height, m.encoding, m.step, len(m.data))
        d = np.frombuffer(m.data, dtype=np.uint16).reshape(m.height, m.width)
        stats.append(((t - t0) / 1e9, float((d > 0).mean()), float((d[m.height // 2:] > 0).mean())))
        if n % 60 == 0:
            np.save(f"depth_{n:04d}.npy", d)
            if last_rgb is not None:
                cm = deserialize_message(last_rgb, get_message(types["/oak/image_compressed"]))
                open(f"rgb_{n:04d}.jpg", "wb").write(bytes(cm.data))
        n += 1
s = np.array(stats); np.save("stats.npy", s)
print("frames", n, "valid all mean", s[:, 1].mean().round(3), "valid lower half mean", s[:, 2].mean().round(3), "min", s[:, 2].min().round(3))
