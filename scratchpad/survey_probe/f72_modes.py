import sys, numpy as np, cv2, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
H = 0.145; v = np.arange(1080)[:, None]; rows = np.arange(600, 1000); tiles = []
def fit(d):
    inv = np.nanmedian(1 / np.concatenate([d[600:1000, 150:450], d[600:1000, 1470:1770]], axis=1), axis=1); ok = np.isfinite(inv)
    for _ in range(4):
        a, b = np.polyfit(rows[ok], inv[ok], 1); r = inv - (a * rows + b); ok = np.isfinite(inv) & (np.abs(r) < 0.05)
    return a, b, ok.sum(), r[ok].std()
for name in sys.argv[1:]:
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=f"/home/pitosalas/bags/{name}", storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}; fr = []; ts = []; tel = []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == "/oak/depth":
            m = deserialize_message(data, get_message(types[topic])); ts.append(t / 1e9)
            if len(ts) % 4 == 0 and len(fr) < 30: fr.append(np.frombuffer(m.data, np.uint16).reshape(m.height, m.width).copy())
        elif topic == "/telemetry/oak": tel.append(deserialize_message(data, get_message(types[topic])))
    A = np.array(fr); d0 = A[len(A) // 2]; u = np.unique(d0[d0 > 0])
    print(f"== {name}: size {d0.shape}, depth rate {len(ts) / (ts[-1] - ts[0]):.1f} Hz, distinct values {len(u)}, smallest {u[:3]} mm, valid {np.mean(d0 > 0):.2f}")
    steps = np.diff(u.astype(float))
    for z in (500, 1000, 1500, 2000, 3000):
        k = np.argmin(np.abs(u.astype(float) - z)); print(f"   step near {z} mm: {steps[max(k - 1, 0)]:.0f} mm", end=";")
    print()
    F = A.astype(float) / 1000; F[F == 0] = np.nan
    d = F[len(F) // 2]; a, b, n_in, rms = fit(d); h = H * (1 - d * (a * v + b)); exp = 1 / np.clip(a * v + b, 1e-6, None) * np.ones_like(d)
    print(f"   floor fit: horizon row {-b / a:.0f}, fy*h {1 / a:.0f}, inlier rows {n_in}, rms {rms:.4f}")
    tstd = np.nanstd(F, axis=0); hall = H * (1 - F * (a * v + b))
    for lo, hi in ((0.15, 0.25), (0.25, 0.37), (0.37, 0.5), (0.5, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, 3.0)):
        m = np.zeros_like(d, bool); m[:, 150:450] = True; m[:, 1470:1770] = True; m &= (exp >= lo) & (exp < hi); hh = h[m]; fl = m & (np.abs(h) < 0.03)
        if m.sum(): print(f"   floor band {lo}-{hi} m: valid {np.isfinite(hh).mean():.2f}, on-floor share {np.mean(np.abs(hh[np.isfinite(hh)]) < 0.015) if np.isfinite(hh).any() else float('nan'):.2f}, height std of floor px {np.nanstd(h[fl]) * 1000 if fl.sum() else float('nan'):.1f} mm, frame-to-frame depth std {np.nanmedian(tstd[fl]) * 1000 if fl.sum() else float('nan'):.1f} mm")
    if tel: print("   telemetry:", {k: getattr(tel[-1], k) for k in tel[-1].get_fields_and_field_types() if k != "header"})
    img = np.full(d.shape + (3,), 255, np.uint8); img[np.abs(h) <= 0.025] = (190, 190, 190); img[(h > 0.025) & (h < 0.175)] = (0, 0, 230); img[h >= 0.175] = (230, 150, 60); img[(h < -0.025)] = (0, 200, 255); img[~np.isfinite(d) | (d > 3)] = 255
    g = np.clip((d - 0.15) / 2.85, 0, 1); c = cv2.applyColorMap((np.nan_to_num(g) * 255).astype(np.uint8), cv2.COLORMAP_TURBO); c[~np.isfinite(d)] = 255
    t = np.hstack([cv2.resize(c, (640, 360)), cv2.resize(img, (640, 360), interpolation=cv2.INTER_NEAREST)]); cv2.putText(t, name, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2); tiles.append(t)
    # nearest object: closest blob of low/tall obstacle
    ob = (h > 0.03) & (d < 0.6); print(f"   pixels with an object nearer than 0.6 m: {ob.sum()}, nearest 1st percentile {np.nanpercentile(d[ob], 1) if ob.sum() > 50 else float('nan'):.3f} m")
cv2.imwrite("f72.png", np.vstack(tiles))
