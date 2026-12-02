import numpy as np, math
H, BR = 0.145, 0.078
M = np.load("approach_meta.npy"); v = np.arange(1080)[:, None]
ref = M[M[:, 0] == 1560][0]; hd = ref[4]; R0 = 0.44; out = []
for fr, t, x, y, yaw, a, b, fit in M:
    dx, dy = ref[2] - x, ref[3] - y
    R = R0 + dx * math.cos(hd) + dy * math.sin(hd); dyaw = math.degrees((yaw - hd + math.pi) % (2 * math.pi) - math.pi)
    if R < 0.2 or abs(dyaw) > 8: continue
    d = np.load(f"ap_{int(fr):04d}.npy").astype(float) / 1000; d[d == 0] = np.nan
    h = H * (1 - d * (a * v + b))
    vb = int((1 / R - b) / a); vt = int(((1 - BR / H) / R - b) / a); band = slice(max(vt + 2, 0), min(vb - 2, 1080))
    dd, hh = d[band], h[band]
    near = np.abs(dd - R) < 0.2 * R; det = near & (hh > 0.03)
    col = det.mean(axis=0); cols = col >= 0.5
    best = np.convolve(col, np.ones(30) / 30, "valid").max()  # best 60-px-wide window (of the full image)
    top = np.nanpercentile(hh[:, cols][near[:, cols]], 90) * 1000 if cols.sum() > 5 else np.nan
    zerr = (np.nanmedian(dd[:, cols][near[:, cols]]) - R) * 1000 if cols.sum() > 5 else np.nan
    out.append((fr, R, vb - vt, cols.mean(), best, top, zerr))
O = np.array(out)
print("range band | frames | face height px | columns seeing it (median share of 600 px strip) | best window | frames with a solid window (>=0.6) | top height mm | range err mm")
for lo, hi in ((0.2, 0.36), (0.36, 0.5), (0.5, 0.7), (0.7, 0.9), (0.9, 1.1), (1.1, 1.3), (1.3, 1.6)):
    s = O[(O[:, 1] >= lo) & (O[:, 1] < hi)]
    if len(s): print(lo, hi, "|", len(s), "|", int(np.median(s[:, 2])), "|", np.median(s[:, 3]).round(2), "|", np.median(s[:, 4]).round(2), "|", (s[:, 4] >= 0.6).mean().round(2), "|", np.nanmedian(s[:, 5]).round(0), "|", np.nanmedian(s[:, 6]).round(0))
print("approach frames (moving in):")
for row in O[(O[:, 0] >= 1500) & (O[:, 0] <= 1590)][::4]: print("%5d R=%.2f facepx=%3d cols=%.2f best=%.2f top=%s zerr=%s" % (row[0], row[1], row[2], row[3], row[4], row[5].round(0), row[6].round(0)))
