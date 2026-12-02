import numpy as np, math, cv2
H = 0.145; CX = 480
M = np.load("meta.npy"); T = M[:, 1] - M[0, 1]; v = np.arange(1080)[:, None]; rows = np.arange(600, 1000)
fwd = M[:, 5] > 0.05; runs = []; i = 0
while i < len(M):
    if fwd[i]:
        j = i
        while j + 1 < len(M) and fwd[j + 1:j + 7].any(): j += 1
        if math.hypot(M[j, 2] - M[i, 2], M[j, 3] - M[i, 3]) > 0.3: runs.append((i, j))
        i = j + 1
    else: i += 1
last = [0.004958, -2.152]
def frame(n):
    d = np.load(f"d_{n:04d}.npy").astype(float) / 1000; d[d <= 0] = np.nan
    inv = np.nanmedian(1 / np.concatenate([d[600:1000, 240:360], d[600:1000, 600:720]], axis=1), axis=1); ok = np.isfinite(inv)
    if ok.sum() > 200:
        for _ in range(4):
            a, b = np.polyfit(rows[ok], inv[ok], 1); ok = np.isfinite(inv) & (np.abs(inv - (a * rows + b)) < 0.05)
            if ok.sum() < 150: break
        if ok.sum() >= 280 and 380 < -b / a < 540 and 180 < 1 / a < 225: last[:] = [a, b]
    a, b = last
    return d, H * (1 - d * (a * v + b)), a, b
tiles = []
for (i, j) in runs:
    i0 = max(i - 10, 0); j1 = min(j + 12, len(M) - 1); best = None
    for n in range(i0, j1 + 1):
        d, h, a, b = frame(n)
        L = ((h > 0.025) & (h < 0.175) & (d < 0.9)).astype(np.uint8)
        L = cv2.morphologyEx(L, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)); L = cv2.morphologyEx(L, cv2.MORPH_CLOSE, np.ones((41, 9), np.uint8))
        k, lab, st, _ = cv2.connectedComponentsWithStats(L)
        for c in range(1, k):
            if st[c, 4] < 1500: continue
            m = lab == c; z = np.nanmedian(d[m])
            if 0.40 <= z <= 0.60 and st[c, 3] < 420 and (best is None or st[c, 4] > best[5]): best = (n, z, st[c, 0], st[c, 0] + st[c, 2], np.nanpercentile(h[m], 95), st[c, 4])
    yaw = math.degrees(M[i, 4]); dist = math.hypot(M[j, 2] - M[i, 2], M[j, 3] - M[i, 3])
    print("run frames %d-%d t %.0f-%.0f s, %.2f m, heading %.0f, dyaw %.1f" % (i, j, T[i], T[j], dist, yaw, math.degrees(M[j, 4] - M[i, 4])), "anchor:", None if best is None else "frame %d Z=%.2f cols %d-%d top %.0f mm area %d" % (best[0], best[1], best[2], best[3], best[4] * 1000, best[5]))
    if best is None: continue
    n0, R0, c0, c1, top, _ = best; hd = M[n0, 4]; res = []
    for n in range(i0, j1 + 1):
        dx, dy = M[n0, 2] - M[n, 2], M[n0, 3] - M[n, 3]; R = R0 + dx * math.cos(hd) + dy * math.sin(hd)
        if R < 0.15 or abs(math.degrees(M[n, 4] - hd)) > 6: continue
        d, h, a, b = frame(n)
        ca, cb = sorted((int(CX + (c0 - CX) * R0 / R), int(CX + (c1 - CX) * R0 / R))); ca, cb = max(ca, 0), min(cb, 960)
        vb = int((1 / R - b) / a); vt = int(((1 - top / H) / R - b) / a)
        if cb - ca < 3 or vb - vt < 6: continue
        dd, hh = d[vt + 1:vb - 1, ca:cb], h[vt + 1:vb - 1, ca:cb]
        det = (np.abs(dd - R) < 0.2 * R) & (hh > 0.025)
        res.append((n, R, vb - vt, (cb - ca) * 2, det.mean(), (det.mean(axis=0) >= 0.5).mean()))
    res = np.array(res)
    for lo, hi in ((0.15, 0.2), (0.2, 0.28), (0.28, 0.36), (0.36, 0.5), (0.5, 0.7), (0.7, 0.9), (0.9, 1.1), (1.1, 1.4), (1.4, 2.0)):
        s = res[(res[:, 1] >= lo) & (res[:, 1] < hi)]
        if len(s): print("   %.2f-%.2f m: %2d frames, object %3d x %3d px (h x w), pixels detected %.2f, columns solid %.2f" % (lo, hi, len(s), np.median(s[:, 2]), np.median(s[:, 3]), np.median(s[:, 4]), np.median(s[:, 5])))
    d, h, a, b = frame(n0); img = np.full(d.shape + (3,), 255, np.uint8); img[np.abs(h) <= 0.025] = (190, 190, 190); img[(h > 0.025) & (h < 0.175)] = (0, 0, 230); img[h >= 0.175] = (230, 150, 60)
    cv2.rectangle(img, (int(c0), 300), (int(c1), 1000), (0, 160, 0), 3)
    n5 = n0 - n0 % 5; rgb = cv2.resize(cv2.imread(f"rgb_{n5:04d}.jpg"), (300, 300)); cv2.putText(rgb, f"run {i}-{j}", (4, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    tiles.append(np.hstack([rgb, cv2.resize(img, (533, 300), interpolation=cv2.INTER_NEAREST)]))
if tiles:
    while len(tiles) % 3: tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite("anchors.png", np.vstack([np.hstack(tiles[k:k + 3]) for k in range(0, len(tiles), 3)]))
