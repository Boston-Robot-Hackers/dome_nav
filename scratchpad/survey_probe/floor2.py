import numpy as np, cv2, glob
H = 0.145  # URDF figure, not measured
def load(n):
    d = np.load(f"depth_{n:04d}.npy").astype(np.float64) / 1000; d[(d == 0) | (d <= 0.365)] = np.nan; return d
ids = sorted(int(f[6:10]) for f in glob.glob("depth_*.npy"))
good = []
for n in ids:
    d = load(n); rows = np.arange(600, 1000); inv = np.nanmedian(1 / d[600:1000, 760:1160], axis=1); ok = np.isfinite(inv)
    if ok.sum() < 200: continue
    for _ in range(4):
        a, b = np.polyfit(rows[ok], inv[ok], 1); r = inv - (a * rows + b); ok = np.isfinite(inv) & (np.abs(r) < 0.05)
        if ok.sum() < 150: break
    if ok.sum() >= 300:
        good.append((n, a, b)); print(n, "inliers", ok.sum(), "horizon", round(-b / a, 1), "fy*h", round(1 / a, 1), "rms", r[ok].std().round(4))
g = np.array(good); a, b = np.median(g[:, 1]), np.median(g[:, 2])
print("consensus: horizon row", round(-b / a, 1), "fy*h", round(1 / a, 1), "-> fy", round(1 / a / H), "if h=0.145; h =", round(1 / a / 1041.7, 3), "if fy=1042; frames used", len(g), "of", len(ids))
v = np.arange(1080)[:, None]; exp = 1 / np.clip(a * v + b, 1e-6, None) * np.ones((1080, 1920))
def height(d): return H * (1 - d * (a * v + b))
print("row -> floor range:", {r: round(float(exp[r, 0]), 2) for r in (1079, 1000, 900, 800, 700, 650, 600, 560, 520, 490)})
print("open floor (frames 1320, 120, 840): band, valid fraction, height median/std mm")
for n in (1320, 120, 840):
    d = load(n); h = height(d)
    for lo, hi in ((0.37, 0.5), (0.5, 0.75), (0.75, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, 3.0)):
        m = np.zeros_like(d, bool); m[:, 660:1260] = True; m &= (exp >= lo) & (exp < hi); hh = h[m]
        print(" ", n, lo, hi, "valid", np.isfinite(hh).mean().round(2), "med", (np.nanmedian(hh) * 1000).round(0), "std", (np.nanstd(hh) * 1000).round(0))
tiles = []
for n in (1500, 1560, 1620, 1680, 1080, 840):
    d = load(n); h = height(d); near = d < 3.0
    fl = (np.abs(h) <= 0.03) & near; low = (h > 0.03) & (h < 0.175) & near; tall = (h >= 0.175) & near; neg = (h < -0.03) & near
    img = np.full(d.shape + (3,), 255, np.uint8); img[fl] = (190, 190, 190); img[low] = (0, 0, 230); img[tall] = (230, 150, 60); img[neg] = (0, 200, 255)
    rgb = cv2.resize(cv2.imread(f"rgb_{n:04d}.jpg"), (360, 360)); pan = cv2.resize(img, (640, 360), interpolation=cv2.INTER_NEAREST)
    cv2.putText(rgb, f"frame {n}", (5, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2); tiles.append(np.hstack([rgb, pan]))
    if n in (1500, 1560, 1620, 1680):
        box = np.zeros_like(d, bool); box[:, 500:1500] = True; m = box & low & (d < 1.5)
        if m.sum() > 500:
            ys, xs = np.where(m); print(n, "barrier px", m.sum(), "range p10/50/90", np.nanpercentile(d[m], [10, 50, 90]).round(2), "height p50/p95 (m, if cam 0.145)", np.nanpercentile(h[m], [50, 95]).round(3), "rows", ys.min(), ys.max())
cv2.imwrite("heights.png", np.vstack([np.hstack(tiles[0:2]), np.hstack(tiles[2:4]), np.hstack(tiles[4:6])]))
