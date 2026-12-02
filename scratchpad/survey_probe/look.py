import numpy as np, cv2
exec(open("appr.py").read().split("tiles = []")[0].split("fwd = ")[0])
last = [0.004958, -2.152]
exec("def frame" + open("appr.py").read().split("def frame")[1].split("tiles = []")[0])
tiles = []
for n in (180, 225, 270, 545, 600, 825, 850, 1000, 1215):
    d, h, a, b = frame(n); img = np.full(d.shape + (3,), 255, np.uint8); img[np.abs(h) <= 0.025] = (190, 190, 190); img[(h > 0.025) & (h < 0.175)] = (0, 0, 230); img[h >= 0.175] = (230, 150, 60); img[d > 3] = 255
    rgb = cv2.imread(f"rgb_{n - n % 5:04d}.jpg")[:, 85:427]  # centre 2/3 = same view as the depth crop
    rgb = cv2.resize(rgb, (300, 450)); cv2.putText(rgb, f"frame {n}", (4, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    L = ((h > 0.025) & (h < 0.175) & (d < 3)).astype(np.uint8); L = cv2.morphologyEx(L, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)); k, lab, st, _ = cv2.connectedComponentsWithStats(L)
    blobs = sorted([(round(float(np.nanmedian(d[lab == c])), 2), int(st[c, 0]), int(st[c, 0] + st[c, 2]), int(st[c, 1]), int(st[c, 1] + st[c, 3]), int(np.nanpercentile(h[lab == c], 95) * 1000)) for c in range(1, k) if st[c, 4] > 300])
    print(n, "blobs (Z m, cols, rows, top mm):", blobs[:6])
    tiles.append(np.hstack([rgb, cv2.resize(img[150:, :], (300, 450), interpolation=cv2.INTER_NEAREST)]))
tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite("look.png", np.vstack([np.hstack(tiles[k:k + 5]) for k in (0, 5)]))
