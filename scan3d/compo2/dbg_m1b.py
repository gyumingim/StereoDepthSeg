"""debug: per fused fit point, how many desk kf vote carve / see it inside the mask / see it occluded (construction data only)."""
import sys
import cv2, numpy as np
from c2common import NAMES, SEG, desk_kf, fused, pts
kfs, TT, K, W, H, sel = desk_kf()
for nm in sys.argv[1:]:
    oi = NAMES.index(nm); P = pts(nm)["fit"][::10]
    carve = np.zeros(len(P), int); inm_n = np.zeros(len(P), int); occ_n = np.zeros(len(P), int); seen = np.zeros(len(P), int)
    per = []
    for k in kfs:
        L = cv2.imread(str(SEG / "labels" / f"{k:05d}.png"), 0); Z = fused(k); m = L == oi + 1
        md = cv2.dilate(m.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        T = TT[k]; Ti = np.linalg.inv(T); Pc = P @ Ti[:3, :3].T + Ti[:3, 3]; z = Pc[:, 2]
        u = Pc[:, 0] / z * K[0, 0] + K[0, 2]; v = Pc[:, 1] / z * K[1, 1] + K[1, 2]
        ok = (z > 0.1) & (u >= 0) & (u < W) & (v >= 0) & (v < H); idx = np.nonzero(ok)[0]; ui, vi = u[idx].astype(int), v[idx].astype(int)
        zp, lp = Z[vi, ui], L[vi, ui]; occl = ((zp > 0) & (zp < z[idx] - 0.02)) | ((zp == 0) & (lp > 0) & (lp != oi + 1))
        c = ~md[vi, ui] & ~occl; carve[idx[c]] += 1; inm_n[idx[md[vi, ui]]] += 1; occ_n[idx[occl & ~md[vi, ui]]] += 1; seen[idx] += 1
        per.append((k, int(ok.sum()), int(c.sum()), int(m.sum())))
    print(nm, "points", len(P), "carve>=2 share", round(float((carve >= 2).mean()), 3), "median carve", np.median(carve), "median in-mask", np.median(inm_n), "median seen", np.median(seen))
    print("  per kf (kf, in image, carve votes, mask px):", per)
