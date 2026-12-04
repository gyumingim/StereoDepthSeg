#!/usr/bin/env python3
"""debug view: top-down (x,z) + front (x,y) drawing of shell triangles coloured by type, camera path. -> OUT/topview.png"""
import json, sys
import cv2
import numpy as np
from r1_common import *  # noqa

Sf = np.load(OUT / "surfaces.npz"); info = json.loads((OUT / "surfaces.json").read_text())
kf, T, K, W, H, vm = cams(); C = T[:, :3, 3]
col = {"floor": (60, 140, 200), "wall": (220, 160, 90), "door": (200, 90, 200), "ceiling": (200, 200, 200)}
Vs = [Sf[f"s{k}_V"] for k in range(int(Sf["n"]))]; allV = np.concatenate(Vs + [C])
lo = allV.min(0) - 0.3; hi = allV.max(0) + 0.3; sc = 90
img = np.full((int((hi[2] - lo[2]) * sc) + 1, int((hi[0] - lo[0]) * sc) + 1, 3), 255, np.uint8)
img2 = np.full((int((hi[1] - lo[1]) * sc) + 1, int((hi[0] - lo[0]) * sc) + 1, 3), 255, np.uint8)
for k, r in enumerate(info["surfaces"]):
    V = Sf[f"s{k}_V"]; F = Sf[f"s{k}_F"]
    for f in F:
        p = ((V[f][:, [0, 2]] - lo[[0, 2]]) * sc).astype(np.int32); cv2.fillPoly(img, [p], col[r["type"]]) if r["type"] != "floor" else cv2.polylines(img, [p], True, col["floor"], 1)
        q = ((V[f][:, [0, 1]] - lo[[0, 1]]) * sc).astype(np.int32)
        if r["type"] in ("wall", "door") and abs(r["n"][2]) > 0.7:
            cv2.fillPoly(img2, [q], col[r["type"]])
    c = ((V.mean(0)[[0, 2]] - lo[[0, 2]]) * sc).astype(int); cv2.putText(img, str(k), tuple(int(x) for x in c), 0, 0.5, (0, 0, 0), 1)
    c = ((V.mean(0)[[0, 1]] - lo[[0, 1]]) * sc).astype(int)
    if r["type"] in ("wall", "door") and abs(r["n"][2]) > 0.7:
        cv2.putText(img2, str(k), tuple(int(x) for x in c), 0, 0.5, (0, 0, 0), 1)
for c in C:
    p = ((c[[0, 2]] - lo[[0, 2]]) * sc).astype(int); cv2.circle(img, tuple(int(x) for x in p), 2, (0, 0, 255), -1)
cv2.imwrite(str(OUT / "topview.png"), img); cv2.imwrite(str(OUT / "frontview.png"), img2); print(img.shape, img2.shape)
