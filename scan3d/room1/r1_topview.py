#!/usr/bin/env python3
"""debug view: top-down (x,z) + front (x,y) drawing of shell triangles coloured by type, camera path. -> OUT/topview.png"""
import json, sys, os
import cv2
import numpy as np
from r1_common import *  # noqa

TAG = os.environ.get("SURF", ""); SFX = "_" + TAG if TAG else ""
Sf = np.load(OUT / f"surfaces{SFX}.npz"); info = json.loads((OUT / f"surfaces{SFX}.json").read_text())
B = np.load(OUT / "surfaces.npz"); Vb = np.concatenate([B[f"s{k}_V"] for k in range(int(B["n"]))])   # same frame/scale for v0 and closed
kf, T, K, W, H, vm = cams(); C = T[:, :3, 3]
col = {"floor": (60, 140, 200), "wall": (220, 160, 90), "door": (200, 90, 200), "ceiling": (200, 200, 200)}
Vs = [Sf[f"s{k}_V"] for k in range(int(Sf["n"]))]; allV = np.concatenate(Vs + [C, Vb])
lo = allV.min(0) - 0.3; hi = allV.max(0) + 0.3; sc = 90
img = np.full((int((hi[2] - lo[2]) * sc) + 1, int((hi[0] - lo[0]) * sc) + 1, 3), 255, np.uint8)
img2 = np.full((int((hi[1] - lo[1]) * sc) + 1, int((hi[0] - lo[0]) * sc) + 1, 3), 255, np.uint8)
for k, r in enumerate(info["surfaces"]):
    V = Sf[f"s{k}_V"]; F = Sf[f"s{k}_F"]
    for f in F:
        p = ((V[f][:, [0, 2]] - lo[[0, 2]]) * sc).astype(np.int32); cv2.fillPoly(img, [p], col[r["type"]]) if r["type"] in ("wall", "door") else (cv2.polylines(img, [p], True, col["floor"], 1) if r["type"] == "floor" else None)
        q = ((V[f][:, [0, 1]] - lo[[0, 1]]) * sc).astype(np.int32)
        if r["type"] in ("wall", "door") and abs(Sf[f"s{k}_n"][2]) > 0.7:
            cv2.fillPoly(img2, [q], col[r["type"]])
    c = ((V.mean(0)[[0, 2]] - lo[[0, 2]]) * sc).astype(int); cv2.putText(img, str(k), tuple(int(x) for x in c), 0, 0.5, (0, 0, 0), 1)
    c = ((V.mean(0)[[0, 1]] - lo[[0, 1]]) * sc).astype(int)
    if r["type"] in ("wall", "door") and abs(Sf[f"s{k}_n"][2]) > 0.7:
        cv2.putText(img2, str(k), tuple(int(x) for x in c), 0, 0.5, (0, 0, 0), 1)
for c in C:
    p = ((c[[0, 2]] - lo[[0, 2]]) * sc).astype(int); cv2.circle(img, tuple(int(x) for x in p), 2, (0, 0, 255), -1)
cv2.putText(img, {"": "v0 (before closure)", "closed": "v1 closed layout (A2)", "closed_v2": "v2 closed + user hint"}.get(TAG, TAG), (10, 30), 0, 0.9, (0, 0, 0), 2)
cv2.imwrite(str(OUT / f"topview{SFX}.png"), img); cv2.imwrite(str(SITE / "room1" / f"topview{SFX or '_v0'}.png"), img); print(img.shape, img2.shape)
