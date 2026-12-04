#!/usr/bin/env python3
"""room1 after-lunch figures (2026-12-04 pm) for room1.html: bleed fix before/after (render 00945 shell panel), holes -> filled for 4 surfaces.
  py.sh r1_pm_figs.py"""
import json
import cv2
import numpy as np
from r1_common import OUT, SITE

D = SITE / "room1"


def label(im, t):
    im = im.copy(); cv2.rectangle(im, (0, 0), (min(im.shape[1], 12 + 11 * len(t)), 24), (0, 0, 0), -1)
    cv2.putText(im, t, (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA); return im


def main():
    # 1. bleed: photo | shell before | shell after (render panels are 480 px wide each)
    for kf in (945, 484, 1207):
        a = cv2.imread(str(D / f"render_closed_v2_{kf:05d}.jpg")); b = cv2.imread(str(D / f"render_closed_v2_bleedfix_{kf:05d}.jpg"))
        if a is None or b is None:
            continue
        w = a.shape[1] // 3
        row = np.hstack([label(a[:, :w], "photo"), label(a[:, 2 * w:], "before (v2)"), label(b[:, 2 * w:], "after (bleed fix)")])
        cv2.imwrite(str(D / f"pm_bleed_{kf:05d}.jpg"), row, [cv2.IMWRITE_JPEG_QUALITY, 88])
    # 2. holes -> filled
    inp = json.loads((OUT / "texture_closed_v2_v3.json").read_text())
    for s in inp["surfaces"]:
        k = s["id"]
        a = cv2.imread(str(OUT / "tex_closed_v2_bleedfix" / f"s{k:02d}_vis.jpg")); b = cv2.imread(str(OUT / "tex_closed_v2_v3" / f"s{k:02d}_vis.jpg"))
        src = cv2.imread(str(OUT / "tex_closed_v2_v3" / f"s{k:02d}_src.png"), cv2.IMREAD_GRAYSCALE)
        if a is None or b is None:
            continue
        c = b.copy(); c[src == 100] = (0.5 * c[src == 100] + [0, 90, 0]).astype(np.uint8); c[src == 200] = (0.5 * c[src == 200] + [90, 0, 90]).astype(np.uint8)
        sc = min(1.0, 900 / max(a.shape[1] * 3, 1), 420 / a.shape[0])
        row = np.hstack([label(cv2.resize(x, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA), t)
                         for x, t in ((a, "before"), (b, "filled"), (c, "green=ObjectClear purple=fallback"))])
        cv2.imwrite(str(D / f"pm_fill_s{k:02d}.jpg"), row, [cv2.IMWRITE_JPEG_QUALITY, 85])
    print("figs done")


if __name__ == "__main__":
    main()
