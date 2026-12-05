#!/usr/bin/env python3
"""mvsa plane_v1 before/after figures (CPU). Per keyframe: columns photo | raw MVSA | MVSA + planes + edges; rows: depth (turbo, one range
per frame = 2..98 % of raw MVSA), depth-derived shading (normals from the back-projected depth, lambert with light = view direction:
bumps / steps on flat walls and flying edge px are visible), and in the photo column the change map (green = snapped to a plane, blue =
edge px re-assigned to its SAM side, red = dropped mixed / cross-view, grey = kept). Korean labels (malgun.ttf).
  python p_figs.py DEPTH_PE_DIR OUT_DIR KF,KF,.. [crop x0,y0,x1,y1 per kf as KF:x0,y0,x1,y1 ...]  -> OUT_DIR/pfig_<kf>.jpg (+ copy to site/mvsa/)
"""
import shutil, sys
from pathlib import Path
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m_common import *  # noqa
from m_figs import colorize

FONT = "/mnt/c/Windows/Fonts/malgun.ttf"


def shade(Z, K):
    H, W = Z.shape; ys, xs = np.mgrid[0:H, 0:W]; X = (xs - K[0, 2]) / K[0, 0] * Z; Y = (ys - K[1, 2]) / K[1, 1] * Z
    P = np.stack([X, Y, Z], -1); dx = np.zeros_like(P); dy = np.zeros_like(P)
    dx[:, 1:-1] = P[:, 2:] - P[:, :-2]; dy[1:-1] = P[2:] - P[:-2]; n = np.cross(dx, dy); n /= np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-12)
    v = P / np.maximum(np.linalg.norm(P, axis=-1, keepdims=True), 1e-12); s = np.abs((n * v).sum(-1))
    out = (np.clip(s, 0, 1) * 215 + 25).astype(np.uint8); out[~(np.isfinite(s) & np.isfinite(Z))] = 0
    return np.repeat(out[..., None], 3, -1)


def main():
    ped = Path(sys.argv[1]); outd = Path(sys.argv[2]); outd.mkdir(parents=True, exist_ok=True); kfs = [int(x) for x in sys.argv[3].split(",")]
    crops = {int(a.split(":")[0]): [int(v) for v in a.split(":")[1].split(",")] for a in sys.argv[4:]}
    kf, T, K, W, H, vm = cams(); f1 = ImageFont.truetype(FONT, 21); f2 = ImageFont.truetype(FONT, 16); sd = SITE / "mvsa"
    for i in kfs:
        Zr = np.load(OUT / "depth_all" / f"{i:05d}.npz")["Z"].astype(np.float64); f = np.load(ped / f"{i:05d}.npz"); Zn = f["Z"].astype(np.float64); C = f["C"]
        ok = np.isfinite(Zr) & (Zr > 0.05); lo, hi = np.percentile(Zr[ok], [2, 98])
        x0, y0, x1, y1 = crops.get(i, [0, 0, W, H]); cw, ch = x1 - x0, y1 - y0; sc = min(480 / cw, 300 / ch); w, h = int(cw * sc), int(ch * sc)
        ph = rgb(i); chg = (ph * 0.35).astype(np.uint8); chg[C == 1] = (120, 120, 120); chg[np.isin(C, [3, 4, 9])] = (150, 150, 150)
        chg[C == 2] = (40, 200, 60); chg[C == 5] = (40, 120, 255); chg[np.isin(C, [6, 7, 10])] = (240, 40, 40)
        cols = [("사진", ph, "변화: 초록=면에 붙임, 파랑=가장자리 재배정, 빨강=버림", chg), ("MVSA 원본", colorize(Zr, lo, hi), "음영 (면의 울퉁불퉁 · 날린 점)", shade(Zr, K)),
                ("MVSA + 면 + SAM 가장자리", colorize(Zn, lo, hi), "음영", shade(Zn, K))]
        cv_ = Image.new("RGB", (w * 3, 2 * h + 96), (255, 255, 255)); dr = ImageDraw.Draw(cv_)
        crop = lambda a: cv2.resize(a[y0:y1, x0:x1], (w, h), interpolation=cv2.INTER_AREA)
        for k, (t1, a1, t2, a2) in enumerate(cols):
            cv_.paste(Image.fromarray(crop(a1)), (k * w, 30)); cv_.paste(Image.fromarray(crop(a2)), (k * w, 60 + h))
            dr.text((k * w + 6, 4), t1 if k else f"{t1} kf {i}", font=f1, fill=(0, 0, 0)); dr.text((k * w + 6, 36 + h), t2, font=f2, fill=(0, 0, 0))
        dr.text((6, 2 * h + 68), f"깊이 색: 가까움=빨강 … 멀리=파랑 ({lo:.1f}–{hi:.1f} m), 회색=깊이 없음" + (f"   (확대 영역 x {x0}–{x1}, y {y0}–{y1})" if i in crops else ""), font=f2, fill=(0, 0, 0))
        p = outd / f"pfig_{i:05d}.jpg"; cv_.save(p, quality=88); shutil.copy(p, sd / p.name); print("fig", p, flush=True)


if __name__ == "__main__":
    main()
