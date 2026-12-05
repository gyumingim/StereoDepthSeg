#!/usr/bin/env python3
"""mvsa_20261205 side-by-side figures (photo | FFS | MoGe-filled | MVSA | DA3) for the white-wall frames: kf 625 1618 819 3299 + the 2 test
frames with the lowest FFS coverage among those with SAM wall share >= 0.3 (metrics_per_frame.json). One colour range per frame
(turbo, 2..98 % of the MVSA valid depth), invalid = dark grey, Korean labels (malgun.ttf). Second row: |D - D_MVSA| is NOT shown; instead
the BA2 sparse points coloured by relative error of each method (green < 2 %, yellow < 5 %, red >= 5 %).
  python m_figs.py OUT_DIR MVSA_DIR [DA3_DIR] -> OUT_DIR/figs/fig_<kf>.jpg (+ copies to site/mvsa/)
"""
import json, shutil, sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m_common import *  # noqa

FONT = "/mnt/c/Windows/Fonts/malgun.ttf"


def colorize(Z, lo, hi):
    v = np.isfinite(Z) & (Z > 0.05)
    x = np.clip((np.where(v, Z, lo) - lo) / max(hi - lo, 1e-6), 0, 1)
    c = cv2.applyColorMap((255 - x * 255).astype(np.uint8), cv2.COLORMAP_TURBO)[..., ::-1].copy()
    c[~v] = (45, 45, 45); return c


def main():
    outd = Path(sys.argv[1]); mvd = Path(sys.argv[2]); dad = Path(sys.argv[3]) if len(sys.argv) > 3 and Path(sys.argv[3]).exists() else None
    kf, T, K, W, H, vm = cams(); per = json.loads((outd / "metrics_per_frame.json").read_text())
    extra = [r["kf"] for r in sorted(per, key=lambda r: r["ffs_cov"]) if r["wall_share"] >= 0.3 and r["kf"] not in WHITE][:2]
    frames = WHITE + extra; fd = outd / "figs"; fd.mkdir(exist_ok=True); sd = SITE / "mvsa"; sd.mkdir(parents=True, exist_ok=True)
    f1 = ImageFont.truetype(FONT, 22); f2 = ImageFont.truetype(FONT, 17); w, h = W // 2, H // 2; names = []
    for i in frames:
        Zf, mt = ffs(i); Zm, vmo = mogef(i); Zv = np.load(mvd / f"{i:05d}.npz")["Z"]
        P = [("사진", rgb(i), None), ("FFS (스테레오)", None, np.where(mt, Zf, np.nan)), ("MoGe 채움 (c05b3r)", None, np.where(vmo, Zm, np.nan)),
             ("MVSAnywhere", None, Zv)]
        if dad:
            P.append(("DA3-LARGE (포즈 입력)", None, np.load(dad / f"{i:05d}.npz")["Z"]))
        ok = np.isfinite(Zv) & (Zv > 0.05); lo, hi = np.percentile(Zv[ok], [2, 98]) if ok.any() else (0.5, 4)
        Zb = sparse(i, H, W); okb = np.isfinite(Zb) & vm; yb, xb = np.nonzero(okb)
        canvas = Image.new("RGB", (w * len(P), 2 * h + 98), (255, 255, 255)); dr = ImageDraw.Draw(canvas)
        for k, (name, im, Z) in enumerate(P):
            top = im if im is not None else colorize(Z, lo, hi); canvas.paste(Image.fromarray(cv2.resize(top, (w, h), interpolation=cv2.INTER_AREA)), (k * w, 34))
            bot = (rgb(i) * 0.45).astype(np.uint8)
            if Z is not None:
                Zc = np.where(vm, Z, np.nan); cov = np.isfinite(Zc).sum() / vm.sum(); e = np.abs(Z[yb, xb] - Zb[yb, xb]) / Zb[yb, xb]
                for y, x, ee in zip(yb, xb, e):
                    col = (110, 110, 110) if not np.isfinite(ee) else ((40, 220, 40) if ee < 0.02 else ((240, 220, 0) if ee < 0.05 else (240, 40, 40)))
                    cv2.circle(bot, (int(x), int(y)), 3, col, -1)
                fin = e[np.isfinite(e)]; lab = f"{name}  유효 {cov * 100:.0f}%"
                sub = f"BA2 점 {len(fin)}/{len(e)}개, 오차 중앙값 {np.median(fin) * 100:.1f}%" if len(fin) else f"BA2 점 0/{len(e)}개"
            else:
                for y, x in zip(yb, xb):
                    cv2.circle(bot, (int(x), int(y)), 3, (200, 200, 200), -1)
                lab = f"{name}  (kf {i})"; sub = f"BA2 점 {len(yb)}개"
            canvas.paste(Image.fromarray(cv2.resize(bot, (w, h), interpolation=cv2.INTER_AREA)), (k * w, 34 + h + 4))
            dr.text((k * w + 6, 4), lab, font=f1, fill=(0, 0, 0)); dr.text((k * w + 6, 2 * h + 44), sub, font=f2, fill=(0, 0, 0))
        dr.text((6, 2 * h + 70), f"위: 깊이 (가까움=빨강 … 멀리=파랑, {lo:.1f}–{hi:.1f} m, 회색=깊이 없음)   아래: BA2 점의 깊이 오차 (초록 <2 %, 노랑 <5 %, 빨강 ≥5 %, 회색 = 그 방법은 깊이 없음)", font=f2, fill=(0, 0, 0))
        p = fd / f"fig_{i:05d}.jpg"; canvas.save(p, quality=88); shutil.copy(p, sd / p.name); names.append(p.name)
        print("fig", i, f"range {lo:.2f}-{hi:.2f} m", flush=True)
    jdump(dict(frames=frames, files=names, rule=__doc__), fd / "figs.json")


if __name__ == "__main__":
    main()
