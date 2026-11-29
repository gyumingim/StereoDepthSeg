#!/usr/bin/env python3
"""realism_20261129 c05 input: FFS fused depth + MoGe-2 depth ONLY on FFS-empty pixels (gsm_train fused format Z, F, S).
F = 1 / Z / S: unchanged ffsonly_ba2/fused (FFS).  F = 2 (AI fill, trained with --fill-w weight, baseline 0.1): pixels with F == 0,
valid undistorted area, finite MoGe-2 (Ruicheng/moge-2-vitl-normal, MIT; depth_moge_n made 11-25 on the same 494 keyframes / Kr)
depth with Z <= 6 m; Z = s_view * Z_moge, s_view = median(Z_ffs / Z_moge) over the view's FFS pixels (>= 2000 px, else the view gets no
fill). Also dropped: fill pixels within 3 px of an FFS-empty/FFS edge whose scaled MoGe depth differs from the FFS neighbour by > 20 %.
CPU only. Writes OUT/<kf>.npz + OUT/meta.json.   python r_fuse_moge.py OUT
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

V2 = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2"
FUSED = V2 / "ffsonly_ba2/fused"; MOGE = V2 / "depth_moge_n"; DUMP = V2 / "ba_partners2/run/dump_ba"


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    c = np.load(DUMP / "cams.npz"); kf = c["kf"]; W, H = [int(v) for v in c["size"]]
    mx, my = cv2.initUndistortRectifyMap(c["K"], c["dist"], None, c["Kr"], (W, H), cv2.CV_32FC1)
    vm = cv2.erode(((mx >= 0) & (mx <= W - 1) & (my >= 0) & (my <= H - 1)).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
    st = []
    for i in kf:
        f = np.load(FUSED / f"{i:05d}.npz"); Z, F, S = f["Z"].copy(), f["F"].copy(), f["S"]
        Zm = np.load(MOGE / f"{i:05d}.npz")["Z"].astype(np.float64)
        ff = (F == 1) & np.isfinite(Z) & np.isfinite(Zm) & (Zm > 0.05)
        s = float(np.median(Z[ff] / Zm[ff])) if ff.sum() >= 2000 else np.nan
        n_fill = 0
        if np.isfinite(s):
            Zs = s * Zm
            fill = (F == 0) & vm & np.isfinite(Zs) & (Zs > 0.1) & (Zs <= 6.0)
            # edge consistency with neighbouring FFS depth (dilated FFS depth max/min within 3 px)
            Zf0 = np.where(F == 1, Z, 0).astype(np.float32)
            near = cv2.dilate((F == 1).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool) & fill
            Zn = cv2.dilate(Zf0, np.ones((7, 7), np.uint8))
            bad = near & (np.abs(Zs - Zn) > 0.2 * np.maximum(Zn, 1e-3))
            fill &= ~bad
            Z = np.where(fill, Zs, Z).astype(np.float32); F = np.where(fill, 2, F).astype(np.uint8); n_fill = int(fill.sum())
        np.savez_compressed(out / f"{i:05d}.npz", Z=Z, F=F, S=S)
        st.append(dict(kf=int(i), scale=s, ffs=float((F == 1).mean()), fill=n_fill / F.size))
    sc = np.array([x["scale"] for x in st], float)
    meta = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, inputs=dict(fused=str(FUSED), moge=str(MOGE), cams=str(DUMP / "cams.npz")),
                n_kf=len(st), scale_median=float(np.nanmedian(sc)), scale_p10_p90=[float(np.nanpercentile(sc, 10)), float(np.nanpercentile(sc, 90))],
                views_no_scale=int(np.isnan(sc).sum()), ffs_share=float(np.mean([x["ffs"] for x in st])), fill_share=float(np.mean([x["fill"] for x in st])),
                per_view=st)
    (out / "meta.json").write_text(json.dumps(meta, indent=1)); print(json.dumps({k: v for k, v in meta.items() if k not in ("per_view", "rules")}))


if __name__ == "__main__":
    main()
