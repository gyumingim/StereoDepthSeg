#!/usr/bin/env python3
"""room1 phase A step 2a (2026-12-04): one plane per SAM planar SEGMENT (instance) per keyframe. CPU only.
  segment = SAM 3.1 floor/wall/ceiling/door instance (c05pl/sam_masks, score >= .5; overlaps -> highest score), minus the dilated (15x15)
            union of all furniture masks (c05pl/sam_furn) and person masks, minus window masks (glass depth unreliable); keep if >= 1500 px.
  points  = FFS F == 1 inside the 3-px-eroded segment (every 2nd px in x, y) + BA2 sparse px inside it, back-projected with BA2 poses.
  plane   = RANSAC (300 it, tol 2 cm) + LSQ refit on inliers -> 'own plane' if >= 120 inliers and inlier share >= 0.6, else no own plane.
Out: OUT/segs.npz (per segment meta + up to 4000 inlier points each), OUT/segs.json (counts, timing).
  py.sh r1_segs.py
"""
import time
import cv2
import numpy as np
from r1_common import *  # noqa

MIN_PX, MIN_INL, MIN_SHARE, TOL = 1500, 120, 0.6, 0.02


def seg_masks(i, H, W, cls, inst, icls):
    """deterministic segment masks for keyframe i: list of (j, cls, mask)."""
    rm = object_union(i, H, W) | window_mask(i, H, W)
    out = []
    for j in range(len(icls)):
        m = (inst == j) & ~rm
        if m.sum() >= MIN_PX:
            out.append((j, icls[j], m))
    return out


def main():
    kf, T, K, W, H, vm = cams(); rng = np.random.default_rng(0); t0 = time.time()
    meta = []; pts = []; pseg = []; k3 = np.ones((7, 7), np.uint8)
    sub = np.zeros((H, W), bool); sub[::2, ::2] = True
    for ci, i in enumerate(kf):
        cls, inst, icls, sc = planar_label(i, H, W)
        Z, mt = ffs_load(i); Zs = sparse_load(i, H, W)
        for j, c, m in seg_masks(i, H, W, cls, inst, icls):
            me = cv2.erode(m.astype(np.uint8), k3).astype(bool) & vm
            P = []
            for sel, ZZ in ((me & mt & sub, Z), (me & np.isfinite(Zs), Zs)):
                ys, xs = np.nonzero(sel)
                if len(ys):
                    P.append(backproject(ys, xs, ZZ[ys, xs], T[ci], K))
            P = np.concatenate(P) if P else np.zeros((0, 3))
            rec = dict(ci=ci, kf=int(i), j=int(j), cls=int(c), score=float(sc[j]), area_px=int(m.sum()), n_pts=int(len(P)),
                       own=False, n=[0, 0, 0], o=0.0, n_inl=0, rms_cm=-1.0)
            if len(P) >= MIN_INL:
                n, o, inl = ransac_plane(P, rng, 300, TOL)
                if n is not None and inl.sum() >= MIN_INL and inl.mean() >= MIN_SHARE:
                    C = T[ci][:3, 3]
                    if C @ n + o < 0:   # orient toward the camera that saw it
                        n, o = -n, -o
                    d = P[inl] @ n + o
                    rec.update(own=True, n=n.tolist(), o=float(o), n_inl=int(inl.sum()), rms_cm=float(np.sqrt(np.mean(d ** 2)) * 100))
                    Q = P[inl]
                else:
                    Q = P
            else:
                Q = P
            if len(Q) > 4000:
                Q = Q[rng.choice(len(Q), 4000, replace=False)]
            pts.append(Q.astype(np.float32)); pseg.append(np.full(len(Q), len(meta), np.int32)); meta.append(rec)
        if ci % 50 == 0:
            print(f"segs {ci}/{len(kf)} n_seg {len(meta)} own {sum(r['own'] for r in meta)} {time.time() - t0:.0f}s", flush=True)
    keys = list(meta[0].keys())
    arr = {k: np.array([r[k] for r in meta]) for k in keys}
    np.savez_compressed(OUT / "segs.npz", P=np.concatenate(pts), pseg=np.concatenate(pseg), **arr)
    cnt = {}
    for r in meta:
        g = [k for k, v in CLS.items() if v == r["cls"]][0]; cnt.setdefault(g, [0, 0]); cnt[g][0] += 1; cnt[g][1] += int(r["own"])
    info = dict(made=time.strftime("%F %T"), script=__file__, n_kf=len(kf), n_seg=len(meta), per_class_total_own=cnt,
                rule=dict(min_px=MIN_PX, min_inl=MIN_INL, min_share=MIN_SHARE, tol_m=TOL, furn_dil_px=FURN_DIL, ransac_it=300),
                inputs=dict(planar=str(SAM_PLANAR), furn=str(SAM_FURN), extra=str(SAM_EXTRA), ffs=str(FFS), sparse=str(SPARSE), cams=str(DUMP / "cams.npz")),
                runtime_s=round(time.time() - t0, 1))
    jdump(info, OUT / "segs.json"); print("DONE", info, flush=True)


if __name__ == "__main__":
    main()
