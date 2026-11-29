#!/usr/bin/env python3
"""compo step 0 (CPU): desk keyframes, region R, input sanity (fused vs gold per pixel, neighbour-kf consistency), baseline crop.
out: region.json, baseline_R.npz (baseline w9 mesh faces inside R, with UV; texture stays in the GLB)."""
import cv2
import numpy as np
from scipy.spatial import cKDTree

from common import OUT, BASE_GLB, FUSED, GOLD, DUMP, desk_kf, fused, gold, lift, cams, now, wjson


def main():
    kfs, TT, K, W, H, sel = desk_kf()
    pts = []
    for k in kfs:
        pts.append(lift(fused(k), K, TT[k])[::7])
    P = np.concatenate(pts)
    lo = np.percentile(P, 2, 0) - 0.10; hi = np.percentile(P, 98, 0) + 0.10
    # sanity 1: fused vs gold on the same pixels (gold 480x270)
    san = {}
    d_all = []
    for k, ci in zip(kfs, sel):
        Zf = cv2.resize(fused(k), (W // 2, H // 2), interpolation=cv2.INTER_NEAREST); Zg = gold(ci)
        m = (Zf > 0) & (Zg > 0); d_all.append((Zg[m] - Zf[m]) / Zf[m])
    d = np.concatenate(d_all)
    san["gold_minus_fused_rel"] = dict(median=float(np.median(d)), mad=float(np.median(np.abs(d - np.median(d)))), n=int(len(d)),
                                       p90_abs=float(np.percentile(np.abs(d), 90)))
    # sanity 2: neighbour keyframe consistency (points of kf i vs kf i+1 in world)
    nn = []
    for a, b in zip(kfs[:-1], kfs[1:]):
        A = lift(fused(a), K, TT[a])[::5]; B = lift(fused(b), K, TT[b])[::5]
        dd = cKDTree(B).query(A, distance_upper_bound=0.1)[0]; nn.append(float(np.median(dd[np.isfinite(dd)])))
    san["neighbour_kf_nn_median_m"] = dict(median=float(np.median(nn)), max=float(np.max(nn)))
    # sanity 3: units / gravity: floor = most populated low plane? report extents
    san["extent_m"] = (hi - lo).tolist()
    # baseline crop
    from gsm_eval2 import load_mesh
    V, F, UV, tex = load_mesh(BASE_GLB)
    C = V[F].mean(1); inR = np.all((C >= lo) & (C <= hi), 1)
    np.savez_compressed(OUT / "baseline_R.npz", V=V, F=F[inR], UV=UV, fidx=np.nonzero(inR)[0])
    wjson(OUT / "region.json", dict(made=now(), kf=kfs, cam_index=sel, n_kf=len(kfs), lo=lo.tolist(), hi=hi.tolist(),
                                     rule="2-98 percentile of fused points (Z<=4 m, F==1) of the desk kf, +0.10 m, world frame of ba2 cams",
                                     inputs=dict(fused=str(FUSED), gold=str(GOLD), cams=str(DUMP / "cams.npz"), baseline=str(BASE_GLB)),
                                     baseline_faces_total=int(len(F)), baseline_faces_in_R=int(inR.sum()), tex_shape=list(tex.shape), sanity=san))
    print(open(OUT / "region.json").read())


if __name__ == "__main__":
    main()
