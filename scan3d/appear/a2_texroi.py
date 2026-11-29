#!/usr/bin/env python3
"""appear_20261129 a2 (CPU): texture-space ROI rulers of textured maps on the fixed ROI points of a1 (roi/rois.npz).
Per map (GLB): each ROI point takes the closest surface point of THAT map's mesh (<= 3 cm, else 'missing'), texture colour bilinear.
  W_tex (wall blotch)   = mean over white-wall patches of the std of luminance after removing a least-squares plane a + b u + c v
                          (patch coordinates in m; removes smooth lighting gradients, keeps blotches / seam steps / noise).
  wall_mean_lum         = mean luminance over all wall points (for the 'brightness change' check).
  bright_share          = share of dark-ROI points with luminance > Tb (rois.json; Tb = photo median + 2 x 1.4826 MAD), also desk_top only.
  dark_mean_lum         = mean luminance over the dark ROI.
Photo reference (same points, no map): W_photo_kfmed = W of the per-point photo median (keyframes), I_kf = mean over patches of the
  std across keyframes of the patch-mean luminance / its mean (exposure inconsistency of the inputs), and the photo bright_share.
  python a2_texroi.py OUT.json name=GLB [name=GLB ...]
"""
import sys

import numpy as np

from common import OUT, load_glb, luma, now, scene, tex_lookup, wjson


def detrended_std(L, u, v):
    A = np.c_[np.ones_like(u), u, v]; c, *_ = np.linalg.lstsq(A, L, rcond=None); return float(np.std(L - A @ c))


def wall_metric(L, R, ok=None):
    ok = np.ones(len(L), bool) if ok is None else ok; s = []
    for p in np.unique(R["wall_cell"]):
        m = (R["wall_cell"] == p) & ok & np.isfinite(L)
        if m.sum() >= 100:
            s.append(detrended_std(L[m], R["wall_u"][m], R["wall_v"][m]))
    return float(np.mean(s)) if s else None, s


def kf_inconsistency(R):
    pt, vw, lu = R["wall_s_pt"], R["wall_s_view"], R["wall_s_lum"]; cellp = R["wall_cell"][pt]; out = []
    for p in np.unique(R["wall_cell"]):
        m = cellp == p; key = vw[m]; vals = lu[m]
        uv, inv = np.unique(key, return_inverse=True)
        sums = np.bincount(inv, vals); cnt = np.bincount(inv); mean = sums / cnt; mean = mean[cnt >= 50]
        if len(mean) >= 3:
            out.append(float(mean.std() / mean.mean()))
    return float(np.mean(out)), len(out)


def main():
    import json
    import open3d as o3d
    outp = sys.argv[1]; maps = dict(s.split("=", 1) for s in sys.argv[2:])
    R = dict(np.load(OUT / "roi/rois.npz")); rj = json.loads((OUT / "roi/rois.json").read_text()); Tb = rj["dark"]["Tb"]
    res = dict(made=now(), script=__file__, rules=__doc__, inputs=dict(rois=str(OUT / "roi/rois.npz"), maps=maps), Tb=Tb, maps={})
    w_ph, _ = wall_metric(R["wall_medlum"].astype(np.float64), R)
    ik, nk = kf_inconsistency(R)
    res["photo"] = dict(W_photo_kfmed=w_ph, I_kf=ik, I_kf_patches=nk, wall_mean_lum=float(R["wall_medlum"].mean()),
                        bright_share=float((R["dark_medlum"] > Tb).mean()), bright_share_desk=float((R["dark_medlum"][R["dark_desk"]] > Tb).mean()),
                        dark_mean_lum=float(R["dark_medlum"].mean()))
    for nm, g in maps.items():
        V, F, UV, tex = load_glb(g); sc = scene(V, F); o = {}
        for roi in ("wall", "dark"):
            P = R[f"{roi}_P"]; r = sc.compute_closest_points(o3d.core.Tensor(P.astype(np.float32)))
            Q = r["points"].numpy(); pid = r["primitive_ids"].numpy().astype(np.int64); buv = r["primitive_uvs"].numpy()
            ok = np.linalg.norm(Q - P, axis=1) <= 0.03
            L = np.full(len(P), np.nan); L[ok] = luma(tex_lookup(tex, UV, F, pid[ok], buv[ok]))
            o[roi] = (L, ok)
        Lw, okw = o["wall"]; Ld, okd = o["dark"]
        W, per = wall_metric(Lw, R, okw)
        res["maps"][nm] = dict(W_tex=W, W_tex_patches=len(per), W_tex_per_patch=[round(x, 3) for x in per], wall_mean_lum=float(np.nanmean(Lw)),
                               wall_missing=float(1 - okw.mean()), bright_share=float((Ld[okd] > Tb).mean()),
                               bright_share_desk=float((Ld[okd & R["dark_desk"]] > Tb).mean()), dark_mean_lum=float(np.nanmean(Ld)),
                               dark_missing=float(1 - okd.mean()))
        print(nm, {k: v for k, v in res["maps"][nm].items() if k != "W_tex_per_patch"}, flush=True)
    wjson(outp, res); print("photo", res["photo"])


if __name__ == "__main__":
    main()
