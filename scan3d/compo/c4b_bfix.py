#!/usr/bin/env python3
"""compo: bug fix of G2 (b) after the independent number check (2026-11-29).
c4_fit.score() limited the 'visible mesh samples' to pixels inside the object mask, so mesh parts outside the silhouette were never
penalised (power_strip seed 0 = a 39 cm slab was accepted). GATE v2 (b) says: visible mesh samples (faces visible from the desk kf)
-> nearest measured point. Fixed here: samples visible (self-occlusion only) and inside the image in >= 1 desk kf, NO mask limit.
Also reports whole-mesh 2-98 % extents vs measured-point extents. Re-decides accept with the fixed (b); (a), (c) unchanged.
out: obj/fit_bfix.json"""
import json

import numpy as np
import open3d as o3d
import trimesh
from scipy.spatial import cKDTree

from common import OUT, desk_kf, now, wjson
from c4_fit import sample, NAMES, HARD


def main():
    kfs, TT, K, W, H, sel = desk_kf(); fit = json.loads((OUT / "obj/fit.json").read_text())["objects"]; res = {}
    for nm in NAMES:
        pts = np.load(OUT / "obj" / nm / "points.npz"); res[nm] = {}
        for sd in (0, 1):
            p = OUT / "obj" / nm / f"fitted_s{sd}.ply"
            if not p.exists():
                continue
            m = trimesh.load(p, process=False); V, F = np.asarray(m.vertices), np.asarray(m.faces)
            sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
            S, _ = sample(V, F, 30000, 1); vis = np.zeros(len(S), bool)
            for k in kfs:
                T = TT[k]; Ti = np.linalg.inv(T); Pc = S @ Ti[:3, :3].T + Ti[:3, 3]; z = Pc[:, 2]
                u = Pc[:, 0] / np.maximum(z, 1e-6) * K[0, 0] + K[0, 2]; v = Pc[:, 1] / np.maximum(z, 1e-6) * K[1, 1] + K[1, 2]
                idx = np.nonzero((z > 0.05) & (u >= 0) & (u < W) & (v >= 0) & (v < H))[0]
                if not len(idx):
                    continue
                d = S[idx] - T[:3, 3]; r = np.linalg.norm(d, axis=1)
                th = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(T[:3, 3], d.shape), d / r[:, None]], 1).astype(np.float32)))["t_hit"].numpy()
                vis[idx[np.abs(th - r) < 0.003]] = True
            meas = np.concatenate([pts["fit"], pts["gold"]]) if len(pts["gold"]) else pts["fit"]
            db = cKDTree(meas).query(S[vis])[0]
            ext = lambda P: (np.percentile(P, 98, 0) - np.percentile(P, 2, 0))  # noqa: E731
            E = np.linalg.svd(V - V.mean(0), full_matrices=False)[2]
            o = fit[nm][f"s{sd}"]; a, c = o["a_gold_to_mesh"], o["c_free_space_gold"]
            b_ok = bool(np.median(db) <= 0.01)
            acc = bool(len(pts["gold"]) >= 300 and a["median_cm"] <= 1.0 and a["p90_cm"] <= 3.0 and b_ok and c["share"] <= 0.05)
            res[nm][f"s{sd}"] = dict(b_fixed=dict(n=int(len(db)), median_cm=round(float(np.median(db)) * 100, 3), p90_cm=round(float(np.percentile(db, 90)) * 100, 3),
                                                  share_over_3cm=round(float((db > 0.03).mean()), 3)),
                                     visible_share=round(float(vis.mean()), 3), mesh_extent_pca_m=np.round(ext((V - V.mean(0)) @ E.T), 3).tolist(),
                                     measured_extent_in_mesh_pca_m=np.round(ext((pts["fit"] - V.mean(0)) @ E.T), 3).tolist(),
                                     accept_old=o["accept"], accept_fixed=acc)
            print(nm, sd, res[nm][f"s{sd}"], flush=True)
        if "s0" in res[nm] and "s1" in res[nm]:
            res[nm]["seed_flip_fixed"] = res[nm]["s0"]["accept_fixed"] != res[nm]["s1"]["accept_fixed"]
    nh = [n for n in NAMES if n not in HARD]; nacc = sum(res[n].get("s0", {}).get("accept_fixed", False) for n in nh)
    wjson(OUT / "obj/fit_bfix.json", dict(made=now(), rules=__doc__, objects=res, non_hard_accepted_s0=nacc,
                                          non_hard_accepted_s1=sum(res[n].get("s1", {}).get("accept_fixed", False) for n in nh), g2_pass=bool(nacc / len(nh) >= 0.6)))


if __name__ == "__main__":
    main()
