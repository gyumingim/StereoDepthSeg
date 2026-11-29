#!/usr/bin/env python3
"""compo2 G2 scorer (CPU): the compo_20261129 ruler unchanged. (a), (c) and old (b) = compo/c4_fit.score (imported, not edited);
(b fixed) = compo/c4b_bfix.py logic (visible from >= 1 desk kf by self-occlusion, inside the image, NO mask limit) copied verbatim
into bfix() below; accept = >= 300 gold AND (a) median <= 1.0 cm, p90 <= 3.0 cm AND (b fixed) median <= 1.0 cm AND (c) <= 5 %.
usage: score2.py ARM   ARM in m1 | m1v2 | m2 | m3_s0 | m3_s1 | scan (= baseline scan piece faces, context only)
out: runs/compo2_20261129/obj/<name>/score_<ARM>.json, obj/score_<ARM>.json"""
import sys, time

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from c2common import HARD, NAMES, OUT1, OUT2, desk_kf, load_mesh, now, odir, pts, wjson
import c4_fit  # noqa: E402  (old scorer, read-only import)


def bfix(V, F, p, kfs, TT, K, W, H):
    S, _ = c4_fit.sample(V, F, 30000, 1); vis = np.zeros(len(S), bool)
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
    for k in kfs:
        T = TT[k]; Ti = np.linalg.inv(T); Pc = S @ Ti[:3, :3].T + Ti[:3, 3]; z = Pc[:, 2]
        u = Pc[:, 0] / np.maximum(z, 1e-6) * K[0, 0] + K[0, 2]; v = Pc[:, 1] / np.maximum(z, 1e-6) * K[1, 1] + K[1, 2]
        idx = np.nonzero((z > 0.05) & (u >= 0) & (u < W) & (v >= 0) & (v < H))[0]
        if not len(idx):
            continue
        d = S[idx] - T[:3, 3]; r = np.linalg.norm(d, axis=1)
        th = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(T[:3, 3], d.shape), d / r[:, None]], 1).astype(np.float32)))["t_hit"].numpy()
        vis[idx[np.abs(th - r) < 0.003]] = True
    meas = np.concatenate([p["fit"], p["gold"]]) if len(p["gold"]) else p["fit"]
    db = cKDTree(meas).query(S[vis])[0] if vis.any() else np.zeros(1) + 9
    q = V @ np.linalg.svd(V - V.mean(0), full_matrices=False)[2].T
    return dict(n=int(len(db)), median_cm=round(float(np.median(db)) * 100, 3), p90_cm=round(float(np.percentile(db, 90)) * 100, 3),
                share_over_3cm=round(float((db > 0.03).mean()), 3)), round(float(vis.mean()), 3), \
        np.round(np.percentile(q, 98, 0) - np.percentile(q, 2, 0), 3).tolist()


def mesh_of(arm, nm):
    if arm == "scan":
        b = np.load(OUT1 / "baseline_R.npz"); rows = np.load(OUT1 / "obj" / nm / "scan_piece.npz")["face_rows"]
        if not len(rows):
            return None
        F = b["F"][rows]; u = np.unique(F); r = -np.ones(len(b["V"]), np.int64); r[u] = np.arange(len(u))
        return b["V"][u].astype(np.float64), r[F]
    p = OUT2 / "obj" / nm / f"{arm}.ply"
    return load_mesh(p) if p.exists() else None


def main():
    arm = sys.argv[1]; kfs, TT, K, W, H, sel = desk_kf(); ci = dict(zip(kfs, sel)); res = {}
    for oi, nm in enumerate(NAMES):
        t0 = time.time(); p = pts(nm); m = mesh_of(arm, nm)
        if m is None or len(p["fit"]) < 200:
            res[nm] = dict(hard=nm in HARD, built=False, accept=False, why="no mesh (no measured depth)" if len(p["fit"]) < 200 else "no mesh"); print(nm, "none"); continue
        V, F = m
        sc = c4_fit.score(nm, oi, V, F, p, kfs, TT, K, W, H, ci)
        bf, vis_share, ext = bfix(V, F, p, kfs, TT, K, W, H)
        ng = int(len(p["gold"])); a, c = sc["a_gold_to_mesh"], sc["c_free_space_gold"]
        why = []
        if ng < 300:
            why.append("not measurable on the independent ruler (< 300 gold points)")
        else:
            if not (a["median_cm"] <= 1.0 and a["p90_cm"] <= 3.0):
                why.append(f"(a) {a['median_cm']} / p90 {a['p90_cm']} cm")
            if not bf["median_cm"] <= 1.0:
                why.append(f"(b) {bf['median_cm']} cm")
            if not c["share"] <= 0.05:
                why.append(f"(c) {c['share'] * 100:.1f} %")
        r = dict(hard=nm in HARD, built=True, n_gold=ng, faces=int(len(F)), accept=not why, why="; ".join(why) or "all pass",
                 a_gold_to_mesh=a, b_fixed=bf, b_old_masklimited=sc["b_visible_mesh_to_measured"], visible_share_nomask=vis_share,
                 c_free_space_gold=c, c_free_space_fused_all=sc["c_free_space_fused_all"], size_consistency=sc["size_consistency"],
                 mesh_extent_pca_m=ext, runtime_s=round(time.time() - t0, 1))
        res[nm] = r; wjson(odir(nm) / f"score_{arm}.json", dict(made=now(), arm=arm, object=nm, **r))
        print(nm, "ACCEPT" if r["accept"] else "reject", r["why"], "| a", a.get("median_cm"), a.get("p90_cm"), "b", bf["median_cm"], "c", c["share"], flush=True)
    nh = [n for n in NAMES if n not in HARD]; nacc = sum(res[n]["accept"] for n in nh)
    wjson(OUT2 / "obj" / f"score_{arm}.json", dict(made=now(), arm=arm, rules=__doc__, objects=res, non_hard=len(nh), non_hard_accepted=nacc,
                                                   g2_pass=bool(nacc / len(nh) >= 0.6)))
    print(arm, "non-hard accepted", nacc, "/", len(nh))


if __name__ == "__main__":
    main()
