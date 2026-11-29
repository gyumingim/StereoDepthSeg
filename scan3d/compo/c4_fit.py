#!/usr/bin/env python3
"""compo step 4 (CPU): fit each generated mesh (seed 0 and 1) to the object's measured points with similarity ICP, score, accept/reject.
Fit (fixed in GATE v2): isotropic scale; init = gravity-aware: 24 cube rotations x 12 yaw steps about world gravity (+y, ba2 frame is
y-down), scale init from PCA extents; coarse 8 its each, best 5 refined 60 its; trimmed (keep 80 % closest target points).
Fit data = cleaned fused points (fit). Score (GATE v2/v3):
  (a) gold -> mesh surface: median, p90 (independent; needs >= 300 gold points, else "not measurable", secondary = fused odd-kf
      points after a refit on even-kf points; not independent)
  (b) visible mesh samples (visible from a desk kf, inside the object mask) -> nearest measured point (fit cloud U gold): median
  (c) free space: gold pixels inside the mask where mesh depth < gold - 2 cm, share (also: all fused pixels where the mesh is hit)
  size consistency (not pass/fail): 2-98 percentile extents of visible mesh samples vs fused points, in the fitted mesh's PCA frame
accept = (a) median <= 1.0 cm and p90 <= 3.0 cm and (b) <= 1.0 cm and (c) <= 5 %.
out: obj/<name>/fit_s<seed>.json, fitted_s<seed>.ply (world frame, decimated <= 30k faces), obj/fit.json"""
import json, sys, time

import cv2
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from common import OUT, desk_kf, fused, gold, now, wjson

LIFT = json.loads((OUT / "obj/lift.json").read_text())
SEG = OUT / "seg2"
NAMES = json.loads((SEG / "seg.json").read_text())["names"]
HARD = {"chair_black", "cable"}


def load_gen(p, nmax=30000):
    m = o3d.io.read_triangle_mesh(str(p)); m.remove_duplicated_vertices(); m.remove_unreferenced_vertices()
    if len(m.triangles) > nmax:
        m = m.simplify_quadric_decimation(nmax)
    m.remove_degenerate_triangles(); m.compute_triangle_normals()
    return np.asarray(m.vertices, np.float64), np.asarray(m.triangles, np.int64)


def sample(V, F, n, seed=0):
    rng = np.random.default_rng(seed); A = np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1) / 2
    fi = rng.choice(len(F), n, p=A / A.sum()); r1, r2 = rng.random(n), rng.random(n); s = np.sqrt(r1)
    P = (1 - s)[:, None] * V[F[fi, 0]] + (s * (1 - r2))[:, None] * V[F[fi, 1]] + (s * r2)[:, None] * V[F[fi, 2]]
    return P, fi


def umeyama(src, dst):
    ms, md = src.mean(0), dst.mean(0); S, D = src - ms, dst - md
    U, sg, Vt = np.linalg.svd(D.T @ S / len(src)); E = np.eye(3); E[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ E @ Vt; s = (sg * np.diag(E)).sum() / (S ** 2).sum() * len(src); t = md - s * R @ ms
    return s, R, t


def icp(Ms, tree, tgt, s, R, t, its, trim=0.8):
    """target -> model correspondences (target is partial). model points Ms in model frame; transform x_w = s R x_m + t."""
    for _ in range(its):
        q = (tgt - t) @ R / s                       # target into model frame
        d, j = tree.query(q); keep = d <= np.quantile(d, trim)
        s, R, t = umeyama(Ms[j[keep]], tgt[keep])
    q = (tgt - t) @ R / s; d, _ = tree.query(q); d = d * s
    return s, R, t, float(np.mean(np.sort(d)[:int(len(d) * trim)]))


def fit(V, F, tgt):
    Ms, _ = sample(V, F, 20000); tree = cKDTree(Ms)
    rng = np.random.default_rng(0); T = tgt[rng.choice(len(tgt), min(6000, len(tgt)), replace=False)]
    ev_t = np.linalg.svd(T - T.mean(0), full_matrices=False)[1]; ev_m = np.linalg.svd(Ms - Ms.mean(0), full_matrices=False)[1]
    s0 = float(np.median(ev_t[:2] / ev_m[:2])) * np.sqrt(len(Ms) / len(T))
    cube = Rotation.create_group("O").as_matrix()
    cands = []
    for C in cube:
        for yaw in np.arange(12) * np.pi / 6:
            R = Rotation.from_rotvec([0, yaw, 0]).as_matrix() @ C
            t = T.mean(0) - s0 * R @ Ms.mean(0)
            cands.append(icp(Ms, tree, T, s0, R, t, 8))
    cands.sort(key=lambda c: c[3]); best = None
    for c in cands[:5]:
        r = icp(Ms, tree, T, c[0], c[1], c[2], 60)
        if best is None or r[3] < best[3]:
            best = r
    return best


def dist_to_mesh(Vw, F, P):
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(Vw.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
    return sc.compute_distance(o3d.core.Tensor(P.astype(np.float32))).numpy().astype(np.float64), sc


def stats(d):
    return dict(n=int(len(d)), median_cm=round(float(np.median(d)) * 100, 3), p90_cm=round(float(np.percentile(d, 90)) * 100, 3)) if len(d) else dict(n=0)


def score(nm, oi, Vw, F, pts, kfs, TT, K, W, H, ci):
    gold_p = pts["gold"]; fit_p = pts["fit"]
    da, sc = dist_to_mesh(Vw, F, gold_p) if len(gold_p) else (np.zeros(0), None)
    if sc is None:
        _, sc = dist_to_mesh(Vw, F, fit_p[:10])
    # visible samples
    S, _ = sample(Vw, F, 30000, 1); vis = np.zeros(len(S), bool)
    w2, h2 = W // 2, H // 2; K2 = K.copy(); K2[:2] /= 2
    fs_viol, fs_n, fa_viol, fa_n = 0, 0, 0, 0
    vv, uu = np.mgrid[0:h2, 0:w2]
    ray = np.stack([(uu + 0.5 - K2[0, 2]) / K2[0, 0], (vv + 0.5 - K2[1, 2]) / K2[1, 1], np.ones((h2, w2))], -1).reshape(-1, 3)
    for k in kfs:
        T = TT[k]; Ti = np.linalg.inv(T); L = cv2.imread(str(SEG / "labels" / f"{k:05d}.png"), 0)
        m2 = cv2.resize((L == oi + 1).astype(np.uint8), (w2, h2), interpolation=cv2.INTER_NEAREST).astype(bool)
        Pc = S @ Ti[:3, :3].T + Ti[:3, 3]; z = Pc[:, 2]; u = Pc[:, 0] / np.maximum(z, 1e-6) * K2[0, 0] + K2[0, 2]; v = Pc[:, 1] / np.maximum(z, 1e-6) * K2[1, 1] + K2[1, 2]
        ok = (z > 0.05) & (u >= 0) & (u < w2) & (v >= 0) & (v < h2)
        idx = np.nonzero(ok)[0]
        if len(idx):
            inm = m2[v[idx].astype(int), u[idx].astype(int)]; idx = idx[inm]
        if len(idx):
            d = S[idx] - T[:3, 3]; r = np.linalg.norm(d, axis=1)
            hit = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(T[:3, 3], d.shape), d / r[:, None]], 1).astype(np.float32)))["t_hit"].numpy()
            vis[idx[np.abs(hit - r) < 0.003]] = True
        # free space: mesh depth image at 480x270
        d = ray @ T[:3, :3].T
        th = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(T[:3, 3], d.shape), d / np.linalg.norm(d, axis=1, keepdims=True)], 1).astype(np.float32)))["t_hit"].numpy()
        zm = (th / np.linalg.norm(ray, axis=1)).reshape(h2, w2); hitm = np.isfinite(zm)
        G = gold(ci[k]) * GSCALE; mm = m2 & hitm & (G > 0); fs_n += mm.sum(); fs_viol += (zm[mm] < G[mm] - 0.02).sum()
        Zf = cv2.resize(fused(k), (w2, h2), interpolation=cv2.INTER_NEAREST); ma = hitm & (Zf > 0); fa_n += ma.sum(); fa_viol += (zm[ma] < Zf[ma] - 0.02).sum()
    meas = np.concatenate([fit_p, gold_p]) if len(gold_p) else fit_p
    db = cKDTree(meas).query(S[vis])[0] if vis.any() else np.zeros(0)
    # size consistency in mesh PCA frame
    E = np.linalg.svd(Vw - Vw.mean(0), full_matrices=False)[2]
    ext = lambda P: np.percentile(P @ E.T, 98, 0) - np.percentile(P @ E.T, 2, 0)  # noqa: E731
    if vis.sum() > 50:
        em, ef = ext(S[vis]), ext(fit_p); ax = ef >= 0.10
        size_err = float(np.max(np.abs(em[ax] - ef[ax]) / ef[ax])) if ax.any() else None
    else:
        em = ef = np.zeros(3); size_err = None
    return dict(a_gold_to_mesh=stats(da), b_visible_mesh_to_measured=stats(db), visible_share=round(float(vis.mean()), 3),
                c_free_space_gold=dict(n=int(fs_n), share=round(float(fs_viol / max(fs_n, 1)), 4)),
                c_free_space_fused_all=dict(n=int(fa_n), share=round(float(fa_viol / max(fa_n, 1)), 4)),
                size_consistency=dict(mesh_visible_extent_m=np.round(em, 3).tolist(), fused_extent_m=np.round(ef, 3).tolist(), max_rel_err=size_err))


def decide(sc, n_gold):
    a, b, c = sc["a_gold_to_mesh"], sc["b_visible_mesh_to_measured"], sc["c_free_space_gold"]
    if n_gold < 300:
        return False, "not measurable on the independent ruler (< 300 gold points)"
    why = []
    if not (a["median_cm"] <= 1.0 and a["p90_cm"] <= 3.0):
        why.append(f"(a) gold->mesh median {a['median_cm']} / p90 {a['p90_cm']} cm")
    if not (b.get("median_cm", 99) <= 1.0):
        why.append(f"(b) visible mesh->measured median {b.get('median_cm')} cm")
    if not (c["share"] <= 0.05):
        why.append(f"(c) free-space violation {c['share'] * 100:.1f} %")
    return (not why), ("; ".join(why) or "all pass")


GSCALE = LIFT["gold_scale"]


def main():
    kfs, TT, K, W, H, sel = desk_kf(); ci = dict(zip(kfs, sel)); res = {}
    seeds = [int(s) for s in (sys.argv[1].split(",") if len(sys.argv) > 1 else ["0", "1"])]
    for oi, nm in enumerate(NAMES):
        od = OUT / "obj" / nm; pts = dict(np.load(od / "points.npz"))
        res[nm] = dict(hard=nm in HARD, n_fit=int(len(pts["fit"])), n_gold=int(len(pts["gold"])))
        if len(pts["fit"]) < 200:
            res[nm]["status"] = "keep scan piece: no measured depth to fit"; print(nm, "skip"); continue
        for sd in seeds:
            t0 = time.time(); V, F = load_gen(od / f"gen_s{sd}.ply")
            s, R, t, cost = fit(V, F, pts["fit"]); Vw = s * V @ R.T + t
            sc = score(nm, oi, Vw, F, pts, kfs, TT, K, W, H, ci)
            acc, why = decide(sc, len(pts["gold"]))
            r = dict(seed=sd, scale=s, R=R.tolist(), t=t.tolist(), trimmed_fit_cost_cm=round(cost * 100, 3), faces=int(len(F)), accept=acc, why=why, **sc)
            if len(pts["gold"]) < 300:      # secondary, not independent: refit on even desk kf, score on odd desk kf fused points
                ev = np.isin(pts["fit_kf"], kfs[0::2])
                if ev.sum() >= 200 and (~ev).sum() >= 50:
                    s2, R2, t2, _ = fit(V, F, pts["fit"][ev]); d2, _ = dist_to_mesh(s2 * V @ R2.T + t2, F, pts["fit"][~ev])
                    r["secondary_fused_oddkf_not_independent"] = stats(d2)
                else:
                    r["secondary_fused_oddkf_not_independent"] = dict(n=0, note=f"too few points (even {int(ev.sum())}, odd {int((~ev).sum())})")
            r["runtime_s"] = round(time.time() - t0, 1)
            import trimesh
            trimesh.Trimesh(Vw, F, process=False).export(od / f"fitted_s{sd}.ply")
            wjson(od / f"fit_s{sd}.json", dict(made=now(), object=nm, **r)); res[nm][f"s{sd}"] = r
            print(nm, sd, "accept" if acc else "REJECT", why, "| a", sc["a_gold_to_mesh"], "b", sc["b_visible_mesh_to_measured"].get("median_cm"),
                  "c", sc["c_free_space_gold"], "size", sc["size_consistency"]["max_rel_err"], "s", round(s, 3), flush=True)
        if all(f"s{sd}" in res[nm] for sd in (0, 1)):
            res[nm]["seed_flip"] = res[nm]["s0"]["accept"] != res[nm]["s1"]["accept"]
        res[nm]["status"] = "accepted (generated mesh, seed 0)" if res[nm].get("s0", {}).get("accept") else "keep scan piece"
    # baseline scan piece context: gold -> baseline mesh (whole baseline in R)
    base = np.load(OUT / "baseline_R.npz")
    for nm in NAMES:
        pts = np.load(OUT / "obj" / nm / "points.npz")
        if len(pts["gold"]):
            d, _ = dist_to_mesh(base["V"], base["F"], pts["gold"]); res[nm]["baseline_gold_to_mesh"] = stats(d)
    non_hard = [n for n in NAMES if n not in HARD]; nacc = sum(res[n]["status"].startswith("accepted") for n in non_hard)
    wjson(OUT / "obj/fit.json", dict(made=now(), rules=__doc__, objects=res, non_hard=len(non_hard), non_hard_accepted=nacc,
                                     g2_pass=bool(nacc / len(non_hard) >= 0.60)))
    print("non-hard accepted", nacc, "/", len(non_hard))


if __name__ == "__main__":
    main()
