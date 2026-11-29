#!/usr/bin/env python3
"""compo step 5 (CPU): replace floor and desk top in R with flat meshes.
Plane = RANSAC (1.5 cm) + Huber IRLS on fused points of the EVEN desk kf only, outside all object masks (dilated 5 px), inside R.
  floor   = horizontal plane (|n.y| > 0.97, ba2 frame y-down) with the largest y among planes with >= 20k inliers
  desk    = largest horizontal plane 0.55-1.10 m above the floor
Footprint = 2 cm grid cells holding inliers (|d| <= 2 cm) from ALL desk kf, closing 3 cells, small holes filled; mesh = 2 quads per cell.
Replaced baseline faces = baseline faces in R with centroid |d| <= 3 cm, normal within 30 deg, inside the footprint (dilated 1 cell).
G4 (GATE v2): gold points (independent, all desk kf, outside object masks) inside the footprint with |d| <= 10 cm:
  RMS / SD point -> surface for the baseline mesh (all faces in R) and for the compo surface (plane + baseline remainder), same points.
out: planes/planes.npz, planes/planes.json"""
import json

import cv2
import numpy as np
import open3d as o3d

from common import OUT, desk_kf, fused, gold, lift, now, wjson

SEG = OUT / "seg2"


def fit_plane(X, iters=6, c=0.01):
    w = np.ones(len(X))
    for _ in range(iters):
        mu = (X * w[:, None]).sum(0) / w.sum(); Y = (X - mu) * np.sqrt(w)[:, None]
        n = np.linalg.svd(Y, full_matrices=False)[2][2]; d = -n @ mu
        r = np.abs(X @ n + d); w = np.where(r <= c, 1.0, c / np.maximum(r, 1e-9))
    if n[1] < 0:
        n, d = -n, -d
    return n, d


def ransac_h(X, thr=0.015, it=400, seed=0):
    rng = np.random.default_rng(seed); best = None
    for _ in range(it):
        s = X[rng.choice(len(X), 3, replace=False)]; n = np.cross(s[1] - s[0], s[2] - s[0]); nn = np.linalg.norm(n)
        if nn < 1e-9 or abs(n[1] / nn) < 0.97:
            continue
        n /= nn; d = -n @ s[0]; k = (np.abs(X @ n + d) < thr).sum()
        if best is None or k > best[0]:
            best = (k, n, d)
    return best


def basis(n):
    a = np.array([1.0, 0, 0]); e1 = np.cross(n, a); e1 /= np.linalg.norm(e1); return e1, np.cross(n, e1)


def main():
    reg = json.loads((OUT / "region.json").read_text()); lo, hi = np.array(reg["lo"]), np.array(reg["hi"])
    kfs, TT, K, W, H, sel = desk_kf(); ci = dict(zip(kfs, sel)); gs = json.loads((OUT / "obj/lift.json").read_text())["gold_scale"]
    ker = np.ones((11, 11), np.uint8)
    Pe, Pa, Pg = [], [], []
    for j, k in enumerate(kfs):
        L = cv2.imread(str(SEG / "labels" / f"{k:05d}.png"), 0); free = cv2.dilate((L > 0).astype(np.uint8), ker) == 0
        p = lift(fused(k), K, TT[k], free); p = p[np.all((p >= lo) & (p <= hi), 1)]
        Pa.append(p)
        if j % 2 == 0:
            Pe.append(p)
        fg = cv2.resize(free.astype(np.uint8), (W // 2, H // 2), interpolation=cv2.INTER_NEAREST).astype(bool)
        q = lift(gold(ci[k]) * gs, K, TT[k], fg, scale=2.0); Pg.append(q[np.all((q >= lo) & (q <= hi), 1)])
    Pe, Pa, Pg = np.concatenate(Pe), np.concatenate(Pa), np.concatenate(Pg)
    # sequential RANSAC for horizontal planes
    X = Pe[::3].copy(); planes = []
    for r in range(6):
        if len(X) < 5000:
            break
        b = ransac_h(X, seed=r)
        if b is None or b[0] < 3000:
            break
        n, d = fit_plane(X[np.abs(X @ b[1] + b[2]) < 0.015]); inl = np.abs(X @ n + d) < 0.02
        planes.append(dict(n=n, d=d, n_inl=int(inl.sum()), y=float(np.median(X[inl, 1])))); X = X[~inl]
    for p in planes:
        print("cand plane y=%.3f n_inl=%d n=%s" % (p["y"], p["n_inl"], np.round(p["n"], 3)))
    big = [p for p in planes if p["n_inl"] >= 6000]
    floor = max(big, key=lambda p: p["y"])
    desks = [p for p in planes if 0.55 <= floor["y"] - p["y"] <= 1.10]
    desk = max(desks, key=lambda p: p["n_inl"]) if desks else None
    out = {}; base = np.load(OUT / "baseline_R.npz"); BV, BF = base["V"], base["F"]
    BC = BV[BF].mean(1); BN = np.cross(BV[BF[:, 1]] - BV[BF[:, 0]], BV[BF[:, 2]] - BV[BF[:, 0]]); BN /= np.linalg.norm(BN, axis=1, keepdims=True) + 1e-12
    replaced = np.zeros(len(BF), bool); PV, PF, PN = [], [], []
    for name, p in (("floor", floor), ("desk_top", desk)):
        if p is None:
            out[name] = dict(found=False); continue
        n, d = fit_plane(Pe[np.abs(Pe @ p["n"] + p["d"]) < 0.02])     # final fit on even-kf points
        e1, e2 = basis(n); inl = Pa[np.abs(Pa @ n + d) <= 0.02]; uv = np.stack([inl @ e1, inl @ e2], 1)
        cs = 0.02; u0, v0 = uv.min(0); gi = np.floor((uv - [u0, v0]) / cs).astype(int); gw, gh = gi.max(0) + 1
        occ = np.zeros((gh, gw), np.uint8); np.add.at(occ, (gi[:, 1], gi[:, 0]), 1); occ = (occ >= 2).astype(np.uint8)
        occ = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        nl, lab, st, _ = cv2.connectedComponentsWithStats(occ, 4)
        keep = np.zeros_like(occ)
        for i in range(1, nl):
            if st[i, cv2.CC_STAT_AREA] >= 50:
                keep[lab == i] = 1
        holes = cv2.connectedComponentsWithStats((1 - keep).astype(np.uint8), 4)
        for i in range(1, holes[0]):
            x, y, w_, h_, a = holes[2][i]
            if a <= 25 and x > 0 and y > 0 and x + w_ < gw and y + h_ < gh:
                keep[holes[1] == i] = 1
        occ = keep
        # mesh: vertices on the grid corners
        ys, xs = np.nonzero(occ); vid = {}
        def V_(i, j):
            if (i, j) not in vid:
                u, v = u0 + i * cs, v0 + j * cs; vid[(i, j)] = len(vid); PV.append(u * e1 + v * e2 - d * n)
            return vid[(i, j)] + off
        off = sum(len(x) for x in PN)
        tri = []
        for x, y in zip(xs, ys):
            a, b_, c, dd = V_(x, y), V_(x + 1, y), V_(x + 1, y + 1), V_(x, y + 1); tri += [(a, b_, c), (a, c, dd)]
        PF += tri; PN.append(np.zeros(len(vid)))
        # baseline faces replaced
        dist = BC @ n + d; buv = np.stack([BC @ e1, BC @ e2], 1); bg = np.floor((buv - [u0, v0]) / cs).astype(int)
        inside = (bg[:, 0] >= 0) & (bg[:, 0] < gw) & (bg[:, 1] >= 0) & (bg[:, 1] < gh)
        occd = cv2.dilate(occ, np.ones((3, 3), np.uint8)); fp = np.zeros(len(BC), bool); fp[inside] = occd[bg[inside, 1], bg[inside, 0]] > 0
        rep = fp & (np.abs(dist) <= 0.03) & (np.abs(BN @ n) >= np.cos(np.radians(30))); replaced |= rep
        # G4 points: gold within footprint and |d| <= 10 cm
        gd = Pg @ n + d; guv = np.stack([Pg @ e1, Pg @ e2], 1); gg = np.floor((guv - [u0, v0]) / cs).astype(int)
        gin = (gg[:, 0] >= 0) & (gg[:, 0] < gw) & (gg[:, 1] >= 0) & (gg[:, 1] < gh); gm = np.zeros(len(Pg), bool)
        gm[gin] = occ[gg[gin, 1], gg[gin, 0]] > 0; gm &= np.abs(gd) <= 0.10
        out[name] = dict(found=True, n=n.tolist(), d=float(d), n_inliers_all=int(len(inl)), cells=int(occ.sum()), area_m2=round(float(occ.sum() * cs * cs), 3),
                         baseline_faces_replaced=int(rep.sum()), gold_pts=gm, fused_inlier_sd_cm=round(float(np.std(inl @ n + d)) * 100, 3))
    PV = np.array(PV); PF = np.array(PF, np.int64)
    # compo surface for G4 = plane meshes + baseline remainder (not replaced)
    RV = BV; RF = BF[~replaced]
    def dist(V, F, P):
        sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
        return sc.compute_distance(o3d.core.Tensor(P.astype(np.float32))).numpy().astype(np.float64)
    CV = np.concatenate([RV, PV]); CF = np.concatenate([RF, PF + len(RV)])
    for name in ("floor", "desk_top"):
        o = out[name]
        if not o.get("found"):
            continue
        gm = o.pop("gold_pts"); P = Pg[gm]; o["g4_gold_points"] = int(len(P))
        if len(P) < 2000:
            o["g4"] = "not measurable (< 2000 gold points)";
        db = dist(BV, BF, P); dc = dist(CV, CF, P)
        o["g4_baseline"] = dict(rms_cm=round(float(np.sqrt((db ** 2).mean())) * 100, 3), sd_cm=round(float(db.std()) * 100, 3), median_cm=round(float(np.median(db)) * 100, 3))
        o["g4_compo"] = dict(rms_cm=round(float(np.sqrt((dc ** 2).mean())) * 100, 3), sd_cm=round(float(dc.std()) * 100, 3), median_cm=round(float(np.median(dc)) * 100, 3))
        sgn = P @ np.array(o["n"]) + o["d"]; o["gold_signed_to_plane"] = dict(mean_cm=round(float(sgn.mean()) * 100, 3), sd_cm=round(float(sgn.std()) * 100, 3))
        o["g4_pass"] = bool(len(P) >= 2000 and o["g4_compo"]["rms_cm"] <= o["g4_baseline"]["rms_cm"])
        print(name, {k: v for k, v in o.items() if k not in ("n",)})
    np.savez_compressed(OUT / "planes/planes.npz", V=PV, F=PF, replaced_rows=np.nonzero(replaced)[0])
    wjson(OUT / "planes/planes.json", dict(made=now(), rules=__doc__, candidates=[dict(y=p["y"], n_inl=p["n_inl"], n=np.round(p["n"], 4).tolist()) for p in planes],
                                           planes=out, plane_faces=int(len(PF)), baseline_faces_replaced=int(replaced.sum()), gold_scale=gs))


if __name__ == "__main__":
    (OUT / "planes").mkdir(exist_ok=True); main()
