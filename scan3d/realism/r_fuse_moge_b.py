#!/usr/bin/env python3
"""realism_20261129 c05b input (GATE c05b, 11-30): FFS fused depth + CLEANED MoGe-2 depth on FFS-empty pixels (gsm_train fused format Z,F,S).
F = 1 / Z / S: unchanged ffsonly_ba2/fused (FFS).  F = 2 (AI fill, trained with --fill-w, baseline 0.1) = c05 rules with three changes:
 (1) per-view robust affine fit Z_ffs ~ a * Z_moge + b on the view's FFS pixels (>= 2000 px, else no fill): relative residual
     r = (a Zm + b - Z) / Z, start a = median(Z/Zm), b = 0; trim to the 80 % smallest |r| of the start fit, then 6 IRLS Huber steps
     (delta = 1.345 * 1.4826 * MAD(r), floor 0.005), weights w_huber / Z^2 (= least squares on relative depth error).  View gets no fill
     if a <= 0.2 or the fitted median |r| > 0.25.
 (2) cross-view FFS free-space check: every fill point is reprojected (z-depth, pinhole Kr, T cam->world) into the keyframes at kf-order
     offsets -12, -6, +6, +12; a neighbour is TESTABLE for the point when the projection lands inside the image with z > 0.1 m on a
     neighbour FFS pixel (F == 1).  Drop the point if in ANY testable neighbour z_proj < Z_ffs_nb - max(3 cm, 3 % Z_ffs_nb) (the neighbour
     saw through it), or if it has NO testable neighbour.
 (3) unchanged c05 rules: valid undistorted area (7x7 eroded), 0.1 < Z <= 6 m, edge rule (fill within 3 px of FFS whose depth differs from
     the 7x7-dilated FFS depth by > 20 % dropped).
meta.json also records the violation rate measured exactly like the independent check (chk/an.py: 50 evenly spaced views, 20000 random
fill px per view (rng seed 0), neighbours +-6/+-12, tolerance max(5 cm, 5 %), vs neighbour FFS) for this output, for plain c05 fill
(inputs/fused_moge) and for FFS itself, plus the same test on NON-cleaning offsets +-3/+-9 (not tautological) and the FFS-mesh in-front share.
CPU only.   python r_fuse_moge_b.py OUT [--no-measure]
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

S = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d"
V2 = S / "runs/gsmap_20261125_121801_v2"; R = S / "runs/realism_20261129"
FUSED = Path(__import__("os").environ.get("FUSE_FFS_DIR") or V2 / "ffsonly_ba2/fused"); MOGE = Path(__import__("os").environ.get("FUSE_MOGE_DIR") or V2 / "depth_moge_n"); DUMP = V2 / "ba_partners2/run/dump_ba"; C05 = R / "inputs/fused_moge"
MESH = R / "ruler_v2/ffs_mesh.ply"
OFFS = (-12, -6, 6, 12); TOL_A, TOL_R = 0.03, 0.03


def robust_fit(Zm, Z):
    """Z ~ a Zm + b, relative residuals, trimmed + Huber IRLS. returns a, b, med|r| start (median scale), med|r| fit, n."""
    a = float(np.median(Z / Zm)); b = 0.0
    r0 = (a * Zm - Z) / Z; med0 = float(np.median(np.abs(r0)))
    k = np.abs(r0) <= np.quantile(np.abs(r0), 0.8); x, y = Zm[k], Z[k]
    for _ in range(6):
        r = (a * x + b - y) / y; d = max(1.345 * 1.4826 * float(np.median(np.abs(r - np.median(r)))), 0.005)
        w = np.minimum(1.0, d / np.maximum(np.abs(r), 1e-12)) / y ** 2
        A = np.stack([x, np.ones_like(x)], 1); AtW = A.T * w
        a, b = [float(v) for v in np.linalg.solve(AtW @ A, AtW @ y)]
    return a, b, med0, float(np.median(np.abs((a * Zm + b - Z) / Z)))


def project(Pw, Tb, K, W, H):
    Pb = (Pw - Tb[:3, 3]) @ Tb[:3, :3]; zb = Pb[:, 2]; ok = zb > 0.1; zs = np.where(ok, zb, 1.0)
    u = np.round(Pb[:, 0] / zs * K[0, 0] + K[0, 2]).astype(np.int64); v = np.round(Pb[:, 1] / zs * K[1, 1] + K[1, 2]).astype(np.int64)
    ok &= (u >= 0) & (u < W) & (v >= 0) & (v < H)
    return zb, np.where(ok, u, 0), np.where(ok, v, 0), ok


def backproject(ys, xs, z, Tc, K):
    Pc = np.stack([(xs - K[0, 2]) / K[0, 0] * z, (ys - K[1, 2]) / K[1, 1] * z, z], 1)
    return Pc @ Tc[:3, :3].T + Tc[:3, 3]


class Cache:
    def __init__(self, d, n=40):
        self.d, self.n, self.m = d, n, {}

    def __call__(self, i):
        if i not in self.m:
            if len(self.m) >= self.n:
                self.m.pop(next(iter(self.m)))
            f = np.load(self.d / f"{int(i):05d}.npz"); self.m[i] = (f["Z"].astype(np.float64), f["F"])
        return self.m[i]


def build(out):
    c = np.load(DUMP / "cams.npz"); kf = c["kf"].astype(int); T = c["T"].astype(np.float64); K = c["Kr"].astype(np.float64)
    W, H = [int(v) for v in c["size"]]; assert np.all(np.diff(kf) > 0)
    mx, my = cv2.initUndistortRectifyMap(c["K"], c["dist"], None, c["Kr"], (W, H), cv2.CV_32FC1)
    vm = cv2.erode(((mx >= 0) & (mx <= W - 1) & (my >= 0) & (my <= H - 1)).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
    ffs = Cache(FUSED); st = []; t0 = time.time()
    for ci, i in enumerate(kf):
        Z, F = ffs(i); f = np.load(FUSED / f"{i:05d}.npz"); S_ = f["S"]; Z, F = Z.copy(), F.copy()
        Zm = np.load(MOGE / f"{i:05d}.npz")["Z"].astype(np.float64)
        ff = (F == 1) & np.isfinite(Z) & np.isfinite(Zm) & (Zm > 0.05) & (Z > 0.05)
        row = dict(kf=int(i), n_ffs_fit=int(ff.sum()), a=None, b=None, med_r_median_scale=None, med_r_fit=None,
                   n_cand=0, n_edge=0, n_viol=0, n_untestable=0, fill=0.0)
        if TWO:
            row.update(n_pre_clean=0, n_after_infront=0, n_twosided_drop=0, n_behind_confirmed_kept=0)
        if ff.sum() >= 2000:
            a, b, m0, m1 = robust_fit(Zm[ff], Z[ff]); row.update(a=a, b=b, med_r_median_scale=m0, med_r_fit=m1)
            if a > 0.2 and m1 <= 0.25:
                Zs = a * Zm + b
                fill = (F == 0) & vm & np.isfinite(Zs) & (Zs > 0.1) & (Zs <= 6.0); row["n_cand"] = int(fill.sum())
                Zf0 = np.where(F == 1, Z, 0).astype(np.float32)
                near = cv2.dilate((F == 1).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool) & fill
                Zn = cv2.dilate(Zf0, np.ones((7, 7), np.uint8)).astype(np.float64)
                bad = near & (np.abs(Zs - Zn) > 0.2 * np.maximum(Zn, 1e-3)); fill &= ~bad; row["n_edge"] = int(bad.sum())
                ys, xs = np.nonzero(fill)
                if len(ys):
                    z = Zs[ys, xs]; Pw = backproject(ys, xs, z, T[ci], K)
                    viol = np.zeros(len(ys), bool); testable = np.zeros(len(ys), bool)
                    if TWO:
                        nbh = np.zeros(len(ys), np.int16); nag = np.zeros(len(ys), np.int16); dbh = np.full(len(ys), -np.inf)
                    for off in OFFS:
                        j = ci + off
                        if not 0 <= j < len(kf) or int(kf[j]) in EXCL:
                            continue
                        Zb, Fb = ffs(kf[j]); zb, u, v, ok = project(Pw, T[j], K, W, H)
                        g = ok & (Fb[v, u] == 1) & np.isfinite(Zb[v, u]); zr = Zb[v, u]
                        testable |= g; viol |= g & (zb < zr - np.maximum(TOL_A, TOL_R * zr))
                        if TWO:  # same tester g, same tolerance; behind = beyond the tester's FFS surface, agree = within tol
                            tl = np.maximum(TOL_A, TOL_R * zr); bh = g & (zb > zr + tl)
                            nbh += bh; nag += g & (np.abs(zb - zr) <= tl); dbh = np.where(bh, np.maximum(dbh, zb - zr), dbh)
                    drop = viol | ~testable; row["n_viol"] = int(viol.sum()); row["n_untestable"] = int((~testable).sum())
                    if TWO:  # drop survivors that >= 1 tester sees from behind and no tester confirms
                        k1 = ~drop; d2 = k1 & (nbh >= 1) & (nag == 0); cf = k1 & (nbh >= 1) & (nag >= 1)
                        row.update(n_pre_clean=int(len(ys)), n_after_infront=int(k1.sum()), n_twosided_drop=int(d2.sum()),
                                   n_behind_confirmed_kept=int(cf.sum()))
                        TWO_D["drop"].append(dbh[d2].astype(np.float32)); TWO_D["keep_confirmed"].append(dbh[cf].astype(np.float32))
                        drop |= d2
                    fill[ys[drop], xs[drop]] = False
                Z = np.where(fill, Zs, Z).astype(np.float32); F = np.where(fill, 2, F).astype(np.uint8); row["fill"] = float(fill.mean())
        np.savez_compressed(out / f"{i:05d}.npz", Z=Z.astype(np.float32), F=F.astype(np.uint8), S=S_)
        row["ffs"] = float((F == 1).mean()); st.append(row)
        if ci % 50 == 0:
            print(f"{ci}/{len(kf)} kf {i} a {row['a']} b {row['b']} fill {row['fill']:.3f} {time.time() - t0:.0f}s", flush=True)
    return st, time.time() - t0


def measure(d, offs=OFFS, tol=(0.05, 0.05), mesh=True):
    """chk/an.py protocol (cross-view part + FFS-mesh in-front part) on fused dir d."""
    c = np.load(DUMP / "cams.npz"); kf = c["kf"].astype(int); T = c["T"].astype(np.float64); K = c["Kr"].astype(np.float64)
    W, H = [int(v) for v in c["size"]]
    order = np.argsort(kf); sel = order[np.linspace(5, len(kf) - 6, 50).round().astype(int)]; L = Cache(d, 60)
    xv = {k: np.zeros(4) for k in ("fill", "ffs")}; acc = {k: np.zeros(3) for k in ("fill", "ffs")}
    sc = None
    if mesh:
        import open3d as o3d
        m = o3d.io.read_triangle_mesh(str(MESH)); sc = o3d.t.geometry.RaycastingScene(nthreads=6)
        sc.add_triangles(o3d.core.Tensor(np.asarray(m.vertices, np.float32)), o3d.core.Tensor(np.asarray(m.triangles, np.uint32)))
        vv, uu = np.mgrid[0:H, 0:W]; dc = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones_like(uu, float)], -1)
    for c_ in sel:
        Z, F = L(kf[c_])
        if mesh:
            dw = dc.reshape(-1, 3) @ T[c_][:3, :3].T; nrm = np.linalg.norm(dw, axis=1)
            rays = np.concatenate([np.broadcast_to(T[c_][:3, 3], dw.shape), dw / nrm[:, None]], 1).astype(np.float32)
            t = sc.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy(); D = (t / nrm).reshape(H, W); D[~np.isfinite(D)] = 0; D[D > 20] = 0
        for nm, fl in (("fill", 2), ("ffs", 1)):
            M = (F == fl) & np.isfinite(Z)
            if mesh:
                hit = M & (D > 0); tl = np.maximum(0.05, 0.05 * D); a = acc[nm]
                a[0] += M.sum(); a[1] += hit.sum(); a[2] += (hit & (Z < D - tl)).sum()
            ys, xs = np.nonzero(M)
            if not len(ys):
                continue
            ii = np.random.default_rng(0).choice(len(ys), min(20000, len(ys)), replace=False); ys, xs = ys[ii], xs[ii]
            Pw = backproject(ys, xs, Z[ys, xs], T[c_], K); pos = int(np.nonzero(order == c_)[0][0])
            for off in offs:
                if not 0 <= pos + off < len(kf):
                    continue
                b = order[pos + off]; Zb, Fb = L(kf[b]); zb, u, v, ok = project(Pw, T[b], K, W, H)
                u, v, zb = u[ok], v[ok], zb[ok]
                g = (Fb[v, u] == 1) & np.isfinite(Zb[v, u]); zr = Zb[v, u][g]; zb = zb[g]; tl = np.maximum(tol[0], tol[1] * zr)
                x = xv[nm]; x[0] += len(zb); x[1] += (zb < zr - tl).sum(); x[2] += (np.abs(zb - zr) <= tl).sum(); x[3] += (zb > zr + tl).sum()
    res = {}
    for nm in xv:
        x = xv[nm]; r = dict(n_tests=int(x[0]), violation=float(x[1] / max(x[0], 1)), agree=float(x[2] / max(x[0], 1)), behind=float(x[3] / max(x[0], 1)))
        if mesh:
            a = acc[nm]; r.update(n_px=int(a[0]), mesh_hit_share=float(a[1] / max(a[0], 1)), mesh_in_front=float(a[2] / max(a[1], 1)))
        res[nm] = r
    return res


# 12-01 c05b3: FUSE_MOGE_DIR=<dir> -> per-frame MoGe depth read from that dir (MoGe-3 variant); unset -> depth_moge_n as before.
# 11-30 ORCH v5 c05bnl: FUSE_EXCLUDE=<frames file> -> those keyframes are never used as free-space testers (leak-free twins)
import os as _os
EXCL = {int(x) for x in Path(_os.environ["FUSE_EXCLUDE"]).read_text().split()} if _os.environ.get("FUSE_EXCLUDE") else set()
# 11-30 c05c: FUSE_TWOSIDED=1 -> after the in-front (free-space) drop, also drop a fill px when >= 1 tester (same testers g, same tol
# max(TOL_A, TOL_R * Z_ffs_nb)) has it BEHIND its FFS depth (z_proj > Z_ffs_nb + tol) and NO tester agrees (|z_proj - Z_ffs_nb| <= tol).
# Unset / != "1" -> code path, npz outputs and meta keys identical to before (docstring deliberately unchanged: meta["rules"] = __doc__).
# 12-02 c05b3r: FUSE_FFS_DIR=<dir> -> FFS source (Z, F, S) read from that dir (e.g. ffsonly_ba3/fused); unset -> ffsonly_ba2/fused as before.
TWO = _os.environ.get("FUSE_TWOSIDED") == "1"
TWO_D = {"drop": [], "keep_confirmed": []}  # per-px max behind distance (z_proj - Z_ffs_nb, m) over behind testers


def twosided_meta(st):
    c = np.load(DUMP / "cams.npz"); W, H = [int(v) for v in c["size"]]; npx = W * H
    sh = lambda k: float(np.mean([x[k] / npx for x in st]))
    dec = {}
    for k, lst in TWO_D.items():
        a = np.concatenate(lst) if lst else np.zeros(0, np.float32)
        dec[k] = dict(n=int(len(a)), deciles_m=[float(q) for q in np.percentile(a, np.arange(0, 101, 10))] if len(a) else [])
    return dict(tolerance="max(%g m, %g * Z_ffs_nb)" % (TOL_A, TOL_R), offsets=list(OFFS), excluded_testers=len(EXCL),
                fill_share_before_cleaning=sh("n_pre_clean"), fill_share_after_infront=sh("n_after_infront"),
                fill_share_after_twosided=float(np.mean([x["fill"] for x in st])),
                n_twosided_drop_px=int(sum(x["n_twosided_drop"] for x in st)),
                n_behind_confirmed_kept_px=int(sum(x["n_behind_confirmed_kept"] for x in st)),
                behind_dist_m_deciles=dec,
                note="before_cleaning = after z range + valid area + edge rule, before cross-view checks; shares = mean over all kf of "
                     "px / (W*H) like fill_share; behind distance = max over behind testers of z_proj - Z_ffs_nb; deciles = p0,p10..p100")


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    st, tb = build(out)
    c05m = json.loads((C05 / "meta.json").read_text()); c05pv = {x["kf"]: x for x in c05m["per_view"]}
    n_c05 = sum(x["fill"] for x in c05m["per_view"]); n_b = sum(x["fill"] for x in st)
    a = np.array([x["a"] if x["a"] is not None else np.nan for x in st], float); b = np.array([x["b"] if x["b"] is not None else np.nan for x in st], float)
    cand = sum(x["n_cand"] for x in st); edge = sum(x["n_edge"] for x in st); viol = sum(x["n_viol"] for x in st); unt = sum(x["n_untestable"] for x in st)
    meta = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, build_s=round(tb, 1),
                inputs=dict(fused=str(FUSED), moge=str(MOGE), cams=str(DUMP / "cams.npz"), c05_compare=str(C05)),
                n_kf=len(st), views_no_fill=int(sum(1 for x in st if x["fill"] == 0)),
                a_median=float(np.nanmedian(a)), a_p10_p90=[float(np.nanpercentile(a, 10)), float(np.nanpercentile(a, 90))],
                b_median_m=float(np.nanmedian(b)), b_p10_p90_m=[float(np.nanpercentile(b, 10)), float(np.nanpercentile(b, 90))],
                fit_med_abs_rel_resid=dict(median_scale_c05=float(np.nanmedian([x["med_r_median_scale"] for x in st if x["med_r_median_scale"] is not None])),
                                           robust_affine=float(np.nanmedian([x["med_r_fit"] for x in st if x["med_r_fit"] is not None]))),
                ffs_share=float(np.mean([x["ffs"] for x in st])),
                fill_share=float(np.mean([x["fill"] for x in st])), fill_share_c05=float(c05m["fill_share"]),
                kept_fill_vs_c05=float(n_b / max(n_c05, 1e-12)),
                drop_counts_px=dict(candidates_after_z=int(cand), edge_rule=int(edge), freespace_violation=int(viol), no_testable_neighbour_only=int(unt),
                                    note="violation and untestable overlap = 0 by construction (violation needs a testable neighbour)"),
                per_view=[dict(x, c05_scale=c05pv.get(x["kf"], {}).get("scale"), c05_fill=c05pv.get(x["kf"], {}).get("fill")) for x in st])
    if TWO:
        meta["twosided"] = twosided_meta(st); print("TWOSIDED", json.dumps(meta["twosided"]), flush=True)
    if "--no-measure" not in sys.argv:
        t0 = time.time(); mm = {}
        for nm, d in (("c05b", out), ("c05", C05)):
            mm[nm] = dict(checker_5cm5pct_pm6pm12=measure(d), holdout_offsets_pm3pm9_5cm5pct=measure(d, offs=(-9, -3, 3, 9), mesh=False),
                          strict_3cm3pct_pm6pm12=measure(d, tol=(0.03, 0.03), mesh=False))
        meta["violation"] = mm; meta["violation_note"] = ("checker_* = chk/an.py protocol (independent check of c05: fill 0.205, FFS control 0.015). "
                                                          "The +-6/+-12 numbers for c05b are ~0 BY CONSTRUCTION (same neighbours, stricter 3 cm/3 % tol); "
                                                          "holdout_offsets_pm3pm9 uses neighbours NOT used for cleaning.")
        meta["measure_s"] = round(time.time() - t0, 1)
    (out / "meta.json").write_text(json.dumps(meta, indent=1))
    print(json.dumps({k: v for k, v in meta.items() if k not in ("per_view", "rules")}, indent=1))


if __name__ == "__main__":
    main()
