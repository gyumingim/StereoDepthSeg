#!/usr/bin/env python3
"""c05pl extra report numbers (2026-12-03, asked by the coordinator after the GATE depth check passed; gate NOT changed). CPU only.
 (1) plane-fill px in 3 groups: wall/floor/ceiling masks with own FFS/BA support, without support (ray fallback), door masks: counts of replaced
     px (fused_plnl vs fused_moge3brnl3) and GATE depth-check errors per group (same chk planes / hidden voxels / MoGe reference as depth_check).
 (2) Manhattan snap: per snapped wall, unsnapped vertical refit on the same inliers -> angle, RMS before/after snap, max offset over the extent.
 (3) signed change of replaced px (plane - c05b3r, + = away from camera), m and relative, per group; seam = |Z - Z_nearest in-mask FFS px| / Z
     for replaced px within 3 px of in-mask FFS, before (c05b3r) vs after (P1).
 (4) before/after depth+normal images (full variant) for the most floor-replaced and most wall-replaced keyframe -> site/c05pl/.
  python r_c05pl_extra.py  -> c05pl/extra.json"""
import json, sys, time
from pathlib import Path
import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r_c05pl_planes as P  # noqa: E402
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site/c05pl")
GN = {0: "supported", 1: "fallback", 2: "door"}


def group_map(cls, src):
    g = np.full(cls.shape, -1, np.int8); g[(src == 1) & (cls != 4)] = 0; g[(src == 2) & (cls != 4)] = 1; g[(src > 0) & (cls == 4)] = 2; return g


def stats(a):
    a = np.asarray(a, float)
    return dict(n=int(len(a)), median=float(np.median(a)), p10=float(np.percentile(a, 10)), p90=float(np.percentile(a, 90))) if len(a) else dict(n=0)


def normals(Z, K):
    H, W = Z.shape; v, u = np.mgrid[0:H, 0:W]; X = np.stack([(u - K[0, 2]) / K[0, 0] * Z, (v - K[1, 2]) / K[1, 1] * Z, Z], -1)
    dx = np.zeros_like(X); dy = np.zeros_like(X); dx[:, 1:-1] = X[:, 2:] - X[:, :-2]; dy[1:-1] = X[2:] - X[:-2]
    n = np.cross(dx, dy); n /= np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-9); return n


def main():
    t0 = time.time(); kf, T, K, W, H, vm = P.cams(); hold = {int(x) for x in P.HOLD.read_text().split()}
    D, _ = P.lift(); i0 = P.inst_offsets(kf, H, W); holdci = np.array([int(i) in hold for i in kf]); nl = ~holdci[D["ci"]]
    hid = P.hidden_of(D["P"].astype(np.float64)); keeps = dict(full=np.ones(len(D["P"]), bool), nl=nl, chk=nl & ~hid)
    PL = {v: json.loads((P.PL / f"planes_{v}.json").read_text()) for v in ("chk", "nl", "full")}
    out = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__)
    # (2) snap residuals
    snap = {}
    for v in ("nl", "full"):
        Pp = D["P"][keeps[v]].astype(np.float64); cl = D["cls"][keeps[v]]; Pw = Pp[(cl == 2) | (cl == 4)]; up = np.array(PL[v]["up"]); rows = []
        for p in PL[v]["planes"]:
            if p["kind"] != "wall" or not p.get("snapped"):
                continue
            n = np.array(p["n"]); o = p["o"]; inl = np.abs(Pw @ n + o) < P.TOL; Q = Pw[inl]
            n2, o2 = P.refine(Q, n, o, up=up, vertical=True)
            if n2 @ n < 0:
                n2, o2 = -n2, -o2
            ang = float(np.degrees(np.arccos(np.clip(n2 @ n, -1, 1)))); e = p["ext"]; t1 = np.array(e["t1"]); t2 = np.array(e["t2"]); offs = []
            for uu in e["u"]:
                for vv in e["v"]:
                    X = uu * t1 + vv * t2 - o * n   # point on snapped plane
                    offs.append(abs(X @ n2 + o2))
            rows.append(dict(id=p["id"], angle_deg=ang, rms_cm_unsnapped=float(np.sqrt(np.mean((Q @ n2 + o2) ** 2)) * 100),
                             rms_cm_snapped=float(np.sqrt(np.mean((Q @ n + o) ** 2)) * 100), max_offset_over_extent_cm=float(max(offs) * 100), n_inl=int(inl.sum())))
        snap[v] = rows
    out["snap"] = snap; print("SNAP", json.dumps(snap), flush=True)
    # (1)+(3) replaced px groups, change, seam (nl and full)
    best = {"floor": (0, None), "wall": (0, None)}
    for v in ("nl", "full"):
        A = P.Assigner(PL[v], D, keeps[v]); cnt = {g: 0 for g in GN.values()}; dzm = {g: [] for g in GN.values()}; dzr = {g: [] for g in GN.values()}
        seam_b, seam_a = [], []; door_big = 0; assigned = {g: 0 for g in GN.values()}
        for ci, i in enumerate(kf):
            cls, inst, n, _ = P.labels(i, H, W)
            if n == 0:
                continue
            Zf, mt = P.ffs_load(i); Zp, pid, _ = A.depth(ci, T[ci], K, cls, inst, i0[ci], Zf, mt); g = group_map(cls, A.last_src)
            fb = np.load(P.C05B3R[v] / f"{i:05d}.npz"); Zb = fb["Z"].astype(np.float64); F = fb["F"]; Za = np.load(P.OUTF[v] / f"{i:05d}.npz")["Z"].astype(np.float64)
            rep = (F == 2) & (Za != Zb)
            for k, nm in GN.items():
                m = rep & (g == k); cnt[nm] += int(m.sum()); assigned[nm] += int(((F == 2) & (g == k)).sum())
                if m.any():
                    d = Za[m] - Zb[m]; dzm[nm].append(d[::5]); dzr[nm].append((d / Zb[m])[::5])
                    if k == 2:
                        door_big += int((np.abs(d) > 0.10).sum())
            mf = mt & (cls > 0)
            if mf.any() and rep.any():
                dist, lab = cv2.distanceTransformWithLabels((~mf).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
                lut = np.zeros(lab.max() + 1); lut[lab[mf]] = Zf[mf]; Zn = lut[lab]; near = rep & (dist <= 3)
                if near.any():
                    seam_b.append(np.abs(Zb[near] - Zn[near]) / Zn[near]); seam_a.append(np.abs(Za[near] - Zn[near]) / Zn[near])
            if v == "full":
                nf = int((rep & (cls == 1)).sum()); nw = int((rep & ((cls == 2) | (cls == 4))).sum())
                if nf > best["floor"][0]:
                    best["floor"] = (nf, ci)
                if nw > best["wall"][0]:
                    best["wall"] = (nw, ci)
        cat = lambda L: np.concatenate(L) if L else np.zeros(0)
        sa, sb = cat(seam_a), cat(seam_b)
        out[f"replaced_{v}"] = dict(replaced_px=cnt, F2_px_with_plane_by_group=assigned, door_replaced_px_moved_more_than_10cm=door_big,
                                    change_m={k: stats(cat(x)) for k, x in dzm.items()}, change_rel={k: stats(cat(x)) for k, x in dzr.items()},
                                    seam_rel_step_to_nearest_inmask_ffs_within3px=dict(n=int(len(sa)), before_c05b3r=stats(sb), after_P1=stats(sa)),
                                    note="change + = plane farther from camera than the c05b3r MoGe value; change stats on every 5th replaced px")
        print("REP", v, json.dumps(out[f"replaced_{v}"]), flush=True)
    # (1) depth check per group (chk planes; identical point selection to r_c05pl_planes.depth_check)
    A = P.Assigner(PL["chk"], D, keeps["chk"]); E = {k: {nm: {"plane": [], "moge": []} for nm in GN.values()} for k in ("a", "b")}
    for ci, i in enumerate(kf):
        if int(i) in hold:
            continue
        cls, inst, n, _ = P.labels(i, H, W)
        if n == 0:
            continue
        Z, mt = P.ffs_load(i); ys, xs = np.nonzero(mt); hidF = np.zeros((H, W), bool); hidF[ys, xs] = P.hidden_of(P.backproject(ys, xs, Z[ys, xs], T[ci], K))
        vis = mt & ~hidF; Zm = np.load(P.MOGE / f"{i:05d}.npz")["Z"].astype(np.float64); ff = vis & np.isfinite(Zm) & (Zm > 0.05)
        if ff.sum() < 2000:
            continue
        a, b, _, m1 = P.robust_fit(Zm[ff], Z[ff])
        if not (a > 0.2 and m1 <= 0.25):
            continue
        Zmo = a * Zm + b; Zp, _, _ = A.depth(ci, T[ci], K, cls, inst, i0[ci], np.where(vis, Z, 0), vis); g = group_map(cls, A.last_src)
        okp = np.isfinite(Zp) & np.isfinite(Zmo) & (Zmo > 0.1); sb = hidF & okp
        Zs = P.sparse_load(i, H, W); sm = np.isfinite(Zs) & ~mt & vm & okp; ys, xs = np.nonzero(sm)
        sa = np.zeros((H, W), bool)
        if len(ys):
            hs = P.hidden_of(P.backproject(ys, xs, Zs[ys, xs], T[ci], K)); sa[ys[hs], xs[hs]] = True
        for key, msk, tru in (("a", sa, Zs), ("b", sb, Z)):
            for k, nm in GN.items():
                m = msk & (g == k)
                if m.any():
                    E[key][nm]["plane"].append(np.abs(Zp[m] - tru[m]) / tru[m]); E[key][nm]["moge"].append(np.abs(Zmo[m] - tru[m]) / tru[m])
    out["depth_check_by_group"] = {key: {nm: {s: (lambda x: dict(n=int(len(x)), median=float(np.median(x)), p90=float(np.percentile(x, 90))) if len(x) else dict(n=0))(
        np.concatenate(v[s]) if v[s] else np.zeros(0)) for s in ("plane", "moge")} for nm, v in d.items()} for key, d in E.items()}
    out["depth_check_by_group_note"] = "a = BA px FFS-empty in hidden voxels, b = FFS px in hidden voxels; group from chk-plane assignment"
    print("CHKGRP", json.dumps(out["depth_check_by_group"]), flush=True)
    # (4) images
    SITE.mkdir(parents=True, exist_ok=True); imgs = []
    for tag in ("floor", "wall"):
        ci = best[tag][1]; i = int(kf[ci]); fb = np.load(P.C05B3R["full"] / f"{i:05d}.npz"); Zb = fb["Z"].astype(np.float64); F = fb["F"]
        Za = np.load(P.OUTF["full"] / f"{i:05d}.npz")["Z"].astype(np.float64); rgb = cv2.imread(str(P.DUMP / "img" / f"{i:05d}.png"))
        ok = (F > 0) & np.isfinite(Zb); lo, hi = np.percentile(Zb[ok], 2), np.percentile(Zb[ok], 98); rep = (F == 2) & (Za != Zb)
        for nm, Zx in (("before_c05b3r", Zb), ("after_c05pl", Za)):
            d = np.clip((Zx - lo) / (hi - lo), 0, 1); col = cv2.applyColorMap((d * 255).astype(np.uint8), cv2.COLORMAP_TURBO); col[~ok] = 0
            nn = normals(np.where(ok, Zx, np.nan), K); ncol = ((nn * 0.5 + 0.5) * 255).astype(np.uint8)[..., ::-1].copy(); ncol[~ok | ~np.isfinite(nn).all(-1)] = 0
            edge = cv2.dilate(rep.astype(np.uint8), np.ones((3, 3), np.uint8)) - rep.astype(np.uint8)
            ncol[edge > 0] = (255, 255, 255)
            top = np.hstack([rgb, col]); bot = np.hstack([ncol, col * 0 + 40]); img = np.vstack([top, bot])
            lines = [f"c05pl {tag}-heavy kf {i}: {nm}", "top: photo | depth (turbo, %.1f-%.1f m)" % (lo, hi), "bottom-left: surface normals (white line = replaced area)",
                     f"replaced px {int(rep.sum())} ({rep.mean() * 100:.1f} % of frame)", "FFS unchanged; only MoGe fill px inside SAM planar masks"]
            for k, t in enumerate(lines):
                cv2.putText(img, t, (W + 20, H + 50 + 40 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
            f = SITE / f"c05pl_{tag}_kf{i:05d}_{nm}.png"; cv2.imwrite(str(f), img); imgs.append(str(f))
    out["images"] = imgs; out["runtime_s"] = round(time.time() - t0, 1)
    (P.PL / "extra.json").write_text(json.dumps(out, indent=1)); print("DONE", imgs, flush=True)


if __name__ == "__main__":
    main()
