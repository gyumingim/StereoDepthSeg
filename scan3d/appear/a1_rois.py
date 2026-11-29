#!/usr/bin/env python3
"""appear_20261129 a1 (CPU): fixed 3D regions of interest for the wall-blotch and bright-spot rulers. Built ONCE from the baseline
geometry (w9 GLB mesh, seed 0) and the 494 keyframe photos (dump_ba/img, ba2 poses) - never from any arm's texture.

Walls: vertical faces (|n_y| < 0.3, ba2 frame y-down) binned in 40 cm world voxels; per voxel with >= 0.04 m2 of them an area-weighted
  PCA plane (accepted when |n_y| <= 0.15 and plane RMS <= 2.5 cm) = one patch. 2 cm grid on the plane inside the voxel; a grid point is
  kept when the closest baseline surface point is <= 3 cm away on a face whose normal is within 45 deg (that surface point is used).
  Photo statistics per point over all keyframes that see it (inside the valid image area with 10 px margin, z <= 4 m,
  cos(normal, view) >= 0.3, first ray hit within 2 cm of the point): luminance (Rec.601) and saturation of the bilinear sample.
  White-wall point: >= 3 views, photo median luminance >= 130, median saturation <= 0.25. Inside a patch, points whose median
  luminance is > 30 grey levels from the patch median are dropped (switches, edges); a patch is kept with >= 150 white points
  (of <= 400 grid points). (First attempt with room-wide RANSAC planes found no plane >= 1 m2 on this cluttered mesh; replaced
  before any arm existed.)
Dark ROI (black desk / monitor / chair = bright-spot ruler): baseline faces with centroid inside the compo desk window box
  (runs/compo_20261129/region.json lo/hi), 1 random surface sample per cm2 (seed 0), photo statistics as above, dark = >= 3 views,
  photo 20th-percentile luminance <= 60 (dark albedo even where glare lifts the median) and > 5 cm from the compo floor plane. Subset desk_top = within 2 cm of the compo desk_top plane. Bright-spot threshold Tb = median + 2 x
  1.4826 x MAD of the per-point photo median luminance over the dark ROI.
out: runs/appear_20261129/roi/rois.npz, rois.json, preview_*.jpg"""
import json

import cv2
import numpy as np

from common import BASE_GLB, COMPO, DUMP, OUT, cams, cast, load_glb, luma, now, remap, scene, vmask, wjson

RNG = np.random.default_rng(0)


def photo_stats(P, N, loader=None, margin=10, zmax=4.0, cmin=0.3, vis_tol=0.02, sc=None):
    """per point: (view idx, lum, sat) samples over all keyframes. loader(k) -> BGR uint8 960x540 (default dump_ba/img)."""
    kf, T, K, (W, H), c = cams(); vm = vmask(c, W, H)
    loader = loader or (lambda k: cv2.imread(str(DUMP / "img" / f"{k:05d}.png")))
    pt, vw, lu, sa = [], [], [], []
    for j in range(len(kf)):
        Ti = np.linalg.inv(T[j]); Pc = P @ Ti[:3, :3].T + Ti[:3, 3]; z = Pc[:, 2]
        ok = (z > 0.1) & (z <= zmax)
        u = Pc[:, 0] / np.where(ok, z, 1) * K[0, 0] + K[0, 2]; v = Pc[:, 1] / np.where(ok, z, 1) * K[1, 1] + K[1, 2]
        ok &= (u >= margin) & (u < W - margin) & (v >= margin) & (v < H - margin)
        if not ok.any():
            continue
        idx = np.nonzero(ok)[0]; ok2 = vm[v[idx].astype(int), u[idx].astype(int)]; idx = idx[ok2]
        d = P[idx] - T[j][:3, 3]; r = np.linalg.norm(d, axis=1); d /= r[:, None]
        cs = np.abs((N[idx] * d).sum(1)); idx, d, r = idx[cs >= cmin], d[cs >= cmin], r[cs >= cmin]
        if not len(idx):
            continue
        th, _, _ = cast(sc, T[j][:3, 3], d); vis = np.abs(th - r) <= vis_tol; idx = idx[vis]
        if not len(idx):
            continue
        im = loader(int(kf[j])); col = remap(im, (u[idx] - 0.5).astype(np.float32), (v[idx] - 0.5).astype(np.float32)).astype(np.float64)
        mx, mn = col.max(1), col.min(1)
        pt.append(idx); vw.append(np.full(len(idx), j, np.int32)); lu.append(luma(col).astype(np.float32)); sa.append(((mx - mn) / np.maximum(mx, 1)).astype(np.float32))
    return np.concatenate(pt), np.concatenate(vw), np.concatenate(lu), np.concatenate(sa)


def per_point(n, pt, val, q=50):
    o = np.argsort(pt, kind="stable"); pt_, v_ = pt[o], val[o]; s = np.searchsorted(pt_, np.arange(n + 1))
    out = np.full(n, np.nan); cnt = np.diff(s)
    for i in np.nonzero(cnt)[0]:
        out[i] = np.percentile(v_[s[i]:s[i + 1]], q)
    return out, cnt


def main():
    (OUT / "roi").mkdir(parents=True, exist_ok=True)
    V, F, UV, tex = load_glb(BASE_GLB); sc = scene(V, F)
    P0, P1, P2 = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]; Cf = (P0 + P1 + P2) / 3
    Nf = np.cross(P1 - P0, P2 - P0); Af = np.linalg.norm(Nf, axis=1) / 2; Nf /= np.linalg.norm(Nf, axis=1, keepdims=True) + 1e-12
    # ---------------- walls: 40 cm voxels of vertical faces, one PCA plane per voxel
    import open3d as o3d
    vert = np.nonzero((np.abs(Nf[:, 1]) < 0.3) & (Af > 0))[0]
    vk = np.floor(Cf[vert] / 0.4).astype(np.int64); _, vinv = np.unique(vk, axis=0, return_inverse=True); vinv = vinv.ravel()
    order = np.argsort(vinv, kind="stable"); bounds = np.searchsorted(vinv[order], np.arange(vinv.max() + 2))
    WP, WN, WU, WV, WPL = [], [], [], [], []; planes = []
    for g in range(vinv.max() + 1):
        fs = vert[order[bounds[g]:bounds[g + 1]]]
        if Af[fs].sum() < 0.04:
            continue
        X = Cf[fs]; ww = Af[fs]; mu = (X * ww[:, None]).sum(0) / ww.sum(); Xc = X - mu
        ev_, evec = np.linalg.eigh((Xc * ww[:, None]).T @ Xc / ww.sum()); n = evec[:, 0]
        if abs(n[1]) > 0.15 or np.sqrt(ev_[0]) > 0.025:
            continue
        n = n / np.linalg.norm(n); ev = np.array([0.0, -1.0, 0.0]); ev = ev - (ev @ n) * n; ev /= np.linalg.norm(ev); eu = np.cross(ev, n)
        lo3 = np.floor(mu / 0.4) * 0.4
        gu, gv = np.meshgrid(np.arange(-0.31, 0.32, 0.02), np.arange(-0.31, 0.32, 0.02)); gu, gv = gu.ravel(), gv.ravel()
        G = mu + gu[:, None] * eu + gv[:, None] * ev
        inside = np.all((G >= lo3) & (G < lo3 + 0.4), 1); G, gu, gv = G[inside], gu[inside], gv[inside]
        if len(G) < 100:
            continue
        r = sc.compute_closest_points(o3d.core.Tensor(G.astype(np.float32)))
        Q = r["points"].numpy().astype(np.float64); fid = r["primitive_ids"].numpy().astype(np.int64)
        ok = (np.linalg.norm(Q - G, axis=1) <= 0.03) & (np.abs(Nf[fid] @ n) > 0.7)
        if ok.sum() < 100:
            continue
        pi = len(planes); planes.append(dict(n=n.tolist(), d=float(-mu @ n), area=float(Af[fs].sum()), rms_cm=float(np.sqrt(ev_[0]) * 100), faces=fs))
        WP.append(Q[ok]); WN.append(np.repeat(n[None], ok.sum(), 0)); WU.append(gu[ok]); WV.append(gv[ok]); WPL.append(np.full(ok.sum(), pi))
    WP, WN, WU, WV, WPL = map(np.concatenate, (WP, WN, WU, WV, WPL))
    print("wall grid points", len(WP), flush=True)
    pt, vw, lu, sa = photo_stats(WP, WN, sc=sc)
    medl, nv = per_point(len(WP), pt, lu); meds, _ = per_point(len(WP), pt, sa)
    white = (nv >= 3) & (medl >= 130) & (meds <= 0.25)
    key = WPL
    cell = -np.ones(len(WP), int); cells = []
    for k in np.unique(key[white]):
        m = (key == k) & white; med = np.median(medl[m]); m &= np.abs(medl - med) <= 30
        if m.sum() >= 150:
            cell[m] = len(cells); cells.append(dict(key=int(k), n=int(m.sum()), med_lum=float(med)))
    sel = cell >= 0
    print("white wall patches", len(cells), "points", int(sel.sum()), flush=True)
    # ---------------- dark ROI
    reg = json.loads((COMPO / "region.json").read_text()); lo, hi = np.array(reg["lo"]), np.array(reg["hi"])
    inR = np.all((Cf >= lo) & (Cf <= hi), 1); fR = np.nonzero(inR)[0]
    ns = RNG.poisson(Af[fR] / 1e-4); fs = np.repeat(fR, ns); b = RNG.random((len(fs), 2)); fl = b.sum(1) > 1; b[fl] = 1 - b[fl]
    DP = V[F[fs, 0]] * (1 - b.sum(1))[:, None] + V[F[fs, 1]] * b[:, :1] + V[F[fs, 2]] * b[:, 1:]; DN = Nf[fs]
    print("dark candidates", len(DP), flush=True)
    dpt, dvw, dlu, dsa = photo_stats(DP, DN, sc=sc)
    dmed, dnv = per_point(len(DP), dpt, dlu); dp20, _ = per_point(len(DP), dpt, dlu, 20)
    pls = json.loads((COMPO / "planes/planes.json").read_text())["planes"]; pj = pls["desk_top"]; pf = pls["floor"]
    notfloor = np.abs(DP @ np.array(pf["n"]) + pf["d"]) > 0.05
    dark = (dnv >= 3) & (dp20 <= 60) & notfloor
    desk = np.abs(DP @ np.array(pj["n"]) + pj["d"]) <= 0.02
    med = np.median(dmed[dark]); mad = np.median(np.abs(dmed[dark] - med)) * 1.4826; Tb = float(med + 2 * mad)
    photo_share = float((dmed[dark] > Tb).mean())
    print("dark points", int(dark.sum()), "desk_top", int((dark & desk).sum()), "Tb", round(Tb, 1), flush=True)
    # samples of white points only (for the keyframe-consistency number)
    keepS = sel[pt]
    np.savez_compressed(OUT / "roi/rois.npz", wall_P=WP[sel], wall_N=WN[sel], wall_u=WU[sel], wall_v=WV[sel], wall_plane=WPL[sel],
                        wall_cell=cell[sel], wall_medlum=medl[sel], wall_nview=nv[sel],
                        wall_s_pt=np.searchsorted(np.nonzero(sel)[0], pt[keepS]), wall_s_view=vw[keepS], wall_s_lum=lu[keepS],
                        dark_P=DP[dark], dark_N=DN[dark], dark_medlum=dmed[dark], dark_p20=dp20[dark], dark_desk=desk[dark], dark_nview=dnv[dark])
    wjson(OUT / "roi/rois.json", dict(made=now(), rules=__doc__, inputs=dict(mesh=str(BASE_GLB), photos=str(DUMP / "img"), region=str(COMPO / "region.json"),
                                                                             desk_plane=str(COMPO / "planes/planes.json")),
                                      planes=[dict(n=p["n"], d=p["d"], area_m2=round(p["area"], 3), n_faces=int(len(p["faces"]))) for p in planes],
                                      wall=dict(n_grid=int(len(WP)), n_white_points=int(sel.sum()), n_patches=len(cells), patches=cells),
                                      dark=dict(n_candidates=int(len(DP)), n_dark=int(dark.sum()), n_desk_top=int((dark & desk).sum()),
                                                photo_median_lum=float(med), photo_mad_lum=float(mad), Tb=Tb, photo_median_share_above_Tb=photo_share)))
    # previews: two keyframes, wall points green, dark points red
    kf, T, K, (W, H), c = cams()
    for k in (538, 2574):
        j = int(np.nonzero(kf == k)[0][0]); im = cv2.imread(str(DUMP / "img" / f"{k:05d}.png"))
        for Pset, colr in ((WP[sel], (0, 255, 0)), (DP[dark], (0, 0, 255))):
            Ti = np.linalg.inv(T[j]); Pc = Pset @ Ti[:3, :3].T + Ti[:3, 3]; ok = Pc[:, 2] > 0.1
            u = (Pc[ok, 0] / Pc[ok, 2] * K[0, 0] + K[0, 2]).astype(int); v = (Pc[ok, 1] / Pc[ok, 2] * K[1, 1] + K[1, 2]).astype(int)
            m = (u >= 0) & (u < W) & (v >= 0) & (v < H); im[v[m], u[m]] = (0.5 * im[v[m], u[m]] + 0.5 * np.array(colr)).astype(np.uint8)
        cv2.imwrite(str(OUT / f"roi/preview_{k}.jpg"), im)
    print("done", flush=True)


if __name__ == "__main__":
    main()
