#!/usr/bin/env python3
"""surface_20261205 MonoSDF floor check (v1 'floor sinks' diagnosis, reused for v2): signed offset d = n.X + o (cm, + = above) of a mesh
w.r.t. the plane_v1 floor plane (planes.npz surf 0, refit with pooled cross-checked MVSA px).
  cells : 2 M area samples of the mesh; samples with face normal within 20 deg of the floor normal and -30 < d < +10 cm; 10 cm cells in the
          floor plane (t1, t2); per cell median d (cells with >= 20 samples). -> share of cells below -3 / -5 cm, percentiles.
  frames: every --step-th keyframe, mesh ray cast at the MonoSDF data resolution (480x270, K_half, BA2 pose); 'mesh floor px' = hit with
          normal within 20 deg of the floor normal and -30 < d < +10 cm. Per frame: median d; and split by whether the px had a depth prior
          in DATA/NNNNNN_mask.npy (= MonoSDF depth/normal supervision mask) -> median d supervised vs unsupervised; also the prior's own d.
  top-down picture OUT.png: left = cell median d (blue 0, red <= -12 cm, green >= +4 cm), right = per cell share of mesh-floor px (all frames)
          that had a depth prior (black 0 .. white 1).
python s_monosdf_floor.py MESH.ply DATA_SCAN_DIR OUT_PREFIX [--step 3]"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent; S = HERE.parent
sys.path.insert(0, str(S / "mvsa"))
from m_common import OUT as MV, cams, jdump  # noqa


def main():
    ap = argparse.ArgumentParser(); [ap.add_argument(k) for k in ("mesh", "data", "out")]; ap.add_argument("--step", type=int, default=3)
    a = ap.parse_args(); t0 = time.time()
    import open3d as o3d, cv2
    pz = np.load(MV / "plane_v1/planes.npz"); n = pz["surf_n"][0].astype(np.float64); o = float(pz["surf_o"][0])
    kf, T, K, W, H, vm = cams(); C = np.array([t[:3, 3] for t in T])
    if np.median(C @ n + o) < 0:
        n, o = -n, -o
    t1 = np.cross(n, [1.0, 0, 0]); t1 /= np.linalg.norm(t1); t2 = np.cross(n, t1)
    m = o3d.io.read_triangle_mesh(a.mesh); V = np.asarray(m.vertices); F = np.asarray(m.triangles)
    FN = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); A = 0.5 * np.linalg.norm(FN, axis=1); FN /= np.maximum(2 * A, 1e-12)[:, None]
    rng = np.random.default_rng(0); N = 2_000_000; f = rng.choice(len(F), N, p=A / A.sum()); r1 = np.sqrt(rng.random(N)); r2 = rng.random(N)
    X = V[F[f, 0]] * (1 - r1)[:, None] + V[F[f, 1]] * (r1 * (1 - r2))[:, None] + V[F[f, 2]] * (r1 * r2)[:, None]
    d = X @ n + o; up = np.abs(FN[f] @ n) > np.cos(np.radians(20)); s = up & (d > -0.30) & (d < 0.10)
    cu = np.floor(X[s] @ t1 / 0.1).astype(np.int64); cv = np.floor(X[s] @ t2 / 0.1).astype(np.int64); ds = d[s]
    u0, v0 = cu.min(), cv.min(); Wc, Hc = cu.max() - u0 + 1, cv.max() - v0 + 1; key = (cv - v0) * Wc + (cu - u0)
    order = np.argsort(key); ks, idx = np.unique(key[order], return_index=True); grp = np.split(ds[order], idx[1:])
    cell = np.full(Hc * Wc, np.nan)
    for k, g in zip(ks, grp):
        if len(g) >= 20:
            cell[k] = np.median(g)
    cm = cell[np.isfinite(cell)] * 100
    res = dict(cells=dict(n=int(len(cm)), pct=dict(zip(["p5", "p25", "p50", "p75", "p95"], np.round(np.percentile(cm, [5, 25, 50, 75, 95]), 2).tolist())),
                          share_below_3cm=round(float((cm < -3).mean()), 4), share_below_5cm=round(float((cm < -5).mean()), 4),
                          share_below_8cm=round(float((cm < -8).mean()), 4), share_abs_lt_2cm=round(float((np.abs(cm) < 2).mean()), 4)))
    # frames
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    w, h = W // 2, H // 2; Kh = K.copy(); Kh[0, 0] /= 2; Kh[1, 1] /= 2; Kh[0, 2] = (K[0, 2] + 0.5) / 2 - 0.5; Kh[1, 2] = (K[1, 2] + 0.5) / 2 - 0.5
    ys, xs = np.mgrid[0:h, 0:w]; dirc = np.stack([(xs - Kh[0, 2]) / Kh[0, 0], (ys - Kh[1, 2]) / Kh[1, 1], np.ones_like(xs, float)], -1).reshape(-1, 3)
    sup_cnt = np.zeros(Hc * Wc); all_cnt = np.zeros(Hc * Wc); fr = []; Dsup, Duns, Dpri = [], [], []
    for ci in range(0, len(kf), a.step):
        Rw = T[ci][:3, :3]; dw = dirc @ Rw.T; o_ = np.broadcast_to(T[ci][:3, 3], dw.shape)
        r = sc.cast_rays(o3d.core.Tensor(np.concatenate([o_, dw], 1).astype(np.float32)))
        th = r["t_hit"].numpy(); nh = r["primitive_normals"].numpy(); ok = np.isfinite(th)
        P = o_ + dw * np.where(ok, th, 0)[:, None]; dd = P @ n + o
        fl = ok & (np.abs(nh @ n) > np.cos(np.radians(20))) & (dd > -0.30) & (dd < 0.10)
        mk = np.load(Path(a.data) / f"{ci:06d}_mask.npy").reshape(-1) > 0.5; dep = np.load(Path(a.data) / f"{ci:06d}_depth.npy").reshape(-1)
        if fl.sum() < 200:
            continue
        sp = fl & mk; us = fl & ~mk
        Pp = (dirc[sp] * dep[sp, None] * json.loads((Path(a.data) / "meta.json").read_text())["r"]) @ Rw.T + T[ci][:3, 3]; dp = Pp @ n + o
        Dsup.append(dd[sp]); Duns.append(dd[us]); Dpri.append(dp)
        uu = np.floor(P[fl] @ t1 / 0.1).astype(np.int64) - u0; vv = np.floor(P[fl] @ t2 / 0.1).astype(np.int64) - v0; inb = (uu >= 0) & (uu < Wc) & (vv >= 0) & (vv < Hc)
        kk = vv[inb] * Wc + uu[inb]; np.add.at(all_cnt, kk, 1); np.add.at(sup_cnt, kk, mk[fl][inb].astype(float))
        fr.append(dict(ci=ci, kf=int(kf[ci]), floor_px=int(fl.sum()), sup_share=round(float(sp.sum() / fl.sum()), 3), med_cm=round(float(np.median(dd[fl]) * 100), 2),
                       med_sup_cm=round(float(np.median(dd[sp]) * 100), 2) if sp.sum() > 50 else None,
                       med_uns_cm=round(float(np.median(dd[us]) * 100), 2) if us.sum() > 50 else None,
                       prior_med_cm=round(float(np.median(dp) * 100), 2) if sp.sum() > 50 else None))
    Dsup = np.concatenate(Dsup) * 100; Duns = np.concatenate(Duns) * 100; Dpri = np.concatenate(Dpri) * 100
    q = lambda x: dict(n=int(len(x)), p10=round(float(np.percentile(x, 10)), 2), med=round(float(np.median(x)), 2), share_below_5cm=round(float((x < -5).mean()), 4))
    res["pixels"] = dict(supervised=q(Dsup), unsupervised=q(Duns), prior_on_supervised=q(Dpri), sup_share=round(len(Dsup) / (len(Dsup) + len(Duns)), 4))
    fs = sorted(fr, key=lambda x: x["med_cm"]); res["frames_worst10"] = fs[:10]; res["frames_n"] = len(fr)
    res["frames_med_cm_pct"] = np.round(np.percentile([x["med_cm"] for x in fr], [5, 25, 50, 75, 95]), 2).tolist()
    # cell-level: offset vs supervision share
    sh = np.where(all_cnt > 30, sup_cnt / np.maximum(all_cnt, 1), np.nan); okc = np.isfinite(sh) & np.isfinite(cell)
    for lo_, hi_ in [(0, 0.1), (0.1, 0.3), (0.3, 0.6), (0.6, 1.01)]:
        b = okc & (sh >= lo_) & (sh < hi_)
        res.setdefault("cells_by_sup_share", {})[f"{lo_}-{hi_}"] = dict(n=int(b.sum()), med_cm=round(float(np.median(cell[b]) * 100), 2) if b.any() else None,
                                                                        share_below_5cm=round(float((cell[b] < -0.05).mean()), 4) if b.any() else None)
    # picture
    img = np.full((Hc * Wc, 3), 255, np.uint8); c = cell * 100; f_ = np.isfinite(c)
    t = np.clip(-c[f_] / 12, 0, 1); g = np.clip(c[f_] / 4, 0, 1)
    img[f_] = np.stack([60 + 195 * t, 90 + 120 * g - 60 * t, 200 - 170 * t], 1).clip(0, 255).astype(np.uint8)
    im2 = np.full((Hc * Wc, 3), 255, np.uint8); f2 = np.isfinite(sh); im2[f2] = (sh[f2, None] * 255).astype(np.uint8); im2[~f2] = (255, 230, 200)
    a1 = cv2.resize(img.reshape(Hc, Wc, 3), (Wc * 6, Hc * 6), interpolation=cv2.INTER_NEAREST); a2 = cv2.resize(im2.reshape(Hc, Wc, 3), (Wc * 6, Hc * 6), interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(a.out + ".png", cv2.cvtColor(np.concatenate([a1, np.full((Hc * 6, 12, 3), 255, np.uint8), a2], 1), cv2.COLOR_RGB2BGR))
    np.savez_compressed(a.out + "_cells.npz", cell=cell.reshape(Hc, Wc), sup_share=sh.reshape(Hc, Wc), u0=u0, v0=v0, t1=t1, t2=t2, n=n, o=o)
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, mesh=a.mesh, data=a.data, plane=dict(n=n, o=o), res=res, frames=fr,
               runtime_s=round(time.time() - t0, 1)), a.out + ".json")
    print(json.dumps(res, indent=1, default=float))


if __name__ == "__main__":
    main()
