#!/usr/bin/env python3
"""realism_20261129 c05h (2026-12-03): HYBRID fill depth = MoGe-3 vitg SHAPE + low-frequency PLACEMENT from FFS / conditioned MapAnything.
GATE: runs/realism_20261129/c05h/GATE.md.  MapAnything = facebook/map-anything rev a1d87e90 (CC-BY-NC 4.0, research use only / 연구용(비상업)).

Per keyframe:
  target = FFS (FUSED, F == 1, finite, Z > 0.05) with weight 4, else MapAnything (MA dir, finite, Z > 0.05) with weight 1.
  variant A: weighted robust affine fit Z_t ~ a Z_moge + b (start a = weighted median Z_t / Z_m, b = 0; keep the 80 % smallest |r|,
             6 Huber IRLS steps, delta = 1.345 * 1.4826 * MAD (floor 0.005), weights w_src * w_huber / Z_t^2).  Z_A = a Z_m + b.
  variant B: A, then r = log Z_t - log Z_A on target px (stride-4 subsample), drop the 10 % largest |r - median|, fit a bilinear control
             grid GX x GY (default 8 x 6, separable bilinear basis over the full image) by weighted Huber IRLS (5 steps) with
             first-difference smoothness LAM * sum (c_j - c_k)^2 (neighbours) + ridge MU * sum c^2 (= towards A where no target),
             data term normalised by sum of weights.  Z_B = Z_A * exp(field).
  Too few target px (< 2000 FFS + MA) -> MoGe as is (the fuse then decides, as for any view).
Output npz per kf: Z (float32, hybrid), plus meta.json (per-view a, b, field range, n px).  CPU only.
  python r_hybrid_depth.py OUT --variant A|B --ma MA_DIR [--grid 8x6]     (env-free; FUSED / MOGE fixed below or --ffs / --moge)
"""
import json, sys, time, argparse
from pathlib import Path

import numpy as np

W_FFS, W_MA = 4.0, 1.0
LAM, MU = 0.02, 1e-4


def wmedian(x, w):
    o = np.argsort(x); cw = np.cumsum(w[o]); return float(x[o][np.searchsorted(cw, 0.5 * cw[-1])])


def wrobust_fit(Zm, Z, w):
    """Weighted version of r_fuse_moge_b.robust_fit: Z ~ a Zm + b (relative residuals, 80 % trim, Huber IRLS)."""
    a = wmedian(Z / Zm, w); b = 0.0
    r0 = (a * Zm - Z) / Z
    k = np.abs(r0) <= np.quantile(np.abs(r0), 0.8); x, y, ww = Zm[k], Z[k], w[k]
    for _ in range(6):
        r = (a * x + b - y) / y; d = max(1.345 * 1.4826 * float(np.median(np.abs(r - np.median(r)))), 0.005)
        wt = ww * np.minimum(1.0, d / np.maximum(np.abs(r), 1e-12)) / y ** 2
        A = np.stack([x, np.ones_like(x)], 1); AtW = A.T * wt
        a, b = [float(v) for v in np.linalg.solve(AtW @ A, AtW @ y)]
    return a, b


def bil_w(n, g):
    """n x g bilinear interpolation weights (control points at 0 and n-1 ends, evenly spaced)."""
    u = np.arange(n) / max(n - 1, 1) * (g - 1); i0 = np.clip(np.floor(u).astype(int), 0, g - 2); t = u - i0
    M = np.zeros((n, g)); M[np.arange(n), i0] = 1 - t; M[np.arange(n), i0 + 1] = t
    return M


def fit_field(r, w, ys, xs, H, W, gx, gy):
    Wy, Wx = bil_w(H, gy), bil_w(W, gx)
    B = (Wy[ys][:, :, None] * Wx[xs][:, None, :]).reshape(len(ys), gy * gx)
    D = []  # first differences on the grid
    for j in range(gy):
        for i in range(gx):
            if i + 1 < gx:
                e = np.zeros(gy * gx); e[j * gx + i] = -1; e[j * gx + i + 1] = 1; D.append(e)
            if j + 1 < gy:
                e = np.zeros(gy * gx); e[j * gx + i] = -1; e[(j + 1) * gx + i] = 1; D.append(e)
    D = np.array(D); R = LAM * D.T @ D + MU * np.eye(gy * gx)
    c = np.zeros(gy * gx); wn = w / w.sum()
    for _ in range(5):
        res = r - B @ c; d = max(1.345 * 1.4826 * float(np.median(np.abs(res - np.median(res)))), 0.005)
        wt = wn * np.minimum(1.0, d / np.maximum(np.abs(res), 1e-12))
        BtW = B.T * wt; c = np.linalg.solve(BtW @ B + R, BtW @ r)
    return (Wy @ c.reshape(gy, gx) @ Wx.T), c


def hybrid(Zm, Zf, mf, Za, variant="B", grid=(8, 6), sub=4):
    """Zm MoGe depth (H,W); Zf FFS depth with mask mf; Za MapAnything depth (NaN = none). Returns Z_hybrid, info."""
    H, W = Zm.shape
    okm = np.isfinite(Zm) & (Zm > 0.05)
    ma = np.isfinite(Za) & (Za > 0.05) & ~mf & okm
    ff = mf & okm
    Zt = np.where(ff, Zf, np.where(ma, Za, np.nan)); wt = np.where(ff, W_FFS, np.where(ma, W_MA, 0.0))
    info = dict(n_ffs=int(ff.sum()), n_ma=int(ma.sum()), a=None, b=None)
    if ff.sum() + ma.sum() < 2000:
        return Zm.astype(np.float32), dict(info, fallback="moge")
    t = ff | ma
    a, b = wrobust_fit(Zm[t], Zt[t], wt[t]); ZA = a * Zm + b; info.update(a=a, b=b)
    if variant == "A":
        return ZA.astype(np.float32), info
    s = np.zeros((H, W), bool); s[::sub, ::sub] = True; s &= t & (ZA > 0.05)
    ys, xs = np.nonzero(s); r = np.log(Zt[ys, xs]) - np.log(ZA[ys, xs]); w = wt[ys, xs]
    k = np.abs(r - np.median(r)) <= np.quantile(np.abs(r - np.median(r)), 0.9); ys, xs, r, w = ys[k], xs[k], r[k], w[k]
    F, c = fit_field(r, w, ys, xs, H, W, *grid)
    info.update(field_min=float(c.min()), field_max=float(c.max()), field_med=float(np.median(c)))
    return (np.where(ZA > 0.05, ZA * np.exp(F), ZA)).astype(np.float32), info


def main():
    S = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d"; V2 = S / "runs/gsmap_20261125_121801_v2"; R = S / "runs/realism_20261129"
    ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--variant", required=True, choices=["A", "B"])
    ap.add_argument("--ma", required=True); ap.add_argument("--grid", default="8x6")
    ap.add_argument("--ffs", default=str(V2 / "ffsonly_ba3/fused")); ap.add_argument("--moge", default=str(R / "inputs/depth_moge3_vitg"))
    a = ap.parse_args(); out = Path(a.out)
    if out.exists():
        sys.exit(f"exists {out} (never overwrite)")
    out.mkdir(parents=True); grid = tuple(int(v) for v in a.grid.split("x"))
    c = np.load(V2 / "ba_partners2/run/dump_ba/cams.npz"); kf = c["kf"].astype(int); t0 = time.time(); st = []
    for ci, i in enumerate(kf):
        f = np.load(Path(a.ffs) / f"{i:05d}.npz"); Zf = f["Z"].astype(np.float64); mf = (f["F"] == 1) & np.isfinite(Zf) & (Zf > 0.05)
        Zm = np.load(Path(a.moge) / f"{i:05d}.npz")["Z"].astype(np.float64); Za = np.load(Path(a.ma) / f"{i:05d}.npz")["Z"].astype(np.float64)
        Z, info = hybrid(Zm, Zf, mf, Za, a.variant, grid)
        np.savez_compressed(out / f"{i:05d}.npz", Z=Z); st.append(dict(kf=int(i), **info))
        if ci % 50 == 0:
            print(f"{ci}/{len(kf)} kf {i} {json.dumps(info)} {time.time() - t0:.0f}s", flush=True)
    meta = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, variant=a.variant, grid=list(grid), w_ffs=W_FFS, w_ma=W_MA,
                lam=LAM, mu=MU, inputs=dict(ffs=a.ffs, moge=a.moge, ma=a.ma), n_kf=len(st),
                n_fallback=sum(1 for x in st if x.get("fallback")), n_no_ma=sum(1 for x in st if x["n_ma"] == 0),
                runtime_s=round(time.time() - t0, 1), per_view=st)
    (out / "meta.json").write_text(json.dumps(meta, indent=1))
    print("DONE", {k: v for k, v in meta.items() if k not in ("per_view", "rules")}, flush=True)


if __name__ == "__main__":
    main()
