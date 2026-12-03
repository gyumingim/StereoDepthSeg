#!/usr/bin/env python3
"""realism_20261129 c05h step 3 (2026-12-03): HONESTY TEST of the hybrid fill depth (r_hybrid_depth.py) vs MoGe-3 aligned and conditioned
MapAnything (no training).  GATE: runs/realism_20261129/c05h/GATE.md (rule written before this ran).
MapAnything = facebook/map-anything rev a1d87e90 (CC-BY-NC 4.0, research use only / 연구용(비상업)).

Protocol = r_c05m2_honesty.py (same 20 target kfs, same hide masks rand20 / blk64 / blk64w, same window 32, same preprocessing, same
anchor): hidden FFS px of the target are removed from the target's FFS AND from the MapAnything input (MapAnything re-run per mode with
the masked FFS; blk64w also removes the hidden surface from every other window view's FFS).  Error = |Zpred - Z| / Z on hidden px only.
Scored px = hidden px where MoGe and the masked-run MapAnything are valid (same set for all methods).
Methods (all finished with r_fuse_moge_b.robust_fit on the target's VISIBLE FFS px = what the fuse does to any fill depth):
  vitg_fit     MoGe-3 vitg                                           (= c05b3r)
  ma_cond_fit  anchored conditioned MapAnything (masked run)         (= c05m2)
  hyb_A_fit    r_hybrid_depth.hybrid(variant A) from visible FFS + masked-run MapAnything
  hyb_B_fit    variant B (8 x 6 grid)
  diagnostics (not eligible): hyb_B16_fit (16 x 9 grid), nn_ffs (nearest visible FFS px copy)
Edge metrics: edge_err = error on scored px inside a depth-discontinuity band (true FFS 7x7 max/min > 1.10, FFS px only);
  grad_ratio = per-view median |grad log Z| / |grad log Z_moge| (Sobel 3) on MoGe's top-5 % gradient px (inside the MA-valid area,
  8 px from the border), grad_corr = correlation of the two gradient magnitudes there.
PASS (fixed in GATE.md): variant passes if pooled p90 <= 0.6 x vitg_fit pooled p90 in ALL three modes AND median-of-view-medians <=
vitg_fit's in all three.  Pick the passing variant with lower mean p90 over modes; B if within 0.001.
  ~/scanner/mapany_venv/bin/python r_c05h_honesty.py OUT.json
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gsplat")); sys.path.insert(0, str(HERE))
from r_c05m2_honesty import robust_fit, ffs, backproject, project, stats, FUSED, DUMP, VITG, MW, MH, REV, WIN, NT  # noqa: E402
from r_hybrid_depth import hybrid  # noqa: E402


def grad_mag(Z):
    L = np.log(np.maximum(Z, 1e-3)).astype(np.float32)
    return np.hypot(cv2.Sobel(L, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(L, cv2.CV_32F, 0, 1, ksize=3))


def main():
    out = Path(sys.argv[1]); t0 = time.time()
    import torch
    from mapanything.models import MapAnything
    from uniception.models.encoders.image_normalizations import IMAGE_NORMALIZATION_DICT
    c = np.load(DUMP / "cams.npz"); kf = c["kf"].astype(int); T = c["T"].astype(np.float64); K = c["Kr"].astype(np.float64)
    W, H = [int(v) for v in c["size"]]; L = len(kf)
    sx, sy = MW / W, MH / H
    Km = K.copy(); Km[0, 0] *= sx; Km[1, 1] *= sy; Km[0, 2] = (K[0, 2] + 0.5) * sx - 0.5; Km[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
    nrm = IMAGE_NORMALIZATION_DICT["dinov2"]; mean = np.array(nrm.mean, np.float32); std = np.array(nrm.std, np.float32)
    cand = [ci for ci in range(L) if ffs(kf[ci])[1].sum() >= 30000]
    tg = [cand[int(round(x))] for x in np.linspace(0, len(cand) - 1, NT)]
    prev = json.loads((HERE.parent / "runs/realism_20261129/c05m2/honesty.json").read_text())["targets"]
    assert [int(kf[ci]) for ci in tg] == prev, "targets differ from c05m2 honesty"
    border = np.zeros((H, W), bool); border[8:-8, 8:-8] = True
    import gpu_guard
    with gpu_guard.job("realism c05h honesty", out_dir=str(out.parent), torch_cap=True):
        m = MapAnything.from_pretrained("facebook/map-anything", revision=REV).to("cuda").eval()

        def img(i):
            im = cv2.cvtColor(cv2.imread(str(DUMP / "img" / f"{i:05d}.png")), cv2.COLOR_BGR2RGB)
            return torch.from_numpy(((cv2.resize(im, (MW, MH), interpolation=cv2.INTER_AREA).astype(np.float32) / 255 - mean) / std)).permute(2, 0, 1)[None]

        def run(idx, depth):
            T0inv = np.linalg.inv(T[idx[0]]); views = []
            for k, ci in enumerate(idx):
                v = dict(img=img(int(kf[ci])), data_norm_type=["dinov2"], intrinsics=torch.from_numpy(Km.astype(np.float32))[None],
                         camera_poses=torch.from_numpy((T0inv @ T[ci]).astype(np.float32))[None], is_metric_scale=torch.tensor([True]))
                v["depth_z"] = torch.from_numpy(cv2.resize(depth[k], (MW, MH), interpolation=cv2.INTER_NEAREST))[None]
                views.append(v)
            with torch.no_grad():
                pr = m.infer(views)
            outs = []
            for p in pr:
                d = p["depth_z"][0, ..., 0].float().cpu().numpy(); mk = p["mask"][0, ..., 0].float().cpu().numpy()
                d = cv2.resize(np.where(mk > 0.5, d, 0).astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR)
                mk = cv2.resize(mk.astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR) >= 0.999
                outs.append(np.where(mk & np.isfinite(d) & (d > 0), d, np.nan))
            return outs

        modes = ["rand20", "blk64", "blk64w"]; keys = ["vitg_fit", "ma_cond_fit", "hyb_A_fit", "hyb_B_fit", "hyb_B16_fit", "nn_ffs"]
        E = {md: {k: [] for k in keys} for md in modes}; EE = {md: {k: [] for k in keys} for md in modes}
        GR = {md: {k: [] for k in keys} for md in modes}; GC = {md: {k: [] for k in keys} for md in modes}; per = []
        for n, ci in enumerate(tg):
            s = min(max(ci - WIN // 2, 0), L - WIN); idx = list(range(s, s + WIN)); kt = idx.index(ci); i = int(kf[ci])
            Z, mt = ffs(i); ys, xs = np.nonzero(mt)
            Zv = np.load(VITG / f"{i:05d}.npz")["Z"].astype(np.float64)
            ins = [ffs(int(kf[cj])) for cj in idx]; t1 = time.time()
            Zmax = cv2.dilate(np.where(mt, Z, 0).astype(np.float32), np.ones((7, 7), np.uint8))
            Zmin = cv2.erode(np.where(mt, Z, 1e9).astype(np.float32), np.ones((7, 7), np.uint8))
            edge = mt & (Zmax / np.maximum(Zmin, 1e-6) > 1.10)
            gm = grad_mag(Zv)
            for md in modes:
                if md == "rand20":
                    hid = np.random.default_rng(7777 + i).random(len(ys)) < 0.2
                else:
                    gy, gx = ys // 64, xs // 64; cells, cnt = np.unique(gy * 100 + gx, return_counts=True)
                    ok_c = cells[cnt >= 1500]; pick = np.random.default_rng(8888 + i).choice(ok_c, size=min(4, len(ok_c)), replace=False)
                    hid = np.isin(gy * 100 + gx, pick)
                H_ = np.zeros_like(mt); H_[ys[hid], xs[hid]] = True; V_ = mt & ~H_
                depth = [np.where(mm, zz, 0.0).astype(np.float32) for zz, mm in ins]; depth[kt] = np.where(V_, Z, 0.0).astype(np.float32)
                if md == "blk64w":
                    Pw = backproject(ys[hid], xs[hid], Z[ys[hid], xs[hid]], T[ci], K)
                    for k, cj in enumerate(idx):
                        if k == kt:
                            continue
                        zb, u, v, ok = project(Pw, T[cj], K, W, H); msk = np.zeros((H, W), np.uint8); msk[v[ok], u[ok]] = 1
                        msk = cv2.dilate(msk, np.ones((9, 9), np.uint8)).astype(bool); depth[k][msk] = 0
                cond = run(idx, depth)
                zin = np.concatenate([(cond[k][depth[k] > 0] / depth[k][depth[k] > 0]) for k in range(WIN)])
                zin = zin[np.isfinite(zin)]; sc = float(1.0 / np.median(zin)) if len(zin) > 1000 else 1.0
                Zma = cond[kt] * sc
                th = time.time()
                hA, _ = hybrid(Zv, Z, V_, Zma, "A"); hB, iB = hybrid(Zv, Z, V_, Zma, "B", (8, 6)); hB16, _ = hybrid(Zv, Z, V_, Zma, "B", (16, 9))
                th = time.time() - th
                fit_src = dict(vitg_fit=Zv, ma_cond_fit=Zma, hyb_A_fit=hA.astype(np.float64), hyb_B_fit=hB.astype(np.float64),
                               hyb_B16_fit=hB16.astype(np.float64))
                vis = V_ & np.isfinite(Zv) & (Zv > 0.05); P = {}
                for k_, Zp in fit_src.items():
                    vv = vis & np.isfinite(Zp) & (Zp > 0.05); a, b, _, _ = robust_fit(Zp[vv], Z[vv]); P[k_] = a * Zp + b
                _, lab = cv2.distanceTransformWithLabels((~V_).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
                lut = np.zeros(lab.max() + 1, np.float64); zero = (~V_).astype(np.uint8) == 0; lut[lab[zero]] = Z[zero]; P["nn_ffs"] = lut[lab]
                sc_px = H_ & np.isfinite(Zv) & (Zv > 0.05) & np.isfinite(P["ma_cond_fit"]) & (P["ma_cond_fit"] > 0.05)
                # gradient px: MoGe top-5 % inside MA-valid area, away from border
                gv = border & np.isfinite(Zma) & np.isfinite(Zv); thr = np.quantile(gm[gv], 0.95); gp = gv & (gm >= thr)
                for k_ in keys:
                    e = (np.abs(P[k_][sc_px] - Z[sc_px]) / Z[sc_px]).astype(np.float32); E[md][k_].append(e)
                    EE[md][k_].append(e[edge[sc_px]])
                    g2 = grad_mag(np.where(np.isfinite(P[k_]), P[k_], 1.0))
                    GR[md][k_].append(float(np.median(g2[gp] / np.maximum(gm[gp], 1e-9))))
                    GC[md][k_].append(float(np.corrcoef(g2[gp], gm[gp])[0, 1]))
                per.append(dict(kf=i, mode=md, n_hidden=int(H_.sum()), n_scored=int(sc_px.sum()), n_edge=int(edge[sc_px].sum()), anchor=sc,
                                hyb_s=round(th, 2), B_info=iB, **{k_: round(float(np.median(E[md][k_][-1])), 5) for k_ in keys}))
            print(f"{n + 1}/{len(tg)} kf {i} {time.time() - t1:.1f}s " + " | ".join(
                f"{r['mode']} vitg {r['vitg_fit']:.4f} ma {r['ma_cond_fit']:.4f} A {r['hyb_A_fit']:.4f} B {r['hyb_B_fit']:.4f}" for r in per[-3:]), flush=True)

        def pstats(lst):
            a = np.concatenate(lst); return dict(median=float(np.median(a)) if len(a) else None, p90=float(np.percentile(a, 90)) if len(a) else None, n=int(len(a)))
        res = {md: {k_: dict(stats(E[md][k_]), edge=pstats(EE[md][k_]), grad_ratio_median=float(np.median(GR[md][k_])),
                             grad_corr_median=float(np.median(GC[md][k_]))) for k_ in keys} for md in modes}
        verdict = {}
        for v_ in ("hyb_A_fit", "hyb_B_fit"):
            rows = {}
            for md in modes:
                h, g = res[md][v_], res[md]["vitg_fit"]
                rows[md] = dict(p90=h["pooled_p90"], p90_vitg=g["pooled_p90"], p90_ratio=h["pooled_p90"] / g["pooled_p90"],
                                med=h["median_of_view_medians"], med_vitg=g["median_of_view_medians"],
                                ok=bool(h["pooled_p90"] <= 0.6 * g["pooled_p90"] and h["median_of_view_medians"] <= g["median_of_view_medians"]))
            verdict[v_] = dict(modes=rows, ok=all(r["ok"] for r in rows.values()), mean_p90=float(np.mean([r["p90"] for r in rows.values()])))
        ok = [v_ for v_ in verdict if verdict[v_]["ok"]]
        if not ok:
            chosen = None
        elif len(ok) == 1:
            chosen = ok[0]
        else:
            chosen = "hyb_B_fit" if verdict["hyb_B_fit"]["mean_p90"] <= verdict["hyb_A_fit"]["mean_p90"] + 0.001 else "hyb_A_fit"
        J = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, fused=str(FUSED), dump=str(DUMP), vitg=str(VITG),
                 model="facebook/map-anything", revision=REV, license="CC-BY-NC-4.0 (research use only / 연구용(비상업))", win=WIN,
                 targets=[int(kf[ci]) for ci in tg], results=res, verdict=verdict, chosen=chosen, PASS=chosen is not None, per_view=per,
                 runtime_s=round(time.time() - t0, 1), gpu_max_alloc_gb=round(torch.cuda.max_memory_allocated() / 2**30, 2))
        out.write_text(json.dumps(J, indent=1))
        for md in modes:
            print(md, " ".join(f"{k_} {res[md][k_]['median_of_view_medians']:.4f}/{res[md][k_]['pooled_p90']:.3f} e{res[md][k_]['edge']['median']:.4f}/{res[md][k_]['edge']['p90']:.3f} g{res[md][k_]['grad_ratio_median']:.2f}" for k_ in keys), flush=True)
        print("CHOSEN", chosen, json.dumps({k: v["ok"] for k, v in verdict.items()}), flush=True)


if __name__ == "__main__":
    main()
