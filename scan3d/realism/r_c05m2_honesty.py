#!/usr/bin/env python3
"""realism_20261129 c05m2 step 2 (2026-12-02): QUICK HONESTY TEST, MapAnything CONDITIONED on measured data vs MoGe-3 vitg (no training).
MapAnything = facebook/map-anything rev a1d87e90 (CC-BY-NC 4.0, research use only / 연구용(비상업)).

FFS = ffsonly_ba3/fused (F == 1, finite, Z > 0.05) on the final BA2 poses (ba_partners2/run/dump_ba cams.npz: T cam->world OpenCV, Kr).
20 target keyframes evenly spaced over the path (only kfs with >= 30000 FFS px).  One MapAnything window of 32 consecutive keyframes
(kf order, target centred, clamped at the ends), same preprocessing as r_mapany.py (518x294, INTER_AREA image, Kr scaled per axis,
FFS depth INTER_NEAREST, output upsampled bilinear, valid where the bilinear mask >= 0.999).
Hide modes (hidden FFS px of the TARGET are never inputs; error is measured ONLY on them):
  rand20 : random 20 % of the target's FFS px (rng 7777 + kf); other views keep all FFS.
  blk64  : 4 random 64x64 grid cells of the target with >= 1500 FFS px (rng 8888 + kf), all their FFS px hidden; other views keep all FFS.
  blk64w : same cells, and the hidden 3D surface is ALSO removed from every other window view (hidden target px back-projected with
           their true FFS depth, projected into each view, 9x9 dilated, those px of the view's FFS input set to 0) = the model cannot
           copy that surface from a neighbour's FFS (closest to the real fill situation).
Predictions (all scored on the same px: hidden target px where MapAnything (every run) and vitg are valid):
  ma_cond_raw : MapAnything with images + Kr + BA2 poses (relative to window view 0) + visible FFS depth + metric flag, with the
                r_mapany.py window anchor (1 / median(MA / FFS_input) over all input px of the window)
  ma_cond_fit : ma_cond_raw then r_fuse_moge_b.robust_fit on the target's VISIBLE FFS px (= what the c05b fuse does to any fill depth)
  ma_nodep_raw/fit : images + Kr + poses, NO depth (metric output as is / fitted on visible)
  ma_img_fit  : images ONLY (no K, no poses, no depth), fitted on visible
  vitg_fit    : MoGe-3 vitg (inputs/depth_moge3_vitg) + robust_fit on the visible FFS px (exactly r_fuse_moge_b / c05b3r)
  nn_ffs      : nearest visible FFS px of the target (dumb copy baseline, no model)
Error = |Zpred - Z| / Z.  Pose checks: (1) FFS of the target reprojected into kf +3 with T as cam->world vs as world->cam (median rel.
depth disagreement on overlap); (2) MapAnything's own predicted poses (images only run) vs ours: angle between relative translations.
PASS rule (fixed before running): ma_cond_fit median-of-view-medians <= 0.8 x vitg_fit in ALL three hide modes AND its pooled p90 not
larger than vitg_fit's in all three.  Otherwise: stop, no c05m2 training.
  ~/scanner/mapany_venv/bin/python r_c05m2_honesty.py OUT.json
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gsplat")); sys.path.insert(0, str(HERE))
S = HERE.parent; V2 = S / "runs/gsmap_20261125_121801_v2"; R = S / "runs/realism_20261129"
FUSED = V2 / "ffsonly_ba3/fused"; DUMP = V2 / "ba_partners2/run/dump_ba"; VITG = R / "inputs/depth_moge3_vitg"
MW, MH = 518, 294; REV = "a1d87e9086706fb9974f3be5a3e3a0ca5401c5aa"; WIN = 32; NT = 20


def robust_fit(Zm, Z):  # verbatim copy of r_fuse_moge_b.robust_fit (importing it would need its env globals)
    a = float(np.median(Z / Zm)); b = 0.0
    r0 = (a * Zm - Z) / Z; med0 = float(np.median(np.abs(r0)))
    k = np.abs(r0) <= np.quantile(np.abs(r0), 0.8); x, y = Zm[k], Z[k]
    for _ in range(6):
        r = (a * x + b - y) / y; d = max(1.345 * 1.4826 * float(np.median(np.abs(r - np.median(r)))), 0.005)
        w = np.minimum(1.0, d / np.maximum(np.abs(r), 1e-12)) / y ** 2
        A = np.stack([x, np.ones_like(x)], 1); AtW = A.T * w
        a, b = [float(v) for v in np.linalg.solve(AtW @ A, AtW @ y)]
    return a, b, med0, float(np.median(np.abs((a * Zm + b - Z) / Z)))


def ffs(i):
    f = np.load(FUSED / f"{i:05d}.npz"); Z = f["Z"].astype(np.float64)
    return Z, (f["F"] == 1) & np.isfinite(Z) & (Z > 0.05)


def backproject(ys, xs, z, Tc, K):
    Pc = np.stack([(xs - K[0, 2]) / K[0, 0] * z, (ys - K[1, 2]) / K[1, 1] * z, z], 1)
    return Pc @ Tc[:3, :3].T + Tc[:3, 3]


def project(Pw, Tb, K, W, H):
    Pb = (Pw - Tb[:3, 3]) @ Tb[:3, :3]; zb = Pb[:, 2]; ok = zb > 0.1; zs = np.where(ok, zb, 1.0)
    u = np.round(Pb[:, 0] / zs * K[0, 0] + K[0, 2]).astype(np.int64); v = np.round(Pb[:, 1] / zs * K[1, 1] + K[1, 2]).astype(np.int64)
    ok &= (u >= 0) & (u < W) & (v >= 0) & (v < H)
    return zb, np.where(ok, u, 0), np.where(ok, v, 0), ok


def stats(e_views):
    pooled = np.concatenate(e_views); med = [float(np.median(e)) for e in e_views]
    return dict(median_of_view_medians=float(np.median(med)), mean_of_view_medians=float(np.mean(med)),
                p90_of_view_medians=float(np.percentile(med, 90)), pooled_median=float(np.median(pooled)),
                pooled_p90=float(np.percentile(pooled, 90)), pooled_share_gt_10pct=float((pooled > 0.1).mean()),
                n_px=int(len(pooled)), n_views=len(e_views), per_view_median=[round(m, 5) for m in med])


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
    # targets
    cand = [ci for ci in range(L) if ffs(kf[ci])[1].sum() >= 30000]
    tg = [cand[int(round(x))] for x in np.linspace(0, len(cand) - 1, NT)]
    # pose check 1 (CPU): T as cam->world vs inverse
    pc = []
    for ci in tg:
        j = min(ci + 3, L - 1) if ci + 3 < L else ci - 3
        Z, m = ffs(kf[ci]); Zb, mb = ffs(kf[j]); ys, xs = np.nonzero(m); sel = np.random.default_rng(0).permutation(len(ys))[:20000]
        ys, xs = ys[sel], xs[sel]; row = {}
        for name, Ti, Tj in (("cam2world", T[ci], T[j]), ("world2cam", np.linalg.inv(T[ci]), np.linalg.inv(T[j]))):
            Pw = backproject(ys, xs, Z[ys, xs], Ti, K); zb, u, v, ok = project(Pw, Tj, K, W, H); g = ok & mb[v, u]
            row[name] = dict(n=int(g.sum()), med_rel=float(np.median(np.abs(zb[g] - Zb[v, u][g]) / Zb[v, u][g])) if g.sum() > 100 else None)
        pc.append(dict(kf=int(kf[ci]), nb=int(kf[j]), **row))
    print("pose check 1", json.dumps(pc[:3]), flush=True)
    import gpu_guard
    with gpu_guard.job("realism c05m2 honesty", out_dir=str(out.parent), torch_cap=True):
        m = MapAnything.from_pretrained("facebook/map-anything", revision=REV).to("cuda").eval()
        img_cache = {}

        def img(i):
            if i not in img_cache:
                im = cv2.cvtColor(cv2.imread(str(DUMP / "img" / f"{i:05d}.png")), cv2.COLOR_BGR2RGB)
                img_cache[i] = torch.from_numpy(((cv2.resize(im, (MW, MH), interpolation=cv2.INTER_AREA).astype(np.float32) / 255 - mean) / std)).permute(2, 0, 1)[None]
            return img_cache[i]

        def run(idx, depth=None, cam=True):
            T0inv = np.linalg.inv(T[idx[0]]); views = []
            for k, ci in enumerate(idx):
                v = dict(img=img(int(kf[ci])), data_norm_type=["dinov2"])
                if cam:
                    v.update(intrinsics=torch.from_numpy(Km.astype(np.float32))[None],
                             camera_poses=torch.from_numpy((T0inv @ T[ci]).astype(np.float32))[None], is_metric_scale=torch.tensor([True]))
                if depth is not None:
                    v["depth_z"] = torch.from_numpy(cv2.resize(depth[k], (MW, MH), interpolation=cv2.INTER_NEAREST))[None]
                    v["is_metric_scale"] = torch.tensor([True])
                views.append(v)
            with torch.no_grad():
                pr = m.infer(views)
            outs = []
            for p in pr:
                d = p["depth_z"][0, ..., 0].float().cpu().numpy(); mk = p["mask"][0, ..., 0].float().cpu().numpy()
                d = cv2.resize(np.where(mk > 0.5, d, 0).astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR)
                mk = cv2.resize(mk.astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR) >= 0.999
                outs.append(np.where(mk & np.isfinite(d) & (d > 0), d, np.nan))
            poses = [p["camera_poses"][0].float().cpu().numpy() for p in pr]
            return outs, poses

        modes = ["rand20", "blk64", "blk64w"]; keys = ["ma_cond_raw", "ma_cond_fit", "ma_nodep_raw", "ma_nodep_fit", "ma_img_fit", "vitg_fit", "nn_ffs"]
        E = {md: {k: [] for k in keys} for md in modes}; per = []; pc2 = []; anchors = {md: [] for md in modes}
        for n, ci in enumerate(tg):
            s = min(max(ci - WIN // 2, 0), L - WIN); idx = list(range(s, s + WIN)); kt = idx.index(ci); i = int(kf[ci])
            Z, mt = ffs(i); ys, xs = np.nonzero(mt)
            Zv = np.load(VITG / f"{i:05d}.npz")["Z"].astype(np.float64)
            ins = [ffs(int(kf[cj])) for cj in idx]
            t1 = time.time()
            nod, _ = run(idx, None, True); imo, pimg = run(idx, None, False)
            # pose check 2: relative translation directions (ours vs MapAnything images-only)
            T0inv = np.linalg.inv(T[idx[0]]); P0 = np.linalg.inv(pimg[0])
            for cj in (idx[-1], idx[len(idx) // 2]):
                k = idx.index(cj); to = (T0inv @ T[cj])[:3, 3]; tm = (P0 @ pimg[k])[:3, 3]
                if np.linalg.norm(to) > 0.05:
                    pc2.append(dict(kf=i, view=int(kf[cj]), ours_m=float(np.linalg.norm(to)), ma_scale=float(np.linalg.norm(tm)),
                                    angle_deg=float(np.degrees(np.arccos(np.clip(to @ tm / np.linalg.norm(to) / max(np.linalg.norm(tm), 1e-9), -1, 1))))))
            for md in modes:
                if md == "rand20":
                    hid = np.random.default_rng(7777 + i).random(len(ys)) < 0.2
                else:
                    gy, gx = ys // 64, xs // 64; cells, cnt = np.unique(gy * 100 + gx, return_counts=True)
                    ok_c = cells[cnt >= 1500]; pick = np.random.default_rng(8888 + i).choice(ok_c, size=min(4, len(ok_c)), replace=False)
                    hid = np.isin(gy * 100 + gx, pick)
                H_ = np.zeros_like(mt); H_[ys[hid], xs[hid]] = True; V_ = mt & ~H_
                depth = [np.where(mm, zz, 0.0).astype(np.float32) for zz, mm in ins]; depth[kt] = np.where(V_, Z, 0.0).astype(np.float32)
                nrm_w = 0
                if md == "blk64w":
                    Pw = backproject(ys[hid], xs[hid], Z[ys[hid], xs[hid]], T[ci], K)
                    for k, cj in enumerate(idx):
                        if k == kt:
                            continue
                        zb, u, v, ok = project(Pw, T[cj], K, W, H); msk = np.zeros((H, W), np.uint8); msk[v[ok], u[ok]] = 1
                        msk = cv2.dilate(msk, np.ones((9, 9), np.uint8)).astype(bool); nrm_w += int((msk & (depth[k] > 0)).sum())
                        depth[k][msk] = 0
                cond, _ = run(idx, depth, True)
                zin = np.concatenate([(cond[k][depth[k] > 0] / depth[k][depth[k] > 0]) for k in range(WIN)])
                zin = zin[np.isfinite(zin)]; sc = float(1.0 / np.median(zin)) if len(zin) > 1000 else 1.0; anchors[md].append(sc)
                P = dict(ma_cond_raw=cond[kt] * sc, ma_nodep_raw=nod[kt])
                fit_src = dict(ma_cond_fit=cond[kt] * sc, ma_nodep_fit=nod[kt], ma_img_fit=imo[kt], vitg_fit=Zv)
                vis = V_ & np.isfinite(Zv) & (Zv > 0.05)
                for k_, Zp in fit_src.items():
                    vv = vis & np.isfinite(Zp) & (Zp > 0.05); a, b, _, _ = robust_fit(Zp[vv], Z[vv]); P[k_] = a * Zp + b
                _, lab = cv2.distanceTransformWithLabels((~V_).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
                lut = np.zeros(lab.max() + 1, np.float64)
                zero = (~V_).astype(np.uint8) == 0; lut[lab[zero]] = Z[zero]; P["nn_ffs"] = lut[lab]
                sc_px = H_ & np.isfinite(Zv) & (Zv > 0.05)
                for k_ in ("ma_cond_raw", "ma_nodep_raw", "ma_img_fit"):
                    sc_px &= np.isfinite(P[k_]) & (P[k_] > 0.05)
                for k_ in keys:
                    E[md][k_].append((np.abs(P[k_][sc_px] - Z[sc_px]) / Z[sc_px]).astype(np.float32))
                per.append(dict(kf=i, mode=md, n_hidden=int(H_.sum()), n_scored=int(sc_px.sum()), anchor=sc, neighbour_px_removed=nrm_w,
                                **{k_: round(float(np.median(E[md][k_][-1])), 5) for k_ in keys}))
            print(f"{n + 1}/{len(tg)} kf {i} {time.time() - t1:.1f}s " + " | ".join(
                f"{r['mode']} cond {r['ma_cond_fit']:.4f} vitg {r['vitg_fit']:.4f} nn {r['nn_ffs']:.4f}" for r in per[-3:]), flush=True)
        res = {md: {k_: stats(E[md][k_]) for k_ in keys} for md in modes}
        verdict = {}
        for md in modes:
            a_, b_ = res[md]["ma_cond_fit"], res[md]["vitg_fit"]
            verdict[md] = dict(ratio_med=a_["median_of_view_medians"] / b_["median_of_view_medians"],
                               p90_cond=a_["pooled_p90"], p90_vitg=b_["pooled_p90"],
                               ok=bool(a_["median_of_view_medians"] <= 0.8 * b_["median_of_view_medians"] and a_["pooled_p90"] <= b_["pooled_p90"]))
        J = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, fused=str(FUSED), dump=str(DUMP), vitg=str(VITG),
                 model="facebook/map-anything", revision=REV, license="CC-BY-NC-4.0 (research use only / 연구용(비상업))", win=WIN,
                 targets=[int(kf[ci]) for ci in tg], pose_check_reproj=pc, pose_check_ma_vs_ours=pc2,
                 anchor_median={md: float(np.median(v)) for md, v in anchors.items()}, results=res, verdict=verdict,
                 PASS=bool(all(v["ok"] for v in verdict.values())), per_view=per, runtime_s=round(time.time() - t0, 1),
                 gpu_max_alloc_gb=round(torch.cuda.max_memory_allocated() / 2**30, 2), torch=torch.__version__)
        out.write_text(json.dumps(J, indent=1))
        for md in modes:
            print(md, " ".join(f"{k_} {res[md][k_]['median_of_view_medians']:.4f}/{res[md][k_]['pooled_p90']:.3f}" for k_ in keys), flush=True)
        print("PASS", J["PASS"], json.dumps(verdict), flush=True)


if __name__ == "__main__":
    main()
