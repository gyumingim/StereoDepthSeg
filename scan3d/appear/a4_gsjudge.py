#!/usr/bin/env python3
"""appear_20261129 a4 (GPU, light): the 2DGS splat itself as a product, at the 161 held-out partner frames (gsm_rjudge photo list,
ba2 poses). Rendering = gsm_train render (rasterization_2dgs, SH 3, near 0.02, far 20) at 960x540, then the novel-view correction of
the map's ISP if any (ppisp: per-camera vignetting + CRF, identity per-frame; bilagrid / baseline: none), clamp 0..1.
  psnr_common / psnr_common_colourfit / grad_ratio / psnr_rgrad: as a3_photo, area-downsampled to 480x270, common = valid image area
     AND alpha > 0.99 in every map of the call.
  W_gs  (wall blotch of the splat render) = mean over (patch, frame) pairs of the detrended luminance std (a2 rule) of the render sampled
     bilinearly at the white-wall ROI points visible in that frame. Visibility is FIXED for every map: first ray hit of the baseline
     mesh (w9 GLB) within 2 cm, cos >= 0.3, inside the valid area with 10 px margin; pairs need >= 100 points.
  W_photo_partner = the same on the real partner photos (reference level: real shading + photo noise).
  W_gs_x (cross-view) = mean over patches of the std across frames of the patch-mean luminance / its mean (view-to-view flicker).
  python a4_gsjudge.py OUT.json name=gaussians.pt [...]
"""
import sys

import cv2
import numpy as np

from common import BASE_GLB, OUT, REC_IMG, cams, cast, load_glb, luma, now, partner_frames, remap, scene, vmask, wjson
from a2_texroi import detrended_std


def sob(g):
    return cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)


def main():
    import torch
    from gsplat import rasterization_2dgs
    import gsm_isp
    outp = sys.argv[1]; maps = dict(s.split("=", 1) for s in sys.argv[2:])
    kf, _, K, (W, H), c0 = cams(); w, h = W // 2, H // 2
    vmf = vmask(c0, W, H); vm = cv2.resize(vmf.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
    fr, TF = partner_frames(); fr = [f for f, k in fr if k == "partner"]
    R = dict(np.load(OUT / "roi/rois.npz")); P, N = R["wall_P"], R["wall_N"]
    V, F, _, _ = load_glb(BASE_GLB); sc = scene(V, F)
    vis = {}
    for f in fr:
        T = TF[f]; Ti = np.linalg.inv(T); Pc = P @ Ti[:3, :3].T + Ti[:3, 3]; z = Pc[:, 2]; ok = z > 0.1
        u = Pc[:, 0] / np.where(ok, z, 1) * K[0, 0] + K[0, 2]; v = Pc[:, 1] / np.where(ok, z, 1) * K[1, 1] + K[1, 2]
        ok &= (u >= 10) & (u < W - 10) & (v >= 10) & (v < H - 10) & (z <= 4.0)
        idx = np.nonzero(ok)[0]; idx = idx[vmf[v[idx].astype(int), u[idx].astype(int)]]
        d = P[idx] - T[:3, 3]; r = np.linalg.norm(d, axis=1); d /= r[:, None]; cs = np.abs((N[idx] * d).sum(1)) >= 0.3
        idx, d, r = idx[cs], d[cs], r[cs]
        if len(idx):
            th, _, _ = cast(sc, T[:3, 3], d); idx = idx[np.abs(th - r) <= 0.02]
        vis[f] = (idx, u[idx].astype(np.float32) - 0.5, v[idx].astype(np.float32) - 0.5)
    dev = "cuda"; Ks = torch.from_numpy(K).float().to(dev)[None]
    rend = {}
    for nm, p in maps.items():
        ck = torch.load(p, map_location="cpu", weights_only=False); pr = {k: v.to(dev) for k, v in ck["params"].items()}
        isp = gsm_isp.load(ck["isp"]["kind"], ck["isp"]["state"], len(ck["kf"]), W, H, dev) if ck.get("isp") else None
        ims, als, fulls = [], [], {}
        with torch.no_grad():
            for f in fr:
                vmat = torch.from_numpy(np.linalg.inv(TF[f])).float().to(dev)[None]
                r = rasterization_2dgs(pr["means"], torch.nn.functional.normalize(pr["quats"], dim=-1), torch.exp(pr["scales"]),
                                       torch.sigmoid(pr["opacities"]), torch.cat([pr["sh0"], pr["shN"]], 1), vmat, Ks, W, H,
                                       sh_degree=ck["sh_degree"], render_mode="RGB+ED", near_plane=0.02, far_plane=20.0)
                rgb = r[0][0, ..., :3]
                if isp is not None:
                    rgb = isp.apply(rgb, None)
                rgb = rgb.clamp(0, 1).cpu().numpy()[..., ::-1].astype(np.float32)   # BGR
                al = r[1][0, ..., 0].cpu().numpy()
                fulls[f] = rgb
                ims.append(cv2.resize(rgb, (w, h), interpolation=cv2.INTER_AREA)); als.append(cv2.resize(al, (w, h), interpolation=cv2.INTER_AREA))
        rend[nm] = (ims, als, fulls); del pr; torch.cuda.empty_cache(); print("rendered", nm, flush=True)
    names = list(maps); cols = ["psnr_common", "psnr_common_colourfit", "ssim_dummy", "grad_ratio", "psnr_rgrad"]
    Rm = np.full((len(fr), len(names), len(cols)), np.nan); er = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    wall = {m: [] for m in names + ["photo"]}; pm = {m: {} for m in names + ["photo"]}
    for fi, f in enumerate(fr):
        gt = cv2.resize(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), (w, h), interpolation=cv2.INTER_AREA).astype(np.float64) / 255
        com = vm & np.logical_and.reduce([rend[m][1][fi] > 0.99 for m in names]); come = cv2.erode(com.astype(np.uint8), er).astype(bool)
        gg = cv2.cvtColor(gt.astype(np.float32), cv2.COLOR_BGR2GRAY); gx, gy = sob(gg); gmag = np.hypot(gx, gy)
        for mi, m in enumerate(names):
            a_ = rend[m][0][fi].astype(np.float64)
            if com.sum() > 1000:
                Rm[fi, mi, 0] = -10 * np.log10(((a_ - gt) ** 2)[com].mean())
                Xa = np.c_[a_[com], np.ones(com.sum())]; M_ = np.linalg.lstsq(Xa, gt[com], rcond=None)[0]
                Rm[fi, mi, 1] = -10 * np.log10(((Xa @ M_ - gt[com]) ** 2).mean())
                ag = cv2.cvtColor(a_.astype(np.float32), cv2.COLOR_BGR2GRAY); ax, ay = sob(ag)
                Rm[fi, mi, 3] = float(np.hypot(ax, ay)[come].mean() / max(gmag[come].mean(), 1e-9))
                Rm[fi, mi, 4] = -10 * np.log10((((ax - gx) ** 2 + (ay - gy) ** 2)[come].mean() / 2) / 16 + 1e-12)
        idx, u, v = vis[f]
        if len(idx) < 100:
            continue
        photo_full = cv2.imread(str(REC_IMG / f"{f:05d}.jpg")).astype(np.float32)
        srcs = {m: rend[m][2][f] * 255 for m in names}; srcs["photo"] = photo_full
        for m, im in srcs.items():
            L = luma(remap(im, u, v).astype(np.float64))
            for p in np.unique(R["wall_cell"][idx]):
                s = R["wall_cell"][idx] == p
                if s.sum() >= 100:
                    wall[m].append(detrended_std(L[s], R["wall_u"][idx][s], R["wall_v"][idx][s])); pm[m].setdefault(int(p), []).append(float(L[s].mean()))
    res = dict(made=now(), script=__file__, rules=__doc__, inputs=dict(maps=maps, rois=str(OUT / "roi/rois.npz"), images=str(REC_IMG), poses="ba2",
                                                                       visibility_mesh=str(BASE_GLB)), n_frames=len(fr), table={}, diffs={})
    for mi, m in enumerate(names + ["photo"]):
        t = {}
        if m != "photo":
            t = {cc: round(float(np.nanmean(Rm[:, mi, ci])), 4) for ci, cc in enumerate(cols) if cc != "ssim_dummy"}
        x = [np.std(v_) / np.mean(v_) for v_ in pm[m].values() if len(v_) >= 3]
        t.update(W_gs=round(float(np.mean(wall[m])), 4), W_pairs=len(wall[m]), W_gs_x=round(float(np.mean(x)), 5) if x else None)
        res["table"][m] = t
    for mi, m in enumerate(names[1:], 1):
        d = {}
        for ci, cc in enumerate(cols):
            if cc == "ssim_dummy":
                continue
            x = Rm[:, mi, ci] - Rm[:, 0, ci]; x = x[np.isfinite(x)]; se = float(x.std(ddof=1) / np.sqrt(len(x)))
            d[cc] = dict(diff=round(float(x.mean()), 4), se=round(se, 4), n=int(len(x)))
        a_, b_ = np.array(wall[m]), np.array(wall[names[0]])
        if len(a_) == len(b_):
            x = a_ - b_; d["W_gs"] = dict(diff=round(float(x.mean()), 4), se=round(float(x.std(ddof=1) / np.sqrt(len(x))), 4), n=len(x))
        res["diffs"][f"{m}-{names[0]}"] = d
    wjson(outp, res); print(json_dump(res["table"]))


def json_dump(x):
    import json
    return json.dumps(x, indent=1)


if __name__ == "__main__":
    main()
