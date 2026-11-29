#!/usr/bin/env python3
"""appear_20261129 a3 (CPU): photo ruler for textured meshes = gsm_rjudge.py cmd_photo rule (copied: same frames - every 4th keyframe
from 2 + every 6th partner frame present in bap/ba2/ba3 -, ray-cast at 960x540 from the ba2 pose, nearest texel, area-downsampled to
480x270, valid-area mask, common = pixels hit by ALL maps of this call, colourfit = per-image 3x3 + bias, SSIM grey 11 px on the eroded
common mask) plus:
  grad_ratio   = mean |Sobel(render grey)| / mean |Sobel(photo grey)| on the eroded common mask, per frame (1 = as much detail as the
                 photo; mean-colour fill or smoothing lowers it; PSNR alone tolerates blur).
  psnr_seen    = PSNR on common pixels whose texel is 'seen' in every map that provides a seen-mask PNG (UV space, white = seen);
                 maps without a mask count as seen everywhere. Same pixel set for every map.
  psnr_rgrad   = PSNR of the Sobel-x/y images (render vs photo) on the eroded common mask (detail agreement, not only amount).
Paired per-frame differences vs the FIRST map, se over frames. kf frames are texture sources (not held out); partner frames are held out.
  python a3_photo.py OUTDIR [--save f1,f2,...] name=GLB[:SEEN.png] [...]
"""
import sys
from pathlib import Path

import cv2
import numpy as np

from common import REC_IMG, cams, load_glb, now, partner_frames, scene, vmask, wjson


def ssim_map(a, b):
    g = lambda x: cv2.GaussianBlur(x, (11, 11), 1.5)  # noqa: E731
    ma, mb = g(a), g(b); saa, sbb, sab = g(a * a) - ma * ma, g(b * b) - mb * mb, g(a * b) - ma * mb
    return ((2 * ma * mb + 1e-4) * (2 * sab + 9e-4)) / ((ma * ma + mb * mb + 1e-4) * (saa + sbb + 9e-4))


def sob(g):
    return cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)


def main():
    import open3d as o3d
    args = sys.argv[1:]; out = Path(args.pop(0)); save = []
    if args and args[0] == "--save":
        args.pop(0); save = [int(x) for x in args.pop(0).split(",")]
    maps = {}
    for s in args:
        nm, rest = s.split("=", 1); g, _, seen = rest.partition(":"); maps[nm] = (g, seen or None)
    out.mkdir(parents=True, exist_ok=True); (out / "renders").mkdir(exist_ok=True)
    kf, _, K, (W, H), c0 = cams(); w, h = W // 2, H // 2
    vm = cv2.resize(vmask(c0, W, H).astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
    fr, TF = partner_frames()
    uf, vf = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    ray = np.stack([(uf - K[0, 2]) / K[0, 0], (vf - K[1, 2]) / K[1, 1], np.ones_like(uf)], -1).reshape(-1, 3)
    SC = {}
    for m, (g, seen) in maps.items():
        V, F, UV, tex = load_glb(g); sm = cv2.imread(seen, 0) if seen else None
        SC[m] = (scene(V, F), F, UV, tex, sm)
    names = list(maps); cols = ["hit_share", "psnr_hit", "psnr_common", "psnr_common_colourfit", "ssim_common", "common_share", "grad_ratio",
                                "psnr_seen", "seen_share", "psnr_rgrad"]
    R = np.full((len(fr), len(names), len(cols)), np.nan)
    er = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    for fi, (f, kind) in enumerate(fr):
        gt = cv2.resize(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), (w, h), interpolation=cv2.INTER_AREA).astype(np.float64) / 255
        Tc = TF[f]; ims, hits, seens = [], [], []
        for m in names:
            sc, F, UV, tex, sm = SC[m]
            r = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(Tc[:3, 3], ray.shape), ray @ Tc[:3, :3].T], 1).astype(np.float32)), nthreads=8)
            pid = r["primitive_ids"].numpy(); hit = pid != 4294967295; bu = r["primitive_uvs"].numpy()
            img = np.zeros((H * W, 3), np.uint8); q = pid[hit].astype(np.int64); b1, b2 = bu[hit, 0], bu[hit, 1]; b0 = 1 - b1 - b2
            uvp = b0[:, None] * UV[F[q, 0]] + b1[:, None] * UV[F[q, 1]] + b2[:, None] * UV[F[q, 2]]; Ah, Aw = tex.shape[:2]
            ty = np.clip((uvp[:, 1] * Ah).astype(int), 0, Ah - 1); tx = np.clip((uvp[:, 0] * Aw).astype(int), 0, Aw - 1)
            img[hit] = tex[ty, tx]
            sn = np.ones(H * W, np.float32)
            if sm is not None:
                sn[:] = 0; sn[hit] = (sm[np.clip((uvp[:, 1] * sm.shape[0]).astype(int), 0, sm.shape[0] - 1),
                                         np.clip((uvp[:, 0] * sm.shape[1]).astype(int), 0, sm.shape[1] - 1)] > 127)
            ims.append(cv2.resize(img.reshape(H, W, 3), (w, h), interpolation=cv2.INTER_AREA).astype(np.float64) / 255)
            hits.append((cv2.resize(hit.reshape(H, W).astype(np.float32), (w, h), interpolation=cv2.INTER_AREA) > 0.99) & vm)
            seens.append(cv2.resize(sn.reshape(H, W), (w, h), interpolation=cv2.INTER_AREA) > 0.99)
            if f in save:
                cv2.imwrite(str(out / "renders" / f"{f:05d}_{m}.jpg"), img.reshape(H, W, 3), [cv2.IMWRITE_JPEG_QUALITY, 92])
        if f in save:
            cv2.imwrite(str(out / "renders" / f"{f:05d}_photo.jpg"), cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), [cv2.IMWRITE_JPEG_QUALITY, 92])
        com = np.logical_and.reduce(hits); come = cv2.erode(com.astype(np.uint8), er).astype(bool)
        cseen = com & np.logical_and.reduce(seens)
        gg = cv2.cvtColor(gt.astype(np.float32), cv2.COLOR_BGR2GRAY); gx, gy = sob(gg); gmag = np.hypot(gx, gy)
        for mi, m in enumerate(names):
            a_ = ims[mi]; hm = hits[mi]; R[fi, mi, 0] = hm.sum() / vm.sum(); R[fi, mi, 5] = com.sum() / vm.sum(); R[fi, mi, 8] = cseen.sum() / vm.sum()
            if hm.sum() > 100:
                R[fi, mi, 1] = -10 * np.log10(((a_ - gt) ** 2)[hm].mean())
            if com.sum() > 1000:
                R[fi, mi, 2] = -10 * np.log10(((a_ - gt) ** 2)[com].mean())
                Xa = np.c_[a_[com], np.ones(com.sum())]; M_ = np.linalg.lstsq(Xa, gt[com], rcond=None)[0]
                R[fi, mi, 3] = -10 * np.log10(((Xa @ M_ - gt[com]) ** 2).mean())
                ag = cv2.cvtColor(a_.astype(np.float32), cv2.COLOR_BGR2GRAY)
                if come.sum() > 500:
                    R[fi, mi, 4] = float(ssim_map(ag, gg)[come].mean())
                    ax, ay = sob(ag); R[fi, mi, 6] = float(np.hypot(ax, ay)[come].mean() / max(gmag[come].mean(), 1e-9))
                    R[fi, mi, 9] = -10 * np.log10((((ax - gx) ** 2 + (ay - gy) ** 2)[come].mean() / 2) / 16 + 1e-12)
            if cseen.sum() > 1000:
                R[fi, mi, 7] = -10 * np.log10(((a_ - gt) ** 2)[cseen].mean())
        if fi % 40 == 0:
            print("photo", fi, len(fr), flush=True)
    kind = np.array([k for _, k in fr]); frames = np.array([f for f, _ in fr])
    np.savez_compressed(out / "photo_perframe.npz", R=R, maps=names, cols=cols, frames=frames, kind=kind)
    res = dict(made=now(), script=__file__, rules=__doc__, inputs=dict(maps={m: dict(glb=g, seen=s) for m, (g, s) in maps.items()}, images=str(REC_IMG),
                                                                       poses="ba2"), n_frames={k: int((kind == k).sum()) for k in ("kf", "partner")},
               table={}, diffs={})
    for k in ("kf", "partner"):
        sel = kind == k; res["table"][k] = {}; res["diffs"][k] = {}
        for mi, m in enumerate(names):
            res["table"][k][m] = {cc: round(float(np.nanmean(R[sel, mi, ci])), 4) for ci, cc in enumerate(cols)}
        for mi, m in enumerate(names[1:], 1):
            d = {}
            for ci, cc in enumerate(cols):
                x = R[sel, mi, ci] - R[sel, 0, ci]; x = x[np.isfinite(x)]
                if len(x) < 3:
                    continue
                se = float(x.std(ddof=1) / np.sqrt(len(x)))
                d[cc] = dict(diff=round(float(x.mean()), 4), se=round(se, 4), z=round(float(x.mean() / se), 2) if se > 0 else None, n=int(len(x)))
            res["diffs"][k][f"{m}-{names[0]}"] = d
    wjson(out / "photo.json", res)
    for k in ("partner",):
        for m in names:
            print(k, m, res["table"][k][m])


if __name__ == "__main__":
    main()
