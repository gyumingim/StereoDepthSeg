#!/usr/bin/env python3
"""realism_20261129 fixed held-out ruler (written before any loop cycle ran; never changed during the loop).

Renders each display splat (gaussians.pt from gsm_train.py: 2DGS when args.surfel, else 3DGS; rasterize_mode 'antialiased' when
args.antialiased) at the 161 held-out partner frames of 121801 (appear/common.partner_frames 'partner' list = gsm_rjudge photo rule,
ba2 poses, never used in training: the training views are the 494 keyframes), 960x540, SH 3, near 0.02, far 20. A map with a
per-image ISP (gsm_isp ppisp/bilagrid) is rendered as a novel view: isp.apply(rgb, None) (per-camera effects only). Per-image RGB
gain (--exposure) is train-only and never applied here.
Metrics per frame, on the valid undistorted image area (vmask, eroded 3 px; outside = photo, as gsm_train eval):
  lpips   LPIPS(alex) on the full 960x540 image, invalid border replaced by the photo (primary realism number, lower = better)
  psnr    PSNR on valid pixels (blank = black counts against the map)
  ssim    SSIM (gsm_train ssim) on the same border-filled image
  psnr_common  PSNR on pixels with alpha > 0.99 in EVERY map of the call (like-for-like)
Diffs vs the FIRST map: mean over frames, paired se, z = diff / se. Per-frame values saved to OUT.npz.
  python r_heldout.py OUT.json name=path/gaussians.pt [name=...]
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "appear"))
from common import REC_IMG, cams, partner_frames, vmask  # noqa: E402


def render_fn(ck, dev):
    import torch
    from gsplat import rasterization, rasterization_2dgs
    import gsm_isp
    a = ck.get("args", {}); W, H = [int(v) for v in ck["size"]]
    pr = {k: v.to(dev) for k, v in ck["params"].items()}
    isp = gsm_isp.load(ck["isp"]["kind"], ck["isp"]["state"], len(ck["kf"]), W, H, dev) if ck.get("isp") else None
    if __import__("os").environ.get("R_NO_ISP") == "1":   # 11-30: score what the viewer shows (export does not bake the ISP)
        isp = None
    surfel = bool(a.get("surfel", 0)); mode = "antialiased" if a.get("antialiased", 0) else "classic"
    q = torch.nn.functional.normalize(pr["quats"], dim=-1); s = torch.exp(pr["scales"]); o = torch.sigmoid(pr["opacities"])
    sh = torch.cat([pr["sh0"], pr["shN"]], 1); deg = int(ck["sh_degree"])

    def f(vm, K):
        if surfel:
            r = rasterization_2dgs(pr["means"], q, s, o, sh, vm, K, W, H, sh_degree=deg, render_mode="RGB", near_plane=0.02, far_plane=20.0)
            rgb, al = r[0][0, ..., :3], r[1][0, ..., 0]
        else:
            r = rasterization(pr["means"], q, s, o, sh, vm, K, W, H, sh_degree=deg, render_mode="RGB", near_plane=0.02, far_plane=20.0,
                              packed=False, rasterize_mode=mode)
            rgb, al = r[0][0, ..., :3], r[1][0, ..., 0]
        if isp is not None:
            rgb = isp.apply(rgb, None)
        return rgb.clamp(0, 1), al
    return f, dict(surfel=surfel, rasterize_mode=mode, isp=ck["isp"]["kind"] if ck.get("isp") else None, n_gauss=int(len(pr["means"])))


def main():
    import torch
    import lpips
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "gsmap"))
    from gsm_train import ssim
    outp = Path(sys.argv[1]); maps = dict(s.split("=", 1) for s in sys.argv[2:])
    kf, _, K, (W, H), c0 = cams()
    vm = vmask(c0, W, H); fr, TF = partner_frames(); fr = [f for f, k in fr if k == "partner"]
    dev = "cuda"; Ks = torch.from_numpy(K).float().to(dev)[None]; mt = torch.from_numpy(vm).float().to(dev)[..., None]
    lp = lpips.LPIPS(net="alex", verbose=False).to(dev)
    gts = [torch.from_numpy(cv2.cvtColor(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), cv2.COLOR_BGR2RGB)).float().div(255).to(dev) for f in fr]
    names = list(maps); M = {m: dict(lpips=[], psnr=[], ssim=[]) for m in names}; alpha = {m: [] for m in names}; info = {}; sqerr = {m: [] for m in names}
    for m in names:
        ck = torch.load(maps[m], map_location="cpu", weights_only=False); rf, info[m] = render_fn(ck, dev); del ck
        with torch.no_grad():
            for i, f in enumerate(fr):
                vmat = torch.from_numpy(np.linalg.inv(TF[f])).float().to(dev)[None]
                rgb, al = rf(vmat, Ks); g = gts[i]
                xm = rgb * mt + g * (1 - mt)
                x, y = xm.permute(2, 0, 1)[None], g.permute(2, 0, 1)[None]
                M[m]["lpips"].append(float(lp(x * 2 - 1, y * 2 - 1)))
                M[m]["ssim"].append(float(ssim(x, y)))
                se = ((rgb - g) ** 2).mean(-1)
                M[m]["psnr"].append(float(-10 * torch.log10((se * mt[..., 0]).sum() / mt.sum())))
                sqerr[m].append(se.cpu().numpy().astype(np.float32)); alpha[m].append((al > 0.99).cpu().numpy())
        torch.cuda.empty_cache(); print("rendered", m, info[m], flush=True)
    for m in names:
        M[m]["psnr_common"] = []
    for i in range(len(fr)):
        com = vm & np.logical_and.reduce([alpha[m][i] for m in names])
        for m in names:
            M[m]["psnr_common"].append(float(-10 * np.log10(sqerr[m][i][com].mean())) if com.sum() > 1000 else np.nan)
    res = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, inputs=dict(maps=maps, images=str(REC_IMG), poses="ba2 partner"),
               n_frames=len(fr), info=info, table={}, diffs={})
    for m in names:
        res["table"][m] = {k: round(float(np.nanmean(v)), 5) for k, v in M[m].items()}
    for m in names[1:]:
        d = {}
        for k in M[m]:
            x = np.array(M[m][k]) - np.array(M[names[0]][k]); x = x[np.isfinite(x)]; se = float(x.std(ddof=1) / np.sqrt(len(x)))
            d[k] = dict(diff=round(float(x.mean()), 5), se=round(se, 5), z=round(float(x.mean() / max(se, 1e-12)), 2), n=int(len(x)))
        res["diffs"][f"{m}-{names[0]}"] = d
    outp.parent.mkdir(parents=True, exist_ok=True); outp.write_text(json.dumps(res, indent=1))
    np.savez_compressed(outp.with_suffix(".npz"), frames=np.array(fr), **{f"{m}__{k}": np.array(v) for m in names for k, v in M[m].items()})
    print(json.dumps(dict(table=res["table"], diffs=res["diffs"]), indent=1))


if __name__ == "__main__":
    main()
