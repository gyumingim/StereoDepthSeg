#!/usr/bin/env python3
"""appear_20261129 R4 (GPU light + CPU): per-keyframe gain maps from a trained E1 map's learned corrections (research rec. 4).
For every keyframe j: render the 2DGS map (gsm_train render, 960x540), corrected = isp.apply(rgb, j) (what the training photo loss
saw), canonical = isp.canonical(rgb) (ppisp: CRF only - no vignetting, identity exposure/colour; bilagrid: the raw render).
G = blur(canonical) / blur(corrected) per channel (Gaussian sigma 8 px on values + 0.02, pixels with alpha < 0.5 excluded via
normalised blur, no coverage -> 1), clip 0.5..2, stored BGR float16 at 480x270 (smooth). Multiplying a keyframe photo by G moves it to
the common (canonical) appearance while keeping the photo's own detail; gsm_texture3 --img-gain applies it before baking.
Also: input inconsistency I_kf (a2 rule) of the wall ROI recomputed on dump_ba/img x G (raw photos: rois.npz samples).
  python a5_gain.py gaussians.pt OUTDIR
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

from common import DUMP, OUT, cams, now, wjson
from a1_rois import photo_stats
from a2_texroi import kf_inconsistency


def main():
    import torch
    from gsplat import rasterization_2dgs
    import gsm_isp
    gp, od = Path(sys.argv[1]), Path(sys.argv[2]); od.mkdir(parents=True, exist_ok=True)
    kf, T, K, (W, H), c = cams(); dev = "cuda"
    ck = torch.load(gp, map_location="cpu", weights_only=False); pr = {k: v.to(dev) for k, v in ck["params"].items()}
    isp = gsm_isp.load(ck["isp"]["kind"], ck["isp"]["state"], len(ck["kf"]), W, H, dev)
    assert np.array_equal(np.asarray(ck["kf"]), kf)
    Ks = torch.from_numpy(K).float().to(dev)[None]; stats = []
    with torch.no_grad():
        for j, k in enumerate(kf):
            vmat = torch.from_numpy(np.linalg.inv(T[j])).float().to(dev)[None]
            r = rasterization_2dgs(pr["means"], torch.nn.functional.normalize(pr["quats"], dim=-1), torch.exp(pr["scales"]),
                                   torch.sigmoid(pr["opacities"]), torch.cat([pr["sh0"], pr["shN"]], 1), vmat, Ks, W, H,
                                   sh_degree=ck["sh_degree"], render_mode="RGB+ED", near_plane=0.02, far_plane=20.0)
            rgb = r[0][0, ..., :3]; al = (r[1][0, ..., 0] > 0.5).float().cpu().numpy()
            cor = isp.apply(rgb, j).clamp(0, 1).cpu().numpy()[..., ::-1]; can = isp.canonical(rgb).clamp(0, 1).cpu().numpy()[..., ::-1]
            bl = lambda x: cv2.GaussianBlur(x.astype(np.float32), (0, 0), 8)  # noqa: E731
            wb = bl(al)[..., None]; num = bl((can + 0.02) * al[..., None]); den = bl((cor + 0.02) * al[..., None])
            G = np.where(wb > 0.05, num / np.maximum(den, 1e-6), 1.0); G = np.clip(G, 0.5, 2.0)
            G = cv2.resize(G.astype(np.float32), (W // 2, H // 2), interpolation=cv2.INTER_AREA)
            np.savez_compressed(od / f"{int(k):05d}.npz", G=G.astype(np.float16))
            lg = np.log(G.mean(-1)); stats.append((float(np.median(lg)), float(lg.std())))
    del pr; torch.cuda.empty_cache()
    R = dict(np.load(OUT / "roi/rois.npz"))
    ld = lambda k: np.clip(cv2.imread(str(DUMP / "img" / f"{k:05d}.png")).astype(np.float32) *  # noqa: E731
                           cv2.resize(np.load(od / f"{k:05d}.npz")["G"].astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR) + 0.5, 0, 255).astype(np.uint8)
    from common import BASE_GLB, load_glb, scene
    V, F, _, _ = load_glb(BASE_GLB); sc = scene(V, F)
    pt, vw, lu, sa = photo_stats(R["wall_P"], R["wall_N"], loader=ld, sc=sc)
    R2 = dict(R); R2["wall_s_pt"], R2["wall_s_view"], R2["wall_s_lum"] = pt, vw, lu
    ik, nk = kf_inconsistency(R2); ik0, _ = kf_inconsistency(R)
    st = np.array(stats)
    wjson(od / "gain.json", dict(made=now(), script=__file__, rules=__doc__, inputs=dict(gaussians=str(gp), isp=ck["isp"]["kind"]),
                                 log_gain_median_over_kf=dict(sd=float(st[:, 0].std()), min=float(st[:, 0].min()), max=float(st[:, 0].max())),
                                 log_gain_within_kf_sd_mean=float(st[:, 1].mean()), I_kf_raw=ik0, I_kf_gain=ik, I_kf_patches=nk))
    print(json.dumps(json.loads((od / "gain.json").read_text())["I_kf_raw"]), ik, flush=True)


if __name__ == "__main__":
    main()
