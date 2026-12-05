#!/usr/bin/env python3
"""surface_20261205 task A: depth maps rendered from the existing c05b3 2DGS map (gsplat rasterization_2dgs, same call as gsm_train
render(), sh_degree 3, no exposure correction - depth only) at every dump_ba keyframe (BA2 poses, Kr, 960x540).
OUT/<kf>.npz: Z = 2DGS MEDIAN depth (float32, NaN invalid), ED = expected depth (normalised by alpha), A = alpha,
F uint8 = 1 where alpha > 0.5 & Z > 0.05 & finite & inside the undistortion-valid mask vm (m_common.cams, 7 px eroded).
python s_gs2d_depth.py GAUSSIANS.pt OUT_DIR"""
import sys, time
from pathlib import Path
import numpy as np, torch
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams, jdump


def main():
    from gsplat import rasterization_2dgs
    ckp, out = sys.argv[1], Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
    kf, T, K, W, H, vm = cams(); ck = torch.load(ckp, map_location="cpu", weights_only=False)
    assert np.abs(ck["T"] - T).max() < 1e-9 and (ck["kf"] == kf).all()
    p = {k: v.cuda().float() for k, v in ck["params"].items()}; Kt = torch.from_numpy(K).float().cuda()[None]
    q = torch.nn.functional.normalize(p["quats"], dim=-1); s = torch.exp(p["scales"]); o = torch.sigmoid(p["opacities"]); sh = torch.cat([p["sh0"], p["shN"]], 1)
    t0 = time.time(); fr = []
    with torch.no_grad():
        for ci, i in enumerate(kf):
            vmt = torch.from_numpy(np.linalg.inv(T[ci])).float().cuda()[None]
            r = rasterization_2dgs(p["means"], q, s, o, sh, vmt, Kt, W, H, sh_degree=ck["sh_degree"], render_mode="RGB+ED", near_plane=0.02, far_plane=20.0)
            ed = r[0][0, ..., 3].cpu().numpy(); a = r[1][0, ..., 0].cpu().numpy(); md = r[5][0, ..., 0].cpu().numpy()
            F = (a > 0.5) & np.isfinite(md) & (md > 0.05) & vm
            np.savez_compressed(out / f"{int(i):05d}.npz", Z=np.where(F, md, np.nan).astype(np.float32), ED=ed.astype(np.float32), A=a.astype(np.float16), F=F.astype(np.uint8))
            fr.append(float(F.mean()))
            if ci % 100 == 0:
                print(f"{ci}/{len(kf)} valid {fr[-1]:.3f} med-vs-ED median |diff| {np.nanmedian(np.abs(md - ed)[F]) * 100:.2f} cm {time.time() - t0:.0f}s", flush=True)
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, ckpt=ckp, n=len(kf), n_gauss=len(p["means"]), valid_share_mean=float(np.mean(fr)),
               runtime_s=round(time.time() - t0, 1)), out / "meta.json")


if __name__ == "__main__":
    main()
