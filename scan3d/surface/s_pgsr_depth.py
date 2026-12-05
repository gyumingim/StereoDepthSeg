#!/usr/bin/env python3
"""surface_20261205 task B: render PGSR plane depth (the depth PGSR's own TSDF uses) at every training keyframe and move it back to OUR
camera (principal point (482.60, 276.61), see s_pgsr_data.py: undo the image shift, nearest sampling -> <= 0.5 px resampling error) so the
SAME m_mesh.tsdf as c05pl / MVSA / 2DGS can fuse it.  alpha = render with override colour 1 on black background.
OUT/<kf>.npz: Z float32 (NaN invalid), F uint8 = alpha > 0.5 & Z > 0.05 & inside vm.   Run with cwd = PGSR src.
python s_pgsr_depth.py DATA_DIR MODEL_DIR OUT_DIR"""
import sys, time
from argparse import ArgumentParser
from pathlib import Path
import cv2, numpy as np, torch
sys.path.insert(0, str(Path.cwd()))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams, jdump
from arguments import ModelParams, PipelineParams
from scene import Scene, GaussianModel
from gaussian_renderer import render


def main():
    data, mdir, out = sys.argv[1], sys.argv[2], Path(sys.argv[3]); out.mkdir(parents=True, exist_ok=True)
    p = ArgumentParser(); mp = ModelParams(p); pp = PipelineParams(p)
    a = p.parse_args(["-s", data, "-m", mdir, "--data_device", "cpu"]); ds = mp.extract(a); pipe = pp.extract(a)
    kf, T, K, W, H, vm = cams(); dx, dy = K[0, 2] - W / 2, K[1, 2] - H / 2
    M = np.float32([[1, 0, -dx], [0, 1, -dy]])   # orig(x, y) = shifted(x - dx, y - dy)
    t0 = time.time(); fr = []
    with torch.no_grad():
        g = GaussianModel(ds.sh_degree); sc = Scene(ds, g, load_iteration=-1, shuffle=False)
        bg = torch.zeros(3, device="cuda"); ones = torch.ones_like(g.get_xyz)
        for c in sc.getTrainCameras():
            pk = render(c, g, pipe, bg, return_plane=True, return_depth_normal=False); d = pk["plane_depth"].squeeze().cpu().numpy()
            al = render(c, g, pipe, bg, override_color=ones, return_plane=False, return_depth_normal=False)["render"][0].cpu().numpy()
            d = cv2.warpAffine(d, M, (W, H), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=0)
            al = cv2.warpAffine(al, M, (W, H), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=0)
            F = (al > 0.5) & np.isfinite(d) & (d > 0.05) & vm
            np.savez_compressed(out / f"{c.image_name}.npz", Z=np.where(F, d, np.nan).astype(np.float32), F=F.astype(np.uint8), A=al.astype(np.float16))
            fr.append(float(F.mean()))
    assert len(fr) == len(kf)
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, model=mdir, iteration=sc.loaded_iter, n=len(fr), n_gauss=int(len(g.get_xyz)),
               valid_share_mean=float(np.mean(fr)), runtime_s=round(time.time() - t0, 1)), out / "meta.json")
    print("done", np.mean(fr), flush=True)


if __name__ == "__main__":
    main()
