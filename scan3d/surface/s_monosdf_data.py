#!/usr/bin/env python3
"""surface_20261205 task C data: our 121801 keyframes -> MonoSDF SceneDatasetDN folder (scan1), OUR BA2 poses / Kr, half resolution 480x270.
Files (index = keyframe order 0..493): NNNNNN_rgb.png (INTER_AREA), NNNNNN_depth.npy (MVSA plane v2 = plane_v1/depth_pe2 Z where F > 0,
nearest-downsampled, divided by the scene scale r, 0 where invalid), NNNNNN_normal.npy (3,H,W) = (n + 1) / 2 of the MoGe-2 camera-frame
normal (x right, y down, z forward, camera-facing; zero vector (0.5) where MoGe mask is off -> no gradient in MonoSDF's cos/L1 loss),
NNNNNN_mask.npy = depth valid & image-valid vm (MonoSDF applies it to the depth AND normal loss).
cameras.npz: world_mat_i = K_half(4x4) @ world->cam (from dump_ba T = cam->world OpenCV), scale_mat_i = [[r,0,0,cx],[0,r,0,cy],[0,0,r,cz],[0,0,0,1]]
(normalised -> world, same for all i); centre = middle of the 0.5..99.5 % box of the PGSR init points (MVSA plane-v2 back-projection),
r = 99.9 % point distance from the centre / 0.9 (scene inside the unit sphere; MonoSDF bounding sphere 1.1).
python s_monosdf_data.py OUT_SCAN_DIR PGSR_POINTS3D.txt"""
import sys, time
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams, DUMP, V2, OUT as MV, jdump

PE2 = MV / "plane_v1/depth_pe2"; MOGEN = V2 / "depth_moge_n"


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    kf, T, K, W, H, vm = cams(); w, h = W // 2, H // 2
    Kh = K.copy(); Kh[0, 0] /= 2; Kh[1, 1] /= 2; Kh[0, 2] = (K[0, 2] + 0.5) / 2 - 0.5; Kh[1, 2] = (K[1, 2] + 0.5) / 2 - 0.5
    P = np.loadtxt(sys.argv[2], usecols=(1, 2, 3)); lo, hi = np.percentile(P, 0.5, 0), np.percentile(P, 99.5, 0); c = (lo + hi) / 2
    r = float(np.percentile(np.linalg.norm(P - c, axis=1), 99.9) / 0.9)
    camd = np.array([np.linalg.norm(T[i][:3, 3] - c) for i in range(len(kf))]); assert camd.max() < 0.95 * r, (camd.max(), r)
    S = np.eye(4); S[:3, :3] *= r; S[:3, 3] = c; K4 = np.eye(4); K4[:3, :3] = Kh; cd = {}
    vmh = cv2.resize(vm.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
    for ci, i in enumerate(kf):
        nm = f"{int(i):05d}"; im = cv2.imread(str(DUMP / "img" / f"{nm}.png"))
        cv2.imwrite(str(out / f"{ci:06d}_rgb.png"), cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA))
        d = np.load(PE2 / f"{nm}.npz"); D = np.where((d["F"] > 0) & np.isfinite(d["Z"]), d["Z"], 0).astype(np.float32)
        Dh = cv2.resize(D, (w, h), interpolation=cv2.INTER_NEAREST); m = (Dh > 0.05) & vmh
        n = np.load(MOGEN / f"{nm}.npz"); N = n["N"].astype(np.float32); N[~(n["C"] > 0)] = 0
        Nh = cv2.resize(N, (w, h), interpolation=cv2.INTER_NEAREST); ln = np.linalg.norm(Nh, axis=-1, keepdims=True)
        Nh = np.where(ln > 0.5, Nh / np.maximum(ln, 1e-6), 0)
        np.save(out / f"{ci:06d}_depth.npy", np.where(m, Dh / r, 0).astype(np.float32))
        np.save(out / f"{ci:06d}_normal.npy", ((Nh.transpose(2, 0, 1) + 1) / 2).astype(np.float32))
        np.save(out / f"{ci:06d}_mask.npy", m.astype(np.float32))
        w2c = np.linalg.inv(T[ci]); cd[f"world_mat_{ci}"] = K4 @ w2c; cd[f"scale_mat_{ci}"] = S
        if ci % 100 == 0:
            print(ci, len(kf), float(m.mean()), flush=True)
    np.savez(out / "cameras.npz", **cd)
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, n=len(kf), centre=c, r=r, K_half=Kh, cam_max_dist_over_r=float(camd.max() / r), kf=kf),
          out / "meta.json")


if __name__ == "__main__":
    main()
