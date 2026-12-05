#!/usr/bin/env python3
"""surface_20261205 task B data: our 121801 keyframes -> PGSR (COLMAP text) scene, OUR BA2 poses / Kr, no COLMAP run.
PGSR's Camera assumes the principal point at the image centre (Cx = W/2, Cy = H/2), ours is (482.60, 276.61) -> every image (and every
prior map) is translated by (dx, dy) = (cx - W/2, cy - H/2) px with bilinear sampling (priors: nearest), which is EXACTLY the same
pinhole camera with cx' = W/2, cy' = H/2 (same rotation, same rays per pixel). Out-of-image strip: replicated (images), invalid (priors).
OUT/images/<kf>.png  RGB 960x540 shifted;  OUT/sparse/{cameras,images,points3D}.txt  (PINHOLE f f 480 270; world->cam qvec/tvec from
dump_ba cams.npz T = cam->world OpenCV);  OUT/priors/<kf>.npz  M uint8 = shifted vm (image-valid mask, used to mask the photo loss),
D float16 = MVSA plane v2 depth (plane_v1/depth_pe2 Z where F > 0, NaN else), N float16 = MoGe-2 (moge-2-vitl-normal) camera-frame normal
(x right, y down, z forward; depth_moge_n, same images/Kr), NaN where MoGe mask is off.
points3D: back-projected MVSA plane v2 depth (every 4th px of every 3rd keyframe), 2 cm voxel-averaged, colour from the image.
python s_pgsr_data.py OUT_DIR"""
import sys, time
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams, DUMP, V2, OUT as MV, backproject, jdump

PE2 = MV / "plane_v1/depth_pe2"; MOGEN = V2 / "depth_moge_n"


def rotq(R):
    from scipy.spatial.transform import Rotation
    x, y, z, w = Rotation.from_matrix(R).as_quat(); return np.array([w, x, y, z])


def main():
    out = Path(sys.argv[1]); (out / "images").mkdir(parents=True, exist_ok=True); (out / "sparse").mkdir(exist_ok=True); (out / "priors").mkdir(exist_ok=True)
    kf, T, K, W, H, vm = cams(); dx, dy = K[0, 2] - W / 2, K[1, 2] - H / 2; f = K[0, 0]
    assert abs(K[0, 0] - K[1, 1]) < 1e-6
    M = np.float32([[1, 0, dx], [0, 1, dy]])   # dst(x, y) = src(x + dx, y + dy)  (WARP_INVERSE_MAP)
    sh = lambda a, interp, bm: cv2.warpAffine(a, M, (W, H), flags=interp | cv2.WARP_INVERSE_MAP, borderMode=bm)
    vms = sh(vm.astype(np.uint8), cv2.INTER_NEAREST, cv2.BORDER_CONSTANT) > 0
    (out / "sparse/cameras.txt").write_text(f"# PINHOLE, principal point moved to centre by image shift ({dx:.4f}, {dy:.4f}) px\n1 PINHOLE {W} {H} {f:.8f} {f:.8f} {W / 2:.1f} {H / 2:.1f}\n")
    lines = []; P, C = [], []
    for ci, i in enumerate(kf):
        nm = f"{int(i):05d}"; im = cv2.imread(str(DUMP / "img" / f"{nm}.png"))
        cv2.imwrite(str(out / "images" / f"{nm}.png"), sh(im, cv2.INTER_LINEAR, cv2.BORDER_REPLICATE))
        Rw = T[ci][:3, :3].T; t = -Rw @ T[ci][:3, 3]; q = rotq(Rw)
        lines.append(f"{ci + 1} {q[0]:.12f} {q[1]:.12f} {q[2]:.12f} {q[3]:.12f} {t[0]:.9f} {t[1]:.9f} {t[2]:.9f} 1 {nm}.png\n\n")
        d = np.load(PE2 / f"{nm}.npz"); D = np.where((d["F"] > 0) & np.isfinite(d["Z"]), d["Z"], np.nan).astype(np.float32)
        n = np.load(MOGEN / f"{nm}.npz"); N = n["N"].astype(np.float32); N[~(n["C"] > 0)] = np.nan
        Ds = sh(np.nan_to_num(D, nan=0.0), cv2.INTER_NEAREST, cv2.BORDER_CONSTANT); Ds[Ds <= 0] = np.nan
        Ns = np.stack([sh(np.nan_to_num(N[..., k], nan=0.0), cv2.INTER_NEAREST, cv2.BORDER_CONSTANT) for k in range(3)], -1)
        Ns[np.linalg.norm(Ns, axis=-1) < 0.5] = np.nan
        np.savez_compressed(out / "priors" / f"{nm}.npz", M=vms.astype(np.uint8), D=Ds.astype(np.float16), N=Ns.astype(np.float16))
        if ci % 3 == 0:
            ys, xs = np.mgrid[0:H:4, 0:W:4]; z = D[ys, xs]; ok = np.isfinite(z) & (z > 0.1) & (z < 6)
            P.append(backproject(ys[ok].astype(float), xs[ok].astype(float), z[ok], T[ci], K)); C.append(im[ys[ok], xs[ok], ::-1])
        if ci % 100 == 0:
            print(ci, len(kf), flush=True)
    (out / "sparse/images.txt").write_text("".join(lines))
    P = np.concatenate(P); C = np.concatenate(C).astype(np.float64)
    k, inv = np.unique(np.floor(P / 0.02).astype(np.int64), axis=0, return_inverse=True); inv = inv.ravel(); n = np.bincount(inv)
    Pv = np.stack([np.bincount(inv, P[:, j]) for j in range(3)], 1) / n[:, None]; Cv = np.stack([np.bincount(inv, C[:, j]) for j in range(3)], 1) / n[:, None]
    with open(out / "sparse/points3D.txt", "w") as fo:
        for j in range(len(Pv)):
            fo.write(f"{j + 1} {Pv[j, 0]:.5f} {Pv[j, 1]:.5f} {Pv[j, 2]:.5f} {int(Cv[j, 0])} {int(Cv[j, 1])} {int(Cv[j, 2])} 0\n")
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, n_img=len(kf), shift_px=[dx, dy], f=f, n_points=len(Pv)), out / "meta.json")
    print("points", len(Pv), flush=True)


if __name__ == "__main__":
    main()
