#!/usr/bin/env python3
"""surface_20261205 MonoSDF v3 data (user 12-06: no plane snapping / SAM edge cleanup, no normals). Copy of s_monosdf_data.py except:
  depth  : RAW MVSAnywhere depth, cross-view checked only = runs/mvsa_20261205/depth_all_chk Z where F == 1 (F = valid & >= 2 of 4 neighbours
           within 3 %, see mvsa/p_snap.py / m_mesh.py docs), NOT plane_v1/depth_pe2. Nearest-downsampled to 480x270, divided by r, 0 where invalid.
  normal : NO MoGe normals. NNNNNN_normal.npy is a constant 0.5 placeholder (= zero vector after MonoSDF's *2-1) because SceneDatasetDN zips
           depth and normal file lists (no normal files -> no data); the v3 conf sets normal_l1_weight = normal_cos_weight = 0 as well.
  mask   : depth valid (> 0.05 m) & image-valid vm (black undistortion border excluded), same rule as v1/v2.
  scale  : centre and r are READ from the v1 data meta.json (not recomputed), so cameras.npz / metric scale are identical to v1/v2.
Files (index = keyframe order 0..493): NNNNNN_rgb.png (INTER_AREA), NNNNNN_depth.npy, NNNNNN_normal.npy, NNNNNN_mask.npy, cameras.npz, meta.json.
python s_monosdf_data_v3.py OUT_SCAN_DIR V1_SCAN_DIR"""
import json, sys, time
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams, DUMP, OUT as MV, jdump

CHK = MV / "depth_all_chk"


def main():
    out = Path(sys.argv[1]); v1 = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
    assert out.resolve() != v1.resolve()
    m1 = json.loads((v1 / "meta.json").read_text()); c = np.array(m1["centre"], float); r = float(m1["r"])
    kf, T, K, W, H, vm = cams(); w, h = W // 2, H // 2
    assert len(kf) == m1["n"]
    Kh = K.copy(); Kh[0, 0] /= 2; Kh[1, 1] /= 2; Kh[0, 2] = (K[0, 2] + 0.5) / 2 - 0.5; Kh[1, 2] = (K[1, 2] + 0.5) / 2 - 0.5
    camd = np.array([np.linalg.norm(T[i][:3, 3] - c) for i in range(len(kf))]); assert camd.max() < 0.95 * r, (camd.max(), r)
    S = np.eye(4); S[:3, :3] *= r; S[:3, 3] = c; K4 = np.eye(4); K4[:3, :3] = Kh; cd = {}
    vmh = cv2.resize(vm.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
    Nph = np.full((3, h, w), 0.5, np.float32); fr = []
    for ci, i in enumerate(kf):
        nm = f"{int(i):05d}"; im = cv2.imread(str(DUMP / "img" / f"{nm}.png"))
        cv2.imwrite(str(out / f"{ci:06d}_rgb.png"), cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA))
        d = np.load(CHK / f"{nm}.npz"); D = np.where((d["F"] == 1) & np.isfinite(d["Z"]), d["Z"], 0).astype(np.float32)
        Dh = cv2.resize(D, (w, h), interpolation=cv2.INTER_NEAREST); m = (Dh > 0.05) & vmh
        np.save(out / f"{ci:06d}_depth.npy", np.where(m, Dh / r, 0).astype(np.float32))
        np.save(out / f"{ci:06d}_normal.npy", Nph)
        np.save(out / f"{ci:06d}_mask.npy", m.astype(np.float32))
        w2c = np.linalg.inv(T[ci]); cd[f"world_mat_{ci}"] = K4 @ w2c; cd[f"scale_mat_{ci}"] = S
        fr.append(float(m.mean()))
        if ci % 100 == 0:
            print(ci, len(kf), fr[-1], flush=True)
    np.savez(out / "cameras.npz", **cd)
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, n=len(kf), centre=c, r=r, centre_r_from=str(v1 / "meta.json"),
               depth_src=str(CHK), K_half=Kh, cam_max_dist_over_r=float(camd.max() / r), kf=kf,
               mask_mean=float(np.mean(fr)), mask_mean_in_vm=float(np.mean(fr) / vmh.mean())), out / "meta.json")
    print("mask mean", np.mean(fr), "in vm", np.mean(fr) / vmh.mean(), flush=True)


if __name__ == "__main__":
    main()
