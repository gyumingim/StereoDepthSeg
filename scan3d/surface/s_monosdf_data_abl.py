#!/usr/bin/env python3
"""surface_20261205 MonoSDF ablation data (2026-12-06 overnight: does plane snapping / normals help?). One builder for the 2x2 + MoGe-3 arms;
the per-factor rules are copied verbatim from the two existing builders:
  --depth pe2 : s_monosdf_data.py    rule = mvsa_20261205/plane_v1/depth_pe2 Z where F > 0   (plane snapping ON, = v1/v2 data)
  --depth chk : s_monosdf_data_v3.py rule = mvsa_20261205/depth_all_chk  Z where F == 1  (plane snapping OFF, raw cross-checked MVSA, = v3 data)
  --normals none  : constant 0.5 placeholder (= zero vector after MonoSDF's *2-1), as v3; the conf must set normal weights 0 as well
  --normals moge2 : gsmap_20261125_121801_v2/depth_moge_n (MoGe-2 vitl-normal), same code as s_monosdf_data.py (C mask, nearest, renormalise)
  --normals moge3 : surface_20261205/moge3_vitg_n (MoGe-3 vitg fp16, s_moge3_normals.py 2026-12-06, user request: same dump images, fov_x from
                    Kr, depth_moge_n npz format Z/C/N, camera frame x right y down z forward; kf 248 vs MoGe-2 median angle 4.0 deg, vs the c05b3
                    fp32 vitg run 0.1 deg), same code as moge2.
  depth nearest-downsampled to 480x270, / r, 0 where invalid; mask = depth > 0.05 m & image-valid vm (both builders).
  centre / r READ from the v1 data meta.json (as s_monosdf_data_v3.py) -> cameras.npz identical to v1/v2/v3.
python s_monosdf_data_abl.py OUT_SCAN_DIR V1_SCAN_DIR --depth pe2|chk --normals none|moge2|moge3"""
import argparse, json, sys, time
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams, DUMP, V2, OUT as MV, jdump

DEPTH = {"pe2": (MV / "plane_v1/depth_pe2", lambda F: F > 0), "chk": (MV / "depth_all_chk", lambda F: F == 1)}
NORM = {"moge2": V2 / "depth_moge_n", "moge3": V2.parent / "surface_20261205/moge3_vitg_n"}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("v1")
    ap.add_argument("--depth", required=True, choices=list(DEPTH)); ap.add_argument("--normals", required=True, choices=["none", "moge2", "moge3"])
    a = ap.parse_args()
    out = Path(a.out); v1 = Path(a.v1); assert not (out / "meta.json").exists(), "data folder exists - not overwriting"
    out.mkdir(parents=True, exist_ok=True); assert out.resolve() != v1.resolve()
    m1 = json.loads((v1 / "meta.json").read_text()); c = np.array(m1["centre"], float); r = float(m1["r"])
    kf, T, K, W, H, vm = cams(); w, h = W // 2, H // 2
    assert len(kf) == m1["n"]
    Kh = K.copy(); Kh[0, 0] /= 2; Kh[1, 1] /= 2; Kh[0, 2] = (K[0, 2] + 0.5) / 2 - 0.5; Kh[1, 2] = (K[1, 2] + 0.5) / 2 - 0.5
    camd = np.array([np.linalg.norm(T[i][:3, 3] - c) for i in range(len(kf))]); assert camd.max() < 0.95 * r, (camd.max(), r)
    S = np.eye(4); S[:3, :3] *= r; S[:3, 3] = c; K4 = np.eye(4); K4[:3, :3] = Kh; cd = {}
    vmh = cv2.resize(vm.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
    Nph = np.full((3, h, w), 0.5, np.float32); fr = []; nfr = []
    dsrc, dsel = DEPTH[a.depth]; nsrc = NORM.get(a.normals)
    for ci, i in enumerate(kf):
        nm = f"{int(i):05d}"; im = cv2.imread(str(DUMP / "img" / f"{nm}.png"))
        cv2.imwrite(str(out / f"{ci:06d}_rgb.png"), cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA))
        d = np.load(dsrc / f"{nm}.npz"); D = np.where(dsel(d["F"]) & np.isfinite(d["Z"]), d["Z"], 0).astype(np.float32)
        Dh = cv2.resize(D, (w, h), interpolation=cv2.INTER_NEAREST); m = (Dh > 0.05) & vmh
        if nsrc is None:
            Nout = Nph
        else:
            n = np.load(nsrc / f"{nm}.npz"); N = n["N"].astype(np.float32); N[~(n["C"] > 0)] = 0
            Nh = cv2.resize(N, (w, h), interpolation=cv2.INTER_NEAREST); ln = np.linalg.norm(Nh, axis=-1, keepdims=True)
            Nh = np.where(ln > 0.5, Nh / np.maximum(ln, 1e-6), 0); nfr.append(float((ln[..., 0] > 0.5).mean()))
            Nout = ((Nh.transpose(2, 0, 1) + 1) / 2).astype(np.float32)
        np.save(out / f"{ci:06d}_depth.npy", np.where(m, Dh / r, 0).astype(np.float32))
        np.save(out / f"{ci:06d}_normal.npy", Nout)
        np.save(out / f"{ci:06d}_mask.npy", m.astype(np.float32))
        w2c = np.linalg.inv(T[ci]); cd[f"world_mat_{ci}"] = K4 @ w2c; cd[f"scale_mat_{ci}"] = S
        fr.append(float(m.mean()))
        if ci % 100 == 0:
            print(ci, len(kf), fr[-1], flush=True)
    np.savez(out / "cameras.npz", **cd)
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, args=vars(a), n=len(kf), centre=c, r=r, centre_r_from=str(v1 / "meta.json"),
               depth_src=str(dsrc), normal_src=str(nsrc) if nsrc else "none (0.5 placeholder)", K_half=Kh, cam_max_dist_over_r=float(camd.max() / r), kf=kf,
               mask_mean=float(np.mean(fr)), mask_mean_in_vm=float(np.mean(fr) / vmh.mean()), normal_valid_mean=float(np.mean(nfr)) if nfr else 0.0),
          out / "meta.json")
    print("mask mean", np.mean(fr), "in vm", np.mean(fr) / vmh.mean(), flush=True)


if __name__ == "__main__":
    main()
