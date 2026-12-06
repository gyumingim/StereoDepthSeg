#!/usr/bin/env python3
"""surface_20261205 (user 12-06 evening): MoGe-3 vitg normals for the 494 keyframes, run while MonoSDF v3 trains (shared GPU).
= realism/r_depth_moge3.py (c05b3) with: use_fp16=True, batch 1, torch memory cap --cap-gb (default 5 GB, so the co-running training can not
be pushed into WSL shared memory), no gpu_guard lock (the lock would wait for the training), resumable (existing <kf>.npz skipped).
Intrinsics: MoGe-3 infer() takes only fov_x (no full K / principal point) -> fov_x from our Kr (fx = 643.13, W = 960), as depth_ai.py.
Images: gsmap_20261125_121801_v2/dump_ba/img (= the images of depth_moge_n; identical to ba_partners2 dump images, same Kr).
Output = depth_moge_n format: OUT/<kf>.npz Z (float32 m, NaN invalid), C (float16 mask), N (float16 (H,W,3) camera-frame normal,
x right, y down, z forward) + OUT/meta.json.
  ~/scanner/moge3_venv/bin/python s_moge3_normals.py OUT [--cap-gb 5]"""
import argparse, json, time
from pathlib import Path
import cv2, numpy as np

DUMP = Path("/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/dump_ba")
WEIGHTS = Path.home() / ".cache/huggingface/hub/models--Ruicheng--moge-3-vitg/snapshots/6ef26c5a4b4148dab5ccaacdb08b72dc66380475/model.pt"


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--cap-gb", type=float, default=5.0); ap.add_argument("--half", type=int, default=1); a = ap.parse_args()
    import os
    os.environ["HF_HUB_OFFLINE"] = "1"   # never download
    import torch
    from moge.model.v3 import MoGeModel
    assert WEIGHTS.exists(), WEIGHTS
    tot = torch.cuda.get_device_properties(0).total_memory / 2 ** 30; torch.cuda.set_per_process_memory_fraction(min(0.9, a.cap_gb / tot), 0)
    t0 = time.time(); out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    cams = np.load(DUMP / "cams.npz"); kf, Kr = cams["kf"], cams["Kr"].astype(np.float64); W, H = [int(v) for v in cams["size"]]
    m = MoGeModel.from_pretrained(str(WEIGHTS)).eval(); (m.encoder.half() if a.half else None); m = m.to("cuda"); t_load = time.time() - t0
    MoGeModel.dtype = property(lambda self: torch.float32)  # keep infer() autocast ON with the fp16 encoder
    fov_x = float(np.degrees(2 * np.arctan(W / 2 / Kr[0, 0]))); per = []
    for k, i in enumerate(kf):
        p = out / f"{i:05d}.npz"
        if p.exists():
            continue
        im = cv2.imread(str(DUMP / "img" / f"{i:05d}.png")); torch.cuda.synchronize(); t1 = time.time()
        x = torch.from_numpy(cv2.cvtColor(im, cv2.COLOR_BGR2RGB)).float().div(255).permute(2, 0, 1).cuda()
        with torch.no_grad():
            o = m.infer(x, fov_x=fov_x, use_fp16=True)
        Z = o["depth"].float().cpu().numpy(); M = o["mask"].cpu().numpy().astype(bool); N = o["normal"].float().cpu().numpy()
        torch.cuda.synchronize(); per.append(time.time() - t1)
        Z = np.where(M & np.isfinite(Z), Z, np.nan).astype(np.float32); C = M.astype(np.float32)
        if Z.shape != (H, W):
            Z = cv2.resize(Z, (W, H), interpolation=cv2.INTER_NEAREST); C = cv2.resize(C, (W, H), interpolation=cv2.INTER_NEAREST)
            N = cv2.resize(N, (W, H), interpolation=cv2.INTER_NEAREST)
        np.savez_compressed(p.with_suffix(".tmp.npz"), Z=Z, C=C.astype(np.float16), N=N.astype(np.float16)); p.with_suffix(".tmp.npz").rename(p)
        if k % 20 == 0:
            print(f"moge3 {k}/{len(kf)} {per[-1]:.2f}s gpu {torch.cuda.max_memory_allocated() / 2**30:.2f} GB", flush=True)
    meta = dict(model="Ruicheng/moge-3-vitg", weights=str(WEIGHTS), fov_x_deg=fov_x, metric=True, intrinsics="fov_x only (infer() has no K input)",
                infer_args="resolution_level 9, refine_steps 3, use_fp16=True, batch 1, ViT-g encoder weights cast to fp16 (model.encoder.half(), needed to fit beside the training) if half=1, heads + refiner fp32 under autocast", half=a.half, script=__file__, made=time.strftime("%F %T"), dump=str(DUMP),
                n_kf=int(len(kf)), runtime_s=round(time.time() - t0, 1), load_s=round(t_load, 1),
                per_frame_s_median=round(float(np.median(per)), 3) if per else None, gpu_max_alloc_gb=round(torch.cuda.max_memory_allocated() / 2**30, 2),
                cap_gb=a.cap_gb, torch=torch.__version__)
    (out / "meta.json").write_text(json.dumps(meta, indent=1)); print(json.dumps(meta), flush=True)


if __name__ == "__main__":
    main()
