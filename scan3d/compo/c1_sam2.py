#!/usr/bin/env python3
"""compo step 1 (GPU, sam2 env): SAM 2.1 large video tracking of the frozen objects over the 24 desk keyframes.
Prompts = clicks.json prompt_kf click (+ optional extra positive/negative points on the SAME prompt kf from prompts_extra.json).
out: seg/frames/*.jpg, seg/labels/<kf>.png (0 = none, i+1 = object i), seg/logits_max.npz, seg/seg.json
usage: c1_sam2.py [--extra prompts_extra.json] [--seg seg2]   (seg = run 1 = the G1 verdict; seg2 = extra prompt-kf points, downstream only)"""
import json, sys, time, hashlib
from pathlib import Path

import cv2
import numpy as np
import torch

HOME = Path.home()
SCAN3D = HOME / "scanner/StereoDepthSeg-gsmap/scan3d"
OUT = SCAN3D / "runs/compo_20261129"; SEG = OUT / (sys.argv[sys.argv.index("--seg") + 1] if "--seg" in sys.argv else "seg")
DUMP = SCAN3D / "runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba"
CK = HOME / "scanner/compo_env/ckpt/sam2.1_hiera_large.pt"
CFG = "configs/sam2.1/sam2.1_hiera_l.yaml"


def main():
    torch.cuda.set_per_process_memory_fraction(0.85)
    sys.path.insert(0, str(SCAN3D / "gsplat")); import gpu_guard  # noqa: E402
    reg = json.loads((OUT / "region.json").read_text()); kfs = reg["kf"]
    cl = json.loads((OUT / "clicks.json").read_text()); names = list(cl["objects"])
    extra = {}
    if "--extra" in sys.argv:
        extra = json.loads((OUT / sys.argv[sys.argv.index("--extra") + 1]).read_text())["objects"]
    (SEG / "frames").mkdir(parents=True, exist_ok=True); (SEG / "labels").mkdir(parents=True, exist_ok=True)
    for i, k in enumerate(kfs):
        cv2.imwrite(str(SEG / "frames" / f"{i:05d}.jpg"), cv2.imread(str(DUMP / "img" / f"{k:05d}.png")), [cv2.IMWRITE_JPEG_QUALITY, 95])
    from sam2.build_sam import build_sam2_video_predictor
    t0 = time.time()
    with gpu_guard.job("compo sam2 " + str(SEG)):
        pred = build_sam2_video_predictor(CFG, str(CK), device="cuda")
        with torch.inference_mode(), torch.autocast("cuda", dtype=torch.bfloat16):
            st = pred.init_state(video_path=str(SEG / "frames"))
            used = {}
            for oi, nm in enumerate(names):
                o = cl["objects"][nm]; pk = o["prompt_kf"]; fi = kfs.index(pk)
                pts = [o["clicks"][str(pk)]]; lab = [1]
                for e in extra.get(nm, {}).get("pos", []):
                    pts.append(e); lab.append(1)
                for e in extra.get(nm, {}).get("neg", []):
                    pts.append(e); lab.append(0)
                pred.add_new_points_or_box(st, frame_idx=fi, obj_id=oi + 1, points=np.array(pts, np.float32), labels=np.array(lab, np.int32))
                used[nm] = dict(frame=fi, kf=pk, points=pts, labels=lab)
            L = np.full((len(kfs), len(names), 540, 960), -1e4, np.float16)
            last = max(u["frame"] for u in used.values())
            for rev, sf in ((False, 0), (True, last)):
                for fi, ids, lg in pred.propagate_in_video(st, start_frame_idx=sf, reverse=rev):
                    for j, oid in enumerate(ids):
                        L[fi, oid - 1] = np.maximum(L[fi, oid - 1], lg[j, 0].float().cpu().numpy().astype(np.float16))
    lab = np.where(L.max(1) > 0, L.argmax(1) + 1, 0).astype(np.uint8)
    area = {}
    for i, k in enumerate(kfs):
        cv2.imwrite(str(SEG / "labels" / f"{k:05d}.png"), lab[i])
        area[k] = {nm: int((lab[i] == oi + 1).sum()) for oi, nm in enumerate(names)}
    np.savez_compressed(SEG / "logits_max.npz", L=L.max(1).astype(np.float16))
    sha = hashlib.sha256(CK.read_bytes()).hexdigest()
    (SEG / "seg.json").write_text(json.dumps(dict(made=time.strftime("%F %T"), model="SAM 2.1 hiera large (Apache-2.0)", ckpt=str(CK), ckpt_sha256=sha,
                                                  cfg=CFG, kf=kfs, names=names, prompts=used, area_px=area, runtime_s=round(time.time() - t0, 1),
                                                  peak_mem_gb=round(torch.cuda.max_memory_allocated() / 1e9, 2)), indent=1))
    print("done", round(time.time() - t0, 1), "s, peak", round(torch.cuda.max_memory_allocated() / 1e9, 2), "GB")


if __name__ == "__main__":
    main()
