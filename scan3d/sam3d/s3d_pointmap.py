"""MoGe-2 pointmaps for SAM 3D Objects (run in moge3_venv).

SAM 3D Objects' pipeline.yaml asks for Ruicheng/moge-vitl (MoGe v1), which we do
not have locally. We substitute the local MoGe-2 ViT-L (moge-2-vitl-normal) and feed
the result through the pipeline's `pointmap=` argument.  Output is in MoGe/OpenCV
camera convention (x right, y down, z forward); the runner converts it.

usage: python s3d_pointmap.py <boxes.json> <img_dir> <out_dir>
"""
import json, os, sys, time
import numpy as np
import torch
from PIL import Image
from moge.model.v2 import MoGeModel

boxes_json, img_dir, out_dir = sys.argv[1:4]
os.makedirs(out_dir, exist_ok=True)
os.environ.setdefault("HF_HUB_OFFLINE", "1")
kfs = sorted({b["kf"] for b in json.load(open(boxes_json))})
model = MoGeModel.from_pretrained("Ruicheng/moge-2-vitl-normal").cuda().eval()
for kf in kfs:
    out = os.path.join(out_dir, f"pm_{kf:05d}.npz")
    if os.path.exists(out):
        continue
    img = np.asarray(Image.open(os.path.join(img_dir, f"{kf:05d}.png")).convert("RGB"))
    t = torch.from_numpy(img).float().permute(2, 0, 1).cuda() / 255.0
    t0 = time.time()
    with torch.no_grad():
        o = model.infer(t, force_projection=False, apply_mask=False)
    pts = o["points"].float().cpu().numpy()
    np.savez_compressed(out, points=pts.astype(np.float32),
                        intrinsics=o["intrinsics"].float().cpu().numpy(),
                        mask=o["mask"].cpu().numpy() if "mask" in o else np.ones(pts.shape[:2], bool),
                        src=os.path.join(img_dir, f"{kf:05d}.png"), model="Ruicheng/moge-2-vitl-normal")
    fin = np.isfinite(pts).all(-1)
    print(kf, img.shape, "finite", fin.mean(), "z med", np.median(pts[fin][:, 2]), f"{time.time()-t0:.1f}s", flush=True)
