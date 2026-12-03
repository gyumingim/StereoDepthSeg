"""SAM 3.1 smoke test (12-03): image mode, one keyframe, text prompt "box". Local checkpoint only (HF_HUB_OFFLINE=1, load_from_HF=False).
  HF_HUB_OFFLINE=1 nice -n 10 ~/scanner/sam3_venv/bin/python r_sam31_smoke.py [kf]"""
import os, sys, time, json
os.environ.setdefault("HF_HUB_OFFLINE", "1"); os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
import numpy as np, torch
from PIL import Image
from pathlib import Path
CKPT = Path.home() / "scanner/models_dc/sam3.1/sam3.1_multiplex.pt"
IMG = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba/img"
kf = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
from sam3.model_builder import build_sam3_image_model
from sam3.model.sam3_image_processor import Sam3Processor
t0 = time.time()
model = build_sam3_image_model(checkpoint_path=str(CKPT), load_from_HF=False)
t_load = time.time() - t0
proc = Sam3Processor(model)
files = sorted(IMG.glob("*.png")); f = IMG / f"{kf:05d}.png"
if not f.exists(): f = files[len(files) // 2]
im = Image.open(f).convert("RGB")
torch.cuda.reset_peak_memory_stats(); torch.cuda.synchronize()
times = []
for rep in range(3):
    t1 = time.time()
    with torch.autocast("cuda", dtype=torch.bfloat16):
        st = proc.set_image(im); out = proc.set_text_prompt(state=st, prompt="box")
    torch.cuda.synchronize(); times.append(time.time() - t1)
sc = out["scores"].float().cpu().numpy()
res = dict(img=str(f), size=im.size, load_s=round(t_load, 1), infer_s=[round(t, 3) for t in times], n_det=int(len(sc)), scores=[round(float(s), 3) for s in sc],
           peak_alloc_GB=round(torch.cuda.max_memory_allocated() / 2**30, 2), peak_reserved_GB=round(torch.cuda.max_memory_reserved() / 2**30, 2),
           torch=torch.__version__, made=time.strftime("%F %T"))
print(json.dumps(res))
