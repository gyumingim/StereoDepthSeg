#!/usr/bin/env python3
"""compo step 3 (GPU, trellis env): TRELLIS v1 image-large, multi-image (the object's 4 RGBA crops, alpha = SAM mask), shape only.
Generated colours/texture are not used (formats=['mesh'] only). Seeds 0 and 1.
run from ~/scanner/compo_env/TRELLIS with PYTHONPATH=../stubs ATTN_BACKEND=xformers SPARSE_ATTN_BACKEND=xformers SPCONV_ALGO=native
out: obj/<name>/gen_s<seed>.ply (raw, TRELLIS unit cube frame), obj/<name>/gen_in_s0_*.png (preprocessed inputs), obj/gen.json"""
import json, os, sys, time
from pathlib import Path

import numpy as np
import torch
from PIL import Image

HOME = Path.home()
SCAN3D = HOME / "scanner/StereoDepthSeg-gsmap/scan3d"
OUT = SCAN3D / "runs/compo_20261129"
CK = HOME / "scanner/compo_env/ckpt/TRELLIS-image-large"


def main():
    sys.path.insert(0, str(SCAN3D / "gsplat")); import gpu_guard  # noqa: E402
    lift = json.loads((OUT / "obj/lift.json").read_text())["objects"]
    seeds = [0, 1]; res = {}
    t0 = time.time()
    with gpu_guard.job("compo trellis " + str(OUT)):
        from trellis.pipelines import TrellisImageTo3DPipeline
        pipe = TrellisImageTo3DPipeline.from_pretrained(str(CK)); pipe.cuda()
        for nm, li in lift.items():
            od = OUT / "obj" / nm
            if li.get("n_fit", 0) < 200:
                res[nm] = dict(skipped="no measured depth to fit (< 200 fused points)"); continue
            crops = sorted(od.glob("crop_*.png"))
            ims = [Image.open(c).convert("RGBA") for c in crops]
            res[nm] = dict(inputs=[c.name for c in crops])
            for sd in seeds:
                t1 = time.time(); torch.cuda.reset_peak_memory_stats()
                out = pipe.run_multi_image(ims, seed=sd, formats=["mesh"], mode="stochastic")
                m = out["mesh"][0]; V = m.vertices.detach().float().cpu().numpy(); F = m.faces.detach().cpu().numpy()
                import trimesh
                trimesh.Trimesh(V, F, process=False).export(od / f"gen_s{sd}.ply")
                res[nm][f"s{sd}"] = dict(verts=int(len(V)), faces=int(len(F)), s=round(time.time() - t1, 1),
                                        peak_gb=round(torch.cuda.max_memory_allocated() / 1e9, 2))
                print(nm, sd, res[nm][f"s{sd}"], flush=True)
            for j, im in enumerate(ims):
                pipe.preprocess_image(im).save(od / f"gen_in_s0_{j}.png")
    import subprocess
    commit = subprocess.run(["git", "-C", str(HOME / "scanner/compo_env/TRELLIS"), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    (OUT / "obj/gen.json").write_text(json.dumps(dict(made=time.strftime("%F %T"), model="TRELLIS v1 image-large (MIT), multi-image stochastic, formats=[mesh]",
                                                     ckpt=str(CK), trellis_commit=commit, env=dict(ATTN=os.environ.get("ATTN_BACKEND"), SPARSE=os.environ.get("SPARSE_ATTN_BACKEND")),
                                                     seeds=seeds, objects=res, runtime_s=round(time.time() - t0, 1)), indent=1))


if __name__ == "__main__":
    main()
