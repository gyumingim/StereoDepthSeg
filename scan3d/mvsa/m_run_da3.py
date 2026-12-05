#!/usr/bin/env python3
"""mvsa_20261205: Depth Anything 3 (ByteDance-Seed/Depth-Anything-3 git 3d835ec, weights depth-anything/DA3-LARGE-1.1 from the local HF
cache, CC BY-NC 4.0 = research use only), POSE-CONDITIONED: our BA2 extrinsics (w2c = inv(T)) + Kr are given to model.inference().
One window per test keyframe: kf-order offsets -6 -4 -2 -1 0 +1 +2 +4 +6 (shifted inward at the sequence ends), process_res 504
(upper_bound_resize, library default), align_to_input_ext_scale=True (prediction scaled to the input pose scale = BA2 metres),
ref_view_strategy default. Depth (z) and conf resized bilinearly back to 960x540.
OUT/<kf>.npz: Z float32 (target), C float16 (target conf), ZN float32 (5,H,W) depths of offsets -2..+2 FROM THE SAME WINDOW
(used only for the cross-view test of this target), ids int32 (5,).
  ~/scanner/da3_env/bin/python m_run_da3.py OUT
"""
import json, os, sys, time
from pathlib import Path

import cv2
import numpy as np

os.environ.setdefault("HF_HUB_OFFLINE", "1")
sys.path.insert(0, str(Path(__file__).resolve().parent))
from m_common import *  # noqa
from m_run_mvsa import test_set

OFFS = [-6, -4, -2, -1, 0, 1, 2, 4, 6]


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); t0 = time.time()
    import torch
    sys.path.insert(0, str(Path.home() / "scanner/da3_src/src"))
    from depth_anything_3.api import DepthAnything3
    kf, T, K, W, H, vm = cams(); pos = {int(i): n for n, i in enumerate(kf)}
    m = DepthAnything3.from_pretrained("depth-anything/DA3-LARGE-1.1").to("cuda").eval(); t_load = time.time() - t0
    per = []; torch.cuda.reset_peak_memory_stats(); shapes = None
    for n, i in enumerate(test_set(kf)):
        ci = pos[i]; sh = max(0, -(ci - 6)) - max(0, ci + 6 - (len(kf) - 1)); idx = [ci + sh + o for o in OFFS]
        ims = [rgb(int(kf[c])) for c in idx]; ex = np.stack([np.linalg.inv(T[c]) for c in idx]).astype(np.float32)
        ix = np.stack([K] * len(idx)).astype(np.float32)
        torch.cuda.synchronize(); t1 = time.time()
        with torch.no_grad():
            p = m.inference(ims, extrinsics=ex, intrinsics=ix, align_to_input_ext_scale=True, process_res=504)
        torch.cuda.synchronize(); per.append(time.time() - t1)
        D = np.asarray(p.depth, np.float32); C = np.asarray(p.conf, np.float32); shapes = list(D.shape)
        up = lambda x: cv2.resize(x, (W, H), interpolation=cv2.INTER_LINEAR)
        k0 = idx.index(ci); Z = up(D[k0]); ZN = []; ids = []
        for d in (-2, -1, 0, 1, 2):
            c = ci + d
            if c in idx:
                ZN.append(up(D[idx.index(c)])); ids.append(int(kf[c]))
            else:
                ZN.append(np.full((H, W), np.nan, np.float32)); ids.append(-1)
        np.savez_compressed(out / f"{i:05d}.npz", Z=Z, C=up(C[k0]).astype(np.float16), ZN=np.stack(ZN), ids=np.array(ids, np.int32),
                            win=np.array([int(kf[c]) for c in idx], np.int32))
        print(f"{n} kf {i} {per[-1]:.2f}s depth {shapes} med {np.nanmedian(Z):.2f} gpu {torch.cuda.max_memory_allocated() / 2**30:.2f} GB", flush=True)
    meta = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, weights="depth-anything/DA3-LARGE-1.1 (local HF cache)",
                code="ByteDance-Seed/Depth-Anything-3 3d835ec1a5802d64a8b8b15f817a1ab54809bfe4", licence="CC BY-NC 4.0 (research use only)",
                model_out_shape=shapes, n=len(per), s_per_window_median=round(float(np.median(per)), 3), views_per_window=len(OFFS),
                s_per_view=round(float(np.median(per)) / len(OFFS), 4), gpu_max_alloc_gb=round(torch.cuda.max_memory_allocated() / 2**30, 2),
                load_s=round(t_load, 1), runtime_s=round(time.time() - t0, 1), torch=torch.__version__)
    jdump(meta, out / "meta.json"); print(json.dumps({k: v for k, v in meta.items() if k != "rules"}), flush=True)


if __name__ == "__main__":
    main()
