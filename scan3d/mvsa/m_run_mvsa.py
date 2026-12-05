#!/usr/bin/env python3
"""mvsa_20261205: MVSAnywhere (nianticlabs/mvsanywhere git 5bd49bb, hero ckpt, Niantic non-commercial licence = research use only)
per-keyframe depth with OUR BA2 poses + Kr (no pose/intrinsics estimation).
  reference = dump_ba/img/<kf>.png (960x540 undistorted), sources = m_common.src_views (7 keyframes, BA2-pose rule in m_common doc).
  --res pad  : native 960x540, bottom-padded (edge replicate) to 960x544 (model needs H, W % 16 == 0), K unchanged, output cropped back.
  --res 768  : images INTER_AREA-resized to 768x432 (exact 0.8), K scaled (pixel-centre convention), output depth bilinear back to 960x540.
  poses: world rotated to z-up (ScanNet convention named in the README; new = [x, z, -y] of BA2 world, y-down) -> world_T_cam = Rw @ T.
         The cost volume only uses relative poses, so this is a no-op for the geometry (done to follow the README).
  model call = hubconf.MVSAnywhereInference.forward: heuristic depth range from baselines, num_refinement_steps 1, fp32, no fast_cost_volume.
OUT/<kf>.npz: Z float32 (m, z-depth, NaN where sky prob >= .5 or outside the source-view cost-volume mask or Z <= 0.05),
              Zraw float32 (no masking), sky float16, cvm uint8 (cost-volume source mask), src int16 (source kf ids).
  ~/scanner/mvsa_env/bin/python m_run_mvsa.py OUT (test|all|KF,KF,..) [--res pad|768] [--skip-existing]
"""
import argparse, json, sys, time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m_common import *  # noqa

CKPT = Path.home() / "scanner/models_dc/mvsanywhere/mvsanywhere_hero.ckpt"; SRC = Path.home() / "scanner/mvsa_src"
RW = np.eye(4); RW[:3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]


def test_set(kf):
    """26 keyframes evenly spread over the kf order + the 4 white-wall frames used before."""
    sel = set(int(kf[k]) for k in np.linspace(5, len(kf) - 6, 26).round().astype(int)) | set(WHITE)
    return sorted(sel)


def with_neighbours(ids, kf, rad=2):
    pos = {int(i): n for n, i in enumerate(kf)}; out = set()
    for i in ids:
        for d in range(-rad, rad + 1):
            p = pos[i] + d
            if 0 <= p < len(kf):
                out.add(int(kf[p]))
    return sorted(out)


def load_model():
    import torch
    sys.path.insert(0, str(SRC)); sys.path.insert(0, str(SRC / "src"))
    import mvsanywhere.options as options
    from mvsanywhere.utils.model_utils import get_model_class, load_model_inference
    import hubconf
    oh = options.OptionsHandler(); oh.parse_and_merge_options(config_filepaths=str(SRC / "configs/models/mvsanywhere_model.yaml"), ignore_cl_args=True)
    opts = oh.options; opts.load_weights_from_checkpoint = str(CKPT)
    import inspect; torch.serialization.add_safe_globals([c for _, c in inspect.getmembers(options, inspect.isclass) if c.__module__ == options.__name__])  # torch>=2.6 weights_only load: allow-list only the repo option dataclasses
    m = hubconf.MVSAnywhereInference.__new__(hubconf.MVSAnywhereInference); torch.nn.Module.__init__(m)
    m.model = load_model_inference(opts, get_model_class(opts)).eval()
    from torchvision import transforms as Tv
    m.normalize = Tv.Normalize(mean=[0.485, 0.456, 0.406], std=[0.229, 0.224, 0.225])
    return m.cuda().eval()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("which"); ap.add_argument("--res", default="pad", choices=["pad", "768"])
    ap.add_argument("--skip-existing", action="store_true"); ap.add_argument("--nsrc", type=int, default=7)
    a = ap.parse_args(); out = Path(a.out); out.mkdir(parents=True, exist_ok=True); t0 = time.time()
    import torch
    kf, T, K, W, H, vm = cams(); pos = {int(i): n for n, i in enumerate(kf)}
    if a.which == "test":
        ids = with_neighbours(test_set(kf), kf)
    elif a.which == "all":
        ids = [int(i) for i in kf]
    else:
        ids = [int(x) for x in a.which.split(",")]
    if a.res == "pad":
        MW, MH = 960, 544; Km = K.copy()
        prep = lambda im: cv2.copyMakeBorder(im, 0, MH - H, 0, 0, cv2.BORDER_REPLICATE)
    else:
        MW, MH = 768, 432; sx, sy = MW / W, MH / H; Km = K.copy()
        Km[0, 0] *= sx; Km[1, 1] *= sy; Km[0, 2] = (K[0, 2] + 0.5) * sx - 0.5; Km[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
        prep = lambda im: cv2.resize(im, (MW, MH), interpolation=cv2.INTER_AREA)
    K4 = np.eye(4, dtype=np.float32); K4[:3, :3] = Km
    m = load_model(); t_load = time.time() - t0
    cache = {}

    def img_t(i):
        if i not in cache:
            x = torch.from_numpy(prep(rgb(i)).astype(np.float32) / 255).permute(2, 0, 1)
            cache[i] = m.normalize(x)
            if len(cache) > 64:
                cache.pop(next(iter(cache)))
        return cache[i]
    per = []; nsrc = []; torch.cuda.reset_peak_memory_stats(); done = 0
    for n, i in enumerate(ids):
        f = out / f"{i:05d}.npz"
        if a.skip_existing and f.exists():
            continue
        ci = pos[i]; ss = src_views(ci, T, a.nsrc); nsrc.append(len(ss))
        cur = img_t(i)[None].cuda(); src = torch.stack([img_t(int(kf[c])) for c in ss])[None].cuda()
        cp = torch.from_numpy((RW @ T[ci]).astype(np.float32))[None].cuda()
        sp = torch.from_numpy(np.stack([RW @ T[c] for c in ss]).astype(np.float32))[None].cuda()
        ck = torch.from_numpy(K4)[None].cuda(); sk = torch.from_numpy(np.stack([K4] * len(ss)))[None].cuda()
        torch.cuda.synchronize(); t1 = time.time()
        with torch.inference_mode():
            o = m(cur_image=cur, src_image=src, cur_pose=cp, src_pose=sp, cur_intrinsics=ck, src_intrinsics=sk, num_refinement_steps=1)
        torch.cuda.synchronize(); per.append(time.time() - t1)
        d = o["depth_pred_s0_b1hw"][0, 0].float().cpu().numpy(); sky = o["sky_pred_s0_b1hw"][0, 0].float().cpu().numpy()
        cvm = o["overall_mask_bhw"][0].float().cpu().numpy() if o.get("overall_mask_bhw") is not None else np.ones_like(d)
        if cvm.shape != d.shape:
            cvm = cv2.resize(cvm, (d.shape[1], d.shape[0]), interpolation=cv2.INTER_NEAREST)
        if a.res == "pad":
            d, sky, cvm = d[:H], sky[:H], cvm[:H]
        else:
            d = cv2.resize(d, (W, H), interpolation=cv2.INTER_LINEAR); sky = cv2.resize(sky, (W, H), interpolation=cv2.INTER_LINEAR)
            cvm = cv2.resize(cvm, (W, H), interpolation=cv2.INTER_NEAREST)
        ok = np.isfinite(d) & (d > 0.05) & (sky < 0.5) & (cvm > 0.5)
        np.savez_compressed(f, Z=np.where(ok, d, np.nan).astype(np.float32), Zraw=d.astype(np.float32), sky=sky.astype(np.float16),
                            cvm=(cvm > 0.5).astype(np.uint8), src=np.array([int(kf[c]) for c in ss], np.int16))
        done += 1
        if n % 25 == 0:
            print(f"{n}/{len(ids)} kf {i} {per[-1]:.3f}s valid {ok.mean():.3f} gpu {torch.cuda.max_memory_allocated() / 2**30:.2f} GB {time.time() - t0:.0f}s", flush=True)
    meta = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, src_rule=sys.modules["m_common"].__doc__, ckpt=str(CKPT),
                code="nianticlabs/mvsanywhere 5bd49bba0992aa56060e1aa3bb40b2150b04726f", licence="Niantic non-commercial (research use only)",
                res=a.res, model_hw=[MH, MW], n=len(ids), n_written=done, ids=ids, nsrc_min=int(min(nsrc)) if nsrc else None,
                s_per_frame_median=round(float(np.median(per)), 4) if per else None, s_per_frame_first=round(per[0], 3) if per else None,
                gpu_max_alloc_gb=round(torch.cuda.max_memory_allocated() / 2**30, 2), gpu_max_reserved_gb=round(torch.cuda.max_memory_reserved() / 2**30, 2),
                load_s=round(t_load, 1), runtime_s=round(time.time() - t0, 1), torch=torch.__version__)
    jdump(meta, out / "meta.json"); print(json.dumps({k: v for k, v in meta.items() if k not in ("rules", "src_rule", "ids")}), flush=True)


if __name__ == "__main__":
    main()
