"""Run Meta SAM 3D Objects on our SAM 3.1 box masks, sized for a 16 GB GPU.

Differences from the official notebook/inference.py (all to fit 16 GB / offline):
  * every sub-model is loaded on CPU and moved to the GPU only for its stage
    (ss stage: ss cond-embedder + ss generator + ss decoder; slat stage: slat
    cond-embedder + slat generator; decode stage: slat decoders), then moved back.
  * depth model (MoGe v1 'Ruicheng/moge-vitl', not available locally) is removed;
    a MoGe-2 ViT-L pointmap made by s3d_pointmap.py is passed via pointmap=.
  * optional --wdtype bf16/fp16 casts the two big generators' weights.
  * kaolin replaced by a tiny shim (shims/kaolin) - only check_tensor is used.

usage: python s3d_run.py --boxes boxes.json --only 17 --out OUTDIR [--formats gaussian,mesh]
"""
import argparse, json, os, sys, time, subprocess

os.environ.setdefault("HF_HUB_OFFLINE", "1")
os.environ.setdefault("LIDRA_SKIP_INIT", "true")
os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.expanduser("~/scanner/sam3d_src")
sys.path.insert(0, os.path.join(HERE, "shims"))
sys.path.insert(0, SRC)

ap = argparse.ArgumentParser()
ap.add_argument("--boxes", required=True)
ap.add_argument("--only", default="")  # comma list of n
ap.add_argument("--out", required=True)
ap.add_argument("--ckpt", default=os.path.expanduser("~/scanner/models_dc/sam3d_objects/checkpoints/hf"))
ap.add_argument("--img_dir", default=os.path.expanduser("~/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba/img"))
ap.add_argument("--mask_dir", default=os.path.expanduser("~/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/sam31_preview"))
ap.add_argument("--pm_dir", required=True)
ap.add_argument("--formats", default="gaussian")
ap.add_argument("--ds", type=int, default=1, help="downsample_ss_dist")
ap.add_argument("--wdtype", default="fp32", choices=["fp32", "bf16", "fp16"])
ap.add_argument("--seed", type=int, default=42)
ap.add_argument("--ss_steps", type=int, default=0)
ap.add_argument("--slat_steps", type=int, default=0)
ap.add_argument("--texture", action="store_true", help="official mesh postprocess + texture baking (needs nvdiffrast, gsplat)")
args = ap.parse_args()

import numpy as np
import torch
from PIL import Image
from omegaconf import OmegaConf
from hydra.utils import instantiate
from loguru import logger
import sam3d_objects  # noqa
from sam3d_objects.pipeline import inference_pipeline as ip
from sam3d_objects.pipeline.inference_pipeline_pointmap import camera_to_pytorch3d_camera
from pytorch3d.transforms import Transform3d
from sam3d_objects.model.backbone.tdfy_dit.utils import render_utils as _ru

# texture baking renders the gaussians with backend "inria" (diff_gaussian_rasterization), which is not
# in the official requirements; force the gsplat backend instead.
_orig_rf = _ru.render_frames


def _rf_gsplat(sample, extrinsics, intrinsics, options={}, *a, **k):
    options = dict(options); options.setdefault("backend", "gsplat")
    return _orig_rf(sample, extrinsics, intrinsics, options, *a, **k)


_ru.render_frames = _rf_gsplat

os.makedirs(args.out, exist_ok=True)
STATS = {"started": time.strftime("%Y-%m-%d %H:%M:%S"), "args": vars(args), "torch": torch.__version__}


def smi_used():
    try:
        return int(subprocess.check_output(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"]).decode().split()[0])
    except Exception:
        return -1


STATS["smi_baseline_mib"] = smi_used()
SMI_PEAK = [0]


def _poll():
    while True:
        SMI_PEAK[0] = max(SMI_PEAK[0], smi_used())
        time.sleep(0.5)


import threading
threading.Thread(target=_poll, daemon=True).start()

# ---- load everything on CPU -------------------------------------------------
_orig_load = ip.InferencePipeline.instantiate_and_load_from_pretrained


def _cpu_load(self, config, ckpt_path, state_dict_fn=None, state_dict_key="state_dict", device="cuda"):
    return _orig_load(self, config, ckpt_path, state_dict_fn=state_dict_fn, state_dict_key=state_dict_key, device="cpu")


ip.InferencePipeline.instantiate_and_load_from_pretrained = _cpu_load

cfg = OmegaConf.load(os.path.join(args.ckpt, "pipeline.yaml"))
cfg.rendering_engine = "nvdiffrast" if args.texture else "pytorch3d"
cfg.compile_model = False
cfg.workspace_dir = args.ckpt
cfg.depth_model = None
cfg.device = "cpu"
cfg.downsample_ss_dist = args.ds
cfg.decode_formats = args.formats.split(",")
t0 = time.time()
with torch.device("cpu"):
    pipe = instantiate(cfg)
pipe.device = torch.device("cuda")
STATS["load_s"] = round(time.time() - t0, 1)
logger.info(f"pipeline loaded on CPU in {STATS['load_s']}s")

M = pipe.models
CE = pipe.condition_embedders
WD = {"fp32": None, "bf16": torch.bfloat16, "fp16": torch.float16}[args.wdtype]
if WD is not None:
    for k in ("ss_generator", "slat_generator"):
        M[k].to(WD)
    for k in ("ss_condition_embedder", "slat_condition_embedder"):
        CE[k].to(WD)


def nparams(m):
    return sum(p.numel() for p in m.parameters()) / 1e6


STATS["params_M"] = {k: round(nparams(v), 1) for k, v in M.items() if v is not None}
STATS["params_M"].update({k: round(nparams(v), 1) for k, v in CE.items() if v is not None})
logger.info(f"params (M): {STATS['params_M']}")

STAGE = {}


def offload(name, mods, fn):
    def w(*a, **k):
        torch.cuda.synchronize()
        torch.cuda.reset_peak_memory_stats()
        t = time.time()
        for m in mods():
            m.to("cuda")
        try:
            out = fn(*a, **k)
            torch.cuda.synchronize()
            return out
        finally:
            STAGE[name] = {"s": round(time.time() - t, 1),
                           "peak_alloc_mib": round(torch.cuda.max_memory_allocated() / 2**20),
                           "peak_reserved_mib": round(torch.cuda.max_memory_reserved() / 2**20),
                           "smi_mib": smi_used()}
            for m in mods():
                m.to("cpu")
            torch.cuda.empty_cache()
            logger.info(f"stage {name}: {STAGE[name]}")
    return w


pipe.sample_sparse_structure = offload("ss", lambda: [M["ss_generator"], M["ss_decoder"], CE["ss_condition_embedder"]], pipe.sample_sparse_structure)
pipe.sample_slat = offload("slat", lambda: [M["slat_generator"], CE["slat_condition_embedder"]], pipe.sample_slat)
pipe.decode_slat = offload("decode", lambda: [m for k, m in M.items() if k.startswith("slat_decoder") and m is not None], pipe.decode_slat)
pipe.postprocess_slat_output = offload("post", lambda: [], pipe.postprocess_slat_output)

R = Transform3d().rotate(camera_to_pytorch3d_camera(device="cpu").rotation)

boxes = json.load(open(args.boxes))
only = {int(x) for x in args.only.split(",") if x}
results = []
for b in boxes:
    n = b["n"]
    if only and n not in only:
        continue
    kf, j = b["kf"], b["j"]
    img = np.asarray(Image.open(os.path.join(args.img_dir, f"{kf:05d}.png")).convert("RGB"))
    z = np.load(os.path.join(args.mask_dir, f"{kf:05d}.npz"))
    N, H, W = [int(v) for v in z["shape"]]
    m = np.unpackbits(z["masks"], axis=-1)[:, :, :W][j].astype(bool)
    if m.shape != img.shape[:2]:
        m = np.asarray(Image.fromarray(m.astype(np.uint8) * 255).resize((img.shape[1], img.shape[0]), Image.NEAREST)) > 0
    pm = np.load(os.path.join(args.pm_dir, f"pm_{kf:05d}.npz"))["points"]
    pm_t = R.transform_points(torch.from_numpy(pm).reshape(-1, 3)).reshape(pm.shape)
    rgba = np.concatenate([img, (m.astype(np.uint8) * 255)[..., None]], -1)
    STAGE.clear()
    SMI_PEAK[0] = 0
    torch.cuda.reset_peak_memory_stats()
    t = time.time()
    rec = {"n": n, "kf": kf, "j": j, "mask_px": int(m.sum()), "img_hw": list(img.shape[:2])}
    try:
        out = pipe.run(rgba, None, args.seed, stage1_only=False, with_mesh_postprocess=args.texture,
                       with_texture_baking=args.texture, with_layout_postprocess=False, use_vertex_color=not args.texture,
                       stage1_inference_steps=args.ss_steps or None, stage2_inference_steps=args.slat_steps or None,
                       pointmap=pm_t, decode_formats=args.formats.split(","))
        rec["ok"] = True
        rec["total_s"] = round(time.time() - t, 1)
        if out.get("gs") is not None:
            p = os.path.join(args.out, f"box_{n:02d}.ply")
            out["gs"].save_ply(p)
            rec["ply"] = p
            rec["n_gauss"] = int(out["gs"].get_xyz.shape[0])
        if out.get("glb") is not None:
            p = os.path.join(args.out, f"box_{n:02d}.glb")
            out["glb"].export(p)
            rec["glb"] = p
            rec["n_faces"] = int(len(out["glb"].faces))
        for k in ("rotation", "translation", "scale"):
            if k in out:
                rec[k] = out[k].detach().float().cpu().numpy().tolist()
        rec["n_coords"] = int(out["coords"].shape[0]) if "coords" in out else None
        rec["n_coords_original"] = int(out["coords_original"].shape[0]) if "coords_original" in out else None
    except torch.OutOfMemoryError as e:
        rec["ok"] = False
        rec["error"] = "OOM: " + str(e)[:400]
        rec["total_s"] = round(time.time() - t, 1)
    except Exception as e:
        import traceback
        traceback.print_exc()
        rec["ok"] = False
        rec["error"] = repr(e)[:400]
        rec["total_s"] = round(time.time() - t, 1)
    rec["stages"] = dict(STAGE)
    rec["peak_stage_alloc_mib"] = max([v["peak_alloc_mib"] for v in STAGE.values()] or [0])
    rec["peak_stage_smi_mib"] = max([v["smi_mib"] for v in STAGE.values()] or [0])
    rec["smi_poll_peak_mib"] = SMI_PEAK[0]  # whole-GPU incl. ~3.4-4.6 GB of Windows desktop apps
    logger.info(f"RESULT {json.dumps(rec)[:1500]}")
    results.append(rec)
    torch.cuda.empty_cache()
    STATS["results"] = results
    STATS["finished"] = time.strftime("%Y-%m-%d %H:%M:%S")
    json.dump(STATS, open(os.path.join(args.out, f"stats_{args.formats.replace(',', '_')}_{args.wdtype}_ds{args.ds}{'_tex' if args.texture else ''}.json"), "w"), indent=1)
