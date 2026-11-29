#!/usr/bin/env python3
"""compo2 M3 (GPU, trellis env): shape-locked TRELLIS v1 image-large. Stage 1 (sparse structure sampling) is NOT run; the M1 v2 hull
is placed in the unit cube (frame a1, a2, up = TRELLIS x, y, z-up; centre = bbox middle; longest side = 0.95), voxelised exactly as
TRELLIS training (open3d create_from_triangle_mesh_within_bounds, voxel 1/64, coords = grid_index), and only stage 2 runs:
sample_slat(cond, coords) with the object's 4 RGBA crops from compo_20261129 (multi-image stochastic, default steps), then
decode_slat(['mesh']). Mesh mapped back with the inverse placement (no ICP / no scale fit). Colours discarded.
Convention check: median distance decoded vertex -> placed hull surface <= 1 voxel (1/64), else 'skipped'.
run from ~/scanner/compo_env/TRELLIS with PYTHONPATH=../stubs ATTN_BACKEND=sdpa XFORMERS_DISABLED=1 SPARSE_ATTN_BACKEND=xformers SPCONV_ALGO=native
out: runs/compo2_20261129/obj/<name>/m3_s<seed>.ply (world, <= 30k faces), obj/m3.json"""
import json, os, sys, time
from pathlib import Path

import numpy as np
import open3d as o3d
import torch
import trimesh
from PIL import Image

HOME = Path.home(); SCAN3D = HOME / "scanner/StereoDepthSeg-gsmap/scan3d"
OUT1 = SCAN3D / "runs/compo_20261129"; OUT2 = SCAN3D / "runs/compo2_20261129"
CK = HOME / "scanner/compo_env/ckpt/TRELLIS-image-large"


def main():
    sys.path.insert(0, str(SCAN3D / "gsplat")); import gpu_guard  # noqa: E402
    names = json.loads((OUT1 / "seg2/seg.json").read_text())["names"]; res = {}; t0 = time.time()
    with gpu_guard.job("compo2 m3 trellis " + str(OUT2)):
        from trellis.pipelines import TrellisImageTo3DPipeline
        pipe = TrellisImageTo3DPipeline.from_pretrained(str(CK)); pipe.cuda()
        for nm in names:
            od = OUT2 / "obj" / nm; hp = od / "m1v2.ply"
            if not hp.exists():
                res[nm] = dict(skipped="no M1 v2 hull"); continue
            Rf = np.array(json.loads((od / "m1v2.json").read_text())["Rf"])
            hm = trimesh.load(hp, process=False); q = np.asarray(hm.vertices) @ Rf.T
            c = (q.min(0) + q.max(0)) / 2; s = 0.95 / float((q.max(0) - q.min(0)).max()); x = (q - c) * s
            m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.clip(x, -0.5 + 1e-6, 0.5 - 1e-6)), o3d.utility.Vector3iVector(np.asarray(hm.faces)))
            vg = o3d.geometry.VoxelGrid.create_from_triangle_mesh_within_bounds(m, voxel_size=1 / 64, min_bound=(-0.5,) * 3, max_bound=(0.5,) * 3)
            gi = np.array([v.grid_index for v in vg.get_voxels()]); assert gi.min() >= 0 and gi.max() < 64
            coords = torch.from_numpy(np.concatenate([np.zeros((len(gi), 1)), gi], 1)).int().cuda()
            ims = [pipe.preprocess_image(Image.open(p).convert("RGBA")) for p in sorted((OUT1 / "obj" / nm).glob("crop_*.png"))]
            cond = pipe.get_cond(ims); cond["neg_cond"] = cond["neg_cond"][:1]
            sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(x.astype(np.float32)), o3d.core.Tensor(np.asarray(hm.faces).astype(np.uint32)))
            res[nm] = dict(voxels=int(len(gi)), scale_cube_per_m=round(s, 4), voxel_m=round(1 / 64 / s, 4), inputs=len(ims))
            print(nm, res[nm], flush=True)
            for sd in (0, 1):
                t1 = time.time(); torch.cuda.empty_cache(); torch.cuda.reset_peak_memory_stats(); torch.manual_seed(sd)
                steps = pipe.slat_sampler_params.get("steps")
                try:
                    with torch.no_grad(), pipe.inject_sampler_multi_image("slat_sampler", len(ims), steps, mode="stochastic"):
                        slat = pipe.sample_slat(cond, coords, {})
                        mesh = pipe.decode_slat(slat, ["mesh"])["mesh"][0]
                except torch.cuda.OutOfMemoryError as e:     # no retry: object recorded as failed, next object
                    del e; slat = mesh = None; torch.cuda.empty_cache()
                    smp = pipe.slat_sampler          # the injector has no try/finally: restore the original sampler by hand
                    if hasattr(smp, "_old_inference_model"):
                        smp._inference_model = smp._old_inference_model; delattr(smp, "_old_inference_model")
                    res[nm][f"s{sd}"] = dict(error="CUDA OOM under the 0.75 cap", peak_gb=round(torch.cuda.max_memory_allocated() / 1e9, 2)); print(nm, sd, "OOM", flush=True); continue
                V = mesh.vertices.detach().float().cpu().numpy().astype(np.float64); F = mesh.faces.detach().cpu().numpy().astype(np.int64)
                d = sc.compute_distance(o3d.core.Tensor(V.astype(np.float32))).numpy()
                conv = float(np.median(d)) * 64          # in voxels
                mo = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F)); mo.remove_duplicated_vertices()
                if len(mo.triangles) > 30000:
                    mo = mo.simplify_quadric_decimation(30000)
                mo.remove_degenerate_triangles(); mo.remove_unreferenced_vertices()
                Vw = (np.asarray(mo.vertices) / s + c) @ Rf
                r = dict(faces_raw=int(len(F)), faces=int(len(mo.triangles)), conv_check_median_vox=round(conv, 3), conv_ok=bool(conv <= 1.0),
                         p90_vox=round(float(np.percentile(d, 90)) * 64, 3), s=round(time.time() - t1, 1), peak_gb=round(torch.cuda.max_memory_allocated() / 1e9, 2))
                if r["conv_ok"]:
                    trimesh.Trimesh(Vw, np.asarray(mo.triangles), process=False).export(od / f"m3_s{sd}.ply")
                res[nm][f"s{sd}"] = r; print(nm, sd, r, flush=True)
    import subprocess
    commit = subprocess.run(["git", "-C", str(HOME / "scanner/compo_env/TRELLIS"), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    (OUT2 / "obj/m3.json").write_text(json.dumps(dict(made=time.strftime("%F %T"), rules=__doc__, model="TRELLIS v1 image-large (MIT), stage 2 only", ckpt=str(CK),
                                                      trellis_commit=commit, objects=res, runtime_s=round(time.time() - t0, 1)), indent=1))


if __name__ == "__main__":
    main()
