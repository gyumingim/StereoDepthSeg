#!/usr/bin/env python3
"""realism_20261129 ruler SANITY check (11-30 v4, after the c00 Fable meta check). NOT a new ruler and never used for a verdict.
Question: is G3 'floater' (rendered expected depth > max(5 cm, 5 %) in front of the FFS TSDF mesh) a real floater measure, or mostly the
reference mesh's own holes / see-through? Score the same G3 code (r_v2.g3g4, model=None) at TRAINING keyframe poses (every 5th of 494),
where the splat was fit to the photos and FFS depth: floater should be near 0 there. Floater pixels are split by whether that keyframe's
own FFS fused depth is valid (F == 1) at the pixel, and by FFS depth agreement with the mesh.
  python r_sanity_kf.py OUT.json name=path/gaussians.pt [...]
"""
import json, sys, time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
import r_v2  # noqa: E402
from r_v2 import FUSED, RV, Map, cams, g3g4, vmask  # noqa: E402


def main():
    import open3d as o3d
    import torch
    out = Path(sys.argv[1]); maps = dict(s.split("=", 1) for s in sys.argv[2:])
    r_v2.check_frozen()
    kf, T, K, (W, H), c0 = cams(); vm = vmask(c0, W, H); sel = list(range(0, len(kf), 5))
    m = o3d.io.read_triangle_mesh(str(RV / "ffs_mesh.ply")); sc = o3d.t.geometry.RaycastingScene(nthreads=8)
    sc.add_triangles(o3d.core.Tensor(np.asarray(m.vertices, np.float32)), o3d.core.Tensor(np.asarray(m.triangles, np.uint32)))
    vv, uu = np.mgrid[0:H, 0:W]; dc = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones_like(uu, float)], -1).reshape(-1, 3)
    Dm, F = [], []
    for c in sel:
        Tn = T[c]; dw = dc @ Tn[:3, :3].T; nrm = np.linalg.norm(dw, axis=1)
        rays = np.concatenate([np.broadcast_to(Tn[:3, 3], dw.shape), dw / nrm[:, None]], 1).astype(np.float32)
        t = sc.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy(); z = (t / nrm).reshape(H, W); z[~np.isfinite(z)] = 0; z[z > 20] = 0
        Dm.append(z.astype(np.float32))
        d = np.load(FUSED / f"{int(kf[c]):05d}.npz"); F.append(((d["F"] == 1) & np.isfinite(d["Z"]), d["Z"]))
    res = dict(made=time.strftime("%F %T"), note=__doc__.split("\n")[1], poses=[int(kf[c]) for c in sel], maps={})
    for nm, p in maps.items():
        lite = 0
        if ":lite" in p:
            p, lite = p.split(":lite")[0], int(p.split(":lite")[1])
        mp = Map(p, lite=lite); g = g3g4(mp, T[sel], np.stack(Dm), vm, K, None)
        # split floater pixels by FFS validity (re-render the alpha / ED once more; cheap)
        n_f, n_f_ffs, n_f_noffs, n_f_ffsagree = 0, 0, 0, 0
        for i, c in enumerate(sel):
            _, ed, al = mp.render(np.linalg.inv(T[c]), K); ed = ed.cpu().numpy(); al = al.cpu().numpy(); D = Dm[i]
            hit = (D > 0) & vm; fl = (al >= 0.5) & hit & (ed < D - np.maximum(0.05, 0.05 * D)); fv, Z = F[i]
            n_f += int(fl.sum()); n_f_ffs += int((fl & fv).sum()); n_f_noffs += int((fl & ~fv).sum())
            n_f_ffsagree += int((fl & fv & (np.abs(np.nan_to_num(Z) - D) < np.maximum(0.05, 0.05 * D))).sum())
        res["maps"][nm] = dict(map=p, hole=g["hole"], floater=g["floater"], needle=g["needle"], behind=g["behind"], g3=g["g3"],
                               floater_px=n_f, floater_px_where_ffs_valid=n_f_ffs, floater_px_where_no_ffs=n_f_noffs,
                               floater_px_ffs_agrees_with_mesh=n_f_ffsagree, per_pose_floater=g["per_pose"]["floater"])
        print(nm, {k: v for k, v in res["maps"][nm].items() if k != "per_pose_floater" and k != "map"}, flush=True)
        del mp; torch.cuda.empty_cache()
    out.parent.mkdir(parents=True, exist_ok=True); out.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
