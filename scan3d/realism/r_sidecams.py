#!/usr/bin/env python3
"""realism B06 (11-30): fake side TRAINING cameras for gsm_train --side-depth (depth-only target, no colour).
usage: r_sidecams.py OUT.npz [--n 400] [--seed 20261201]
Same pose rule as r_v2 build (anchor keyframe, 15-40 cm along the horizontal camera right, 10-25 deg yaw back to the 2 m target, no
crossing the mesh, >= 20 cm from it) but a different seed, and every pose must be >= 10 cm (any angle) away from all 300 ruler v2 side
poses (open + lock) and the 12 R2 views; rejected poses are redrawn. Depth target Z = the ruler v2 FFS-only TSDF mesh (ruler_v2/ffs_mesh.ply)
raycast at 960x540. NOTE (stated in c11 GATE): this is the same mesh G3 measures against -> G3 gains are partly by construction."""
import json, sys, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "appear"))
from common import cams  # noqa: E402
import open3d as o3d

out = Path(sys.argv[1]); n_want = int(sys.argv[sys.argv.index("--n") + 1]) if "--n" in sys.argv else 400
seed = int(sys.argv[sys.argv.index("--seed") + 1]) if "--seed" in sys.argv else 20261201
RV = HERE.parent / "runs/realism_20261129/ruler_v2"; t0 = time.time()
kf, T, K, (W, H), c0 = cams()
m = o3d.io.read_triangle_mesh(str(RV / "ffs_mesh.ply")); Vm = np.asarray(m.vertices, np.float32); Fm = np.asarray(m.triangles, np.uint32)
sc = o3d.t.geometry.RaycastingScene(nthreads=8); sc.add_triangles(o3d.core.Tensor(Vm), o3d.core.Tensor(Fm))
ruler = [np.load(RV / "side_poses.npz")["T"]]
vj = json.loads((HERE.parent / "runs/realism_20261129/ruler/views.json").read_text())
def _views(v):
    out_ = []
    for x in (v["views"] if isinstance(v, dict) and "views" in v else v):
        for key in ("T", "c2w", "Twc", "pose"):
            if isinstance(x, dict) and key in x:
                out_.append(np.array(x[key], float).reshape(4, 4)); break
    return np.array(out_)
RP = np.concatenate(ruler + ([_views(vj)] if len(_views(vj)) else []))
n_rv = len(_views(vj))
rng = np.random.default_rng(seed)
def cast1(o, d):
    return float(sc.cast_rays(o3d.core.Tensor(np.r_[o, d][None].astype(np.float32)))["t_hit"].numpy()[0])
def mind(p):
    return float(sc.compute_distance(o3d.core.Tensor(p[None].astype(np.float32))).numpy()[0])
def yaw(R, a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ R
def far_from_ruler(Tn):   # strict: >= 10 cm from EVERY ruler pose whatever the angle (the angle is reported only)
    dt = np.linalg.norm(RP[:, :3, 3] - Tn[:3, 3], axis=1)
    return bool(np.all(dt >= 0.10)), float(dt.min())
poses, mins, tries = [], [], 0
while len(poses) < n_want and tries < 50 * n_want:
    tries += 1; c = int(rng.integers(len(kf))); R0 = T[c][:3, :3]; o = T[c][:3, 3]
    r = R0[:, 0].copy(); r[1] = 0; r /= np.linalg.norm(r); d = rng.uniform(0.15, 0.40); sgn = rng.choice([-1, 1]); ang = np.deg2rad(rng.uniform(10, 25))
    p = o + sgn * d * r
    if cast1(o, sgn * r) < d + 0.2 or mind(p) < 0.2:
        continue
    tgt = o + R0[:, 2] * 2.0; best = None
    for s2 in (1, -1):
        Rn = yaw(R0, s2 * ang); v = tgt - p; v /= np.linalg.norm(v); cv = float(Rn[:, 2] @ v)
        if best is None or cv > best[0]:
            best = (cv, Rn)
    Tn = np.eye(4); Tn[:3, :3] = best[1]; Tn[:3, 3] = p
    ok, dmin = far_from_ruler(Tn)
    if ok:
        poses.append(Tn); mins.append(dmin)
P = np.stack(poses)
vv, uu = np.mgrid[0:H, 0:W]; dc = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones_like(uu, float)], -1).reshape(-1, 3)
Z = np.zeros((len(P), H, W), np.float16)
for i, Tn in enumerate(P):
    dw = dc @ Tn[:3, :3].T; nr = np.linalg.norm(dw, axis=1)
    t = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(Tn[:3, 3], dw.shape), dw / nr[:, None]], 1).astype(np.float32)))["t_hit"].numpy()
    z = (t / nr).reshape(H, W); z[~np.isfinite(z) | (z > 20)] = 0; Z[i] = z.astype(np.float16)
np.savez(out, T=P, Z=Z)
info = dict(made=time.strftime("%F %T"), n=len(P), tries=tries, seed=seed, n_ruler_poses=len(RP), n_r2_views=n_rv,
            min_dist_to_any_ruler_pose_m=dict(min=float(np.min(mins)), median=float(np.median(mins))), mesh_hit=float((Z > 0).mean()), runtime_s=round(time.time() - t0, 1))
Path(str(out).replace(".npz", ".json")).write_text(json.dumps(info, indent=1)); print(json.dumps(info))
