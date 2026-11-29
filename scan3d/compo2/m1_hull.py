#!/usr/bin/env python3
"""compo2 M1 (CPU): measured hull per object = TSDF of the object's masked fused depth + silhouette carving, no generation.
Rules = GATE.md (compo2_20261129) "M1": voxel 4 mm, gravity box (min-area-rect yaw, 2-98 % of fused points + 3 cm), trunc 2 cm,
carve when >= 2 desk kf see the voxel outside the 2 px-dilated mask and not occluded (fused depth > 2 cm nearer, or no depth on
another object's mask); field: carved -> +1, observed -> mean TSDF, else -> -1 (unseen fill); cut at the supporting plane when
the 2nd-percentile height is within 5 cm of it; blur sigma 1 voxel, marching cubes 0, largest component, Taubin 10, <= 30k faces.
out: runs/compo2_20261129/obj/<name>/m1.ply (world), m1.json, obj/m1.json"""
import sys, time

import cv2
import numpy as np
import open3d as o3d
import trimesh
from scipy.ndimage import gaussian_filter
from skimage.measure import marching_cubes

from c2common import NAMES, OUT2, SEG, VOX, desk_kf, fused, gravity_frame, height, now, odir, pts, save_mesh, wjson

TRUNC, MARGIN = 0.02, 0.03
VER = sys.argv[1] if len(sys.argv) > 1 else "v1"       # v1 = GATE rule; v2 = GATE v3 amendment (majority carving, sigma 0.5)
SIGMA = 1.0 if VER == "v1" else 0.5
TAG = "m1" if VER == "v1" else "m1v2"


def build(nm, oi, kfs, TT, K, W, H, LAB, ZZ):
    P = pts(nm)["fit"]
    Rf = gravity_frame(P); q = P @ Rf.T
    lo = np.percentile(q, 2, 0) - MARGIN; hi = np.percentile(q, 98, 0) + MARGIN
    n = np.ceil((hi - lo) / VOX).astype(int); g = [lo[i] + (np.arange(n[i]) + 0.5) * VOX for i in range(3)]
    G = np.stack(np.meshgrid(*g, indexing="ij"), -1).reshape(-1, 3); X = G @ Rf          # world voxel centres
    acc = np.zeros(len(X)); w = np.zeros(len(X)); carve = np.zeros(len(X), np.int16); keepv = np.zeros(len(X), np.int16)
    ker = np.ones((5, 5), np.uint8)
    for k in kfs:
        T = TT[k]; Ti = np.linalg.inv(T); Pc = X @ Ti[:3, :3].T + Ti[:3, 3]; z = Pc[:, 2]
        u = Pc[:, 0] / np.maximum(z, 1e-6) * K[0, 0] + K[0, 2]; v = Pc[:, 1] / np.maximum(z, 1e-6) * K[1, 1] + K[1, 2]
        ok = (z > 0.1) & (u >= 0) & (u < W) & (v >= 0) & (v < H); idx = np.nonzero(ok)[0]
        ui, vi = u[idx].astype(int), v[idx].astype(int)
        L = LAB[k]; m = L == oi + 1; md = cv2.dilate(m.astype(np.uint8), ker).astype(bool); Z = ZZ[k]
        zp, zv, inm, inmd, lp = Z[vi, ui], z[idx], m[vi, ui], md[vi, ui], L[vi, ui]
        # TSDF from depth inside the mask
        t = inm & (zp > 0); sdf = zp - zv; t &= sdf > -TRUNC
        acc[idx[t]] += np.clip(sdf[t], -TRUNC, TRUNC) / TRUNC; w[idx[t]] += 1
        # silhouette carving
        occl = ((zp > 0) & (zp < zv - 0.02)) | ((zp == 0) & (lp > 0) & (lp != oi + 1))
        c = ~inmd & ~occl; carve[idx[c]] += 1; keepv[idx[inmd]] += 1
    cv = (carve >= 2) if VER == "v1" else ((carve >= 2) & (carve > keepv))
    carve = np.where(cv, 2, 0)
    f = np.where(carve >= 2, 1.0, np.where(w > 0, acc / np.maximum(w, 1), -1.0))
    cut = {}
    for pl in ("floor", "desk_top"):
        h2 = float(np.percentile(height(P, pl), 2))
        if abs(h2) <= 0.05:
            f[height(X, pl) < 0] = 1.0; cut[pl] = round(h2, 4)
    inside = f < 0
    info = dict(grid=n.tolist(), voxels=int(len(X)), inside_voxels=int(inside.sum()),
                unseen_fill_share_of_inside=round(float(((w == 0) & (carve < 2) & inside).sum() / max(inside.sum(), 1)), 3),
                observed_share=round(float((w > 0).mean()), 3), carved_share=round(float((carve >= 2).mean()), 3), plane_cut=cut)
    F3 = np.pad(f.reshape(n), 1, constant_values=1.0); F3 = gaussian_filter(F3, SIGMA)
    if F3.min() >= 0:
        return None, None, dict(info, error="empty hull")
    v_, fc, _, _ = marching_cubes(F3, 0.0, spacing=(VOX,) * 3)
    V = (v_ - VOX + lo) @ Rf      # pad offset; grid index i <-> lo + (i + 0.5) VOX, marching cubes at node i -> lo + (i - 1 + 0.5) VOX
    V = V + 0.5 * VOX * Rf.sum(0)
    tm = trimesh.Trimesh(V, fc[:, ::-1], process=True); parts = tm.split(only_watertight=False)
    tm = max(parts, key=lambda x: x.area) if len(parts) > 1 else tm
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(tm.vertices), o3d.utility.Vector3iVector(tm.faces))
    m = m.filter_smooth_taubin(10)
    if len(m.triangles) > 30000:
        m = m.simplify_quadric_decimation(30000)
    m.remove_degenerate_triangles(); m.remove_unreferenced_vertices()
    Vo, Fo = np.asarray(m.vertices), np.asarray(m.triangles)
    tmo = trimesh.Trimesh(Vo, Fo, process=False)
    q2 = Vo @ Rf.T
    info.update(faces=int(len(Fo)), components_before=int(len(parts)), watertight=bool(tmo.is_watertight),
                extent_frame_m=np.round(np.percentile(q2, 98, 0) - np.percentile(q2, 2, 0), 3).tolist(),
                fused_extent_frame_m=np.round(np.percentile(q, 98, 0) - np.percentile(q, 2, 0), 3).tolist())
    return Vo, Fo, dict(info, Rf=Rf.tolist(), box_lo=lo.tolist(), box_hi=hi.tolist())


def main():
    kfs, TT, K, W, H, sel = desk_kf()
    LAB = {k: cv2.imread(str(SEG / "labels" / f"{k:05d}.png"), 0) for k in kfs}; ZZ = {k: fused(k) for k in kfs}
    assert LAB[kfs[0]].shape == (H, W) and ZZ[kfs[0]].shape == (H, W), (LAB[kfs[0]].shape, ZZ[kfs[0]].shape, W, H)
    res = {}
    for oi, nm in enumerate(NAMES):
        t0 = time.time()
        if len(pts(nm)["fit"]) < 200:
            res[nm] = dict(skipped="< 200 fused points (no measured depth)"); print(nm, "skip"); continue
        V, F, info = build(nm, oi, kfs, TT, K, W, H, LAB, ZZ)
        info["runtime_s"] = round(time.time() - t0, 1); res[nm] = info
        if V is not None:
            save_mesh(odir(nm) / f"{TAG}.ply", V, F)
            import open3d as o3d
            sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
            Pf = pts(nm)["fit"]; dd = sc.compute_distance(o3d.core.Tensor(Pf.astype(np.float32))).numpy()
            info["construction_check_fused_to_mesh_median_cm"] = round(float(np.median(dd)) * 100, 3)   # own input points, NOT held out
        wjson(odir(nm) / f"{TAG}.json", dict(made=now(), object=nm, **info))
        print(nm, {k: v for k, v in info.items() if k not in ("Rf", "box_lo", "box_hi")}, flush=True)
    wjson(OUT2 / f"obj/{TAG}.json", dict(made=now(), version=VER, sigma=SIGMA, rules=__doc__, inputs=dict(masks=str(SEG), points="compo_20261129/obj/<name>/points.npz"), objects=res))


if __name__ == "__main__":
    main()
