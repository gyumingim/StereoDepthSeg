#!/usr/bin/env python3
"""surface_20261205 task C mesh: MonoSDF checkpoint -> SDF on a regular grid over the ROOM box (world AABB of the MVSA init points, 0.5..99.5 %,
+ 10 cm margin; not the whole 15 m normalisation cube) at --vox m (default 7.5 mm ~ finest hash level), evaluated in normalised coords
(x_n = (x_w - centre) / r), skimage marching cubes (level 0) per 256^3 block with 1-voxel overlap -> world mesh; merged/welded; then
VIEW CULL (same idea as MonoSDF/NICE-SLAM eval culling): keep faces whose centroid projects inside >= 1 keyframe (vm mask) at 0.05 < z < 5 m
(= TSDF zmax) -- no occlusion test; then s_decimate rules (<= 1.5 M triangles). Run with cwd = monosdf/code.
python s_monosdf_mesh.py CONF CKPT DATA_SCAN_DIR PGSR_POINTS3D OUT.ply [--vox 0.0075] [--no-cull 1]
--no-cull 1: skip the view cull (unseen faces are only counted, tri_unseen); everything else identical (box, vox, <= 1.5 M decimation)."""
import argparse, json, sys, time
from pathlib import Path
import numpy as np, torch
sys.path.insert(0, str(Path.cwd()))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams


def main():
    ap = argparse.ArgumentParser(); [ap.add_argument(k) for k in ("conf", "ckpt", "data", "pts", "out")]; ap.add_argument("--vox", type=float, default=0.0075)
    ap.add_argument("--no-cull", type=int, default=0, help="1: keep faces no keyframe saw (skip the view cull)")
    a = ap.parse_args(); t0 = time.time()
    from pyhocon import ConfigFactory
    import utils.general as utils
    from skimage import measure
    import open3d as o3d
    conf = ConfigFactory.parse_file(a.conf); model = utils.get_class(conf.get_string("train.model_class"))(conf=conf.get_config("model")).cuda().eval()
    sd = torch.load(a.ckpt, map_location="cuda", weights_only=False)["model_state_dict"]; model.load_state_dict({k[7:] if k.startswith("module.") else k: v for k, v in sd.items()})
    meta = json.loads((Path(a.data) / "meta.json").read_text()); c = np.array(meta["centre"]); r = float(meta["r"])
    P = np.loadtxt(a.pts, usecols=(1, 2, 3)); lo = np.percentile(P, 0.5, 0) - 0.1; hi = np.percentile(P, 99.5, 0) + 0.1
    n = np.ceil((hi - lo) / a.vox).astype(int) + 1; print("grid", n, "voxels", int(np.prod(n)), flush=True)
    B = 256; Vs, Fs, off = [], [], 0
    with torch.no_grad():
        for i0 in range(0, n[0] - 1, B - 1):
            for j0 in range(0, n[1] - 1, B - 1):
                for k0 in range(0, n[2] - 1, B - 1):
                    ii = np.arange(i0, min(i0 + B, n[0])); jj = np.arange(j0, min(j0 + B, n[1])); kk = np.arange(k0, min(k0 + B, n[2]))
                    if len(ii) < 2 or len(jj) < 2 or len(kk) < 2:
                        continue
                    X = np.stack(np.meshgrid(lo[0] + ii * a.vox, lo[1] + jj * a.vox, lo[2] + kk * a.vox, indexing="ij"), -1).reshape(-1, 3)
                    Xn = torch.from_numpy((X - c) / r).float().cuda(); s = []
                    for q in torch.split(Xn, 400000):
                        s.append(model.implicit_network(q)[:, 0])
                    s = torch.cat(s).cpu().numpy().reshape(len(ii), len(jj), len(kk))
                    if s.min() > 0 or s.max() < 0:
                        continue
                    v, f, _, _ = measure.marching_cubes(s, level=0.0, spacing=(a.vox,) * 3)
                    Vs.append(v + lo + np.array([i0, j0, k0]) * a.vox); Fs.append(f + off); off += len(v)
            print("block row", i0, n[0], f"{time.time() - t0:.0f}s", flush=True)
    V = np.concatenate(Vs); F = np.concatenate(Fs)
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F.astype(np.int32)))
    m.merge_close_vertices(a.vox * 1e-3); m.remove_degenerate_triangles(); m.remove_duplicated_triangles(); m.remove_unreferenced_vertices()
    o3d.io.write_triangle_mesh(str(Path(a.out).with_name(Path(a.out).stem + "_raw.ply")), m)
    V = np.asarray(m.vertices); F = np.asarray(m.triangles); C = V[F].mean(1); seen = np.zeros(len(F), bool)
    kf, T, K, W, H, vm = cams()
    for ci in range(len(kf)):
        Pc = (C - T[ci][:3, 3]) @ T[ci][:3, :3]; z = Pc[:, 2]; ok = (z > 0.05) & (z < 5.0); zz = np.where(ok, z, 1)
        u = np.round(Pc[:, 0] / zz * K[0, 0] + K[0, 2]).astype(int); v = np.round(Pc[:, 1] / zz * K[1, 1] + K[1, 2]).astype(int)
        ok &= (u >= 0) & (u < W) & (v >= 0) & (v < H); idx = np.where(ok)[0]; seen[idx[vm[v[idx], u[idx]]]] = True
    n0 = len(F)
    if not a.no_cull:
        m.remove_triangles_by_mask(~seen); m.remove_unreferenced_vertices()
    n1 = len(m.triangles)
    if n1 > 1_500_000:
        m = m.simplify_quadric_decimation(1_500_000); m.remove_unreferenced_vertices()
    o3d.io.write_triangle_mesh(a.out, m, write_ascii=False, compressed=False, write_vertex_normals=False, write_vertex_colors=False, write_triangle_uvs=False)
    info = dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, ckpt=a.ckpt, vox=a.vox, grid=n.tolist(), tri_mc=n0, no_cull=a.no_cull, tri_unseen=int((~seen).sum()), tri_after_cull=n1, tri=len(m.triangles),
                runtime_s=round(time.time() - t0, 1))
    Path(a.out).with_suffix(".json").write_text(json.dumps(info, indent=1)); print(json.dumps(info), flush=True)


if __name__ == "__main__":
    main()
