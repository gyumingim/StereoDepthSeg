#!/usr/bin/env python3
"""surface_20261205: OpenMVS RefineMesh helper around the MonoSDF v2 observed-space mesh (bake/cull.ply).

export OUT_DIR [--step N] : COLMAP text model for OpenMVS InterfaceCOLMAP. OUT_DIR/scene/sparse/{cameras,images,points3D}.txt and
      OUT_DIR/scene/images/<kf>.png (symlinks to dump_ba/img). One PINHOLE camera from cams.npz Kr (960x540, images already undistorted),
      images.txt = world->cam (R^T, -R^T t) of T = cam->world OpenCV as qvec (w,x,y,z) + tvec. Keyframe 0 dropped (mis-posed); every
      N-th keyframe kept (default 1). points3D.txt empty. Orientation check: for 3 frames, re-read the written qvec/tvec, project the
      mesh vertices and compare their depth with an Embree z-buffer of the mesh cast from T (fraction of projected visible vertices
      whose depth matches within 2 cm) -> OUT_DIR/export.json.
prep  OUT_DIR REFINED.ply REF_DIR : write OUT_DIR/bake/cull.ply (= refined mesh) and cull_best.npy (best keyframe per face, copied from
      the nearest input face centroid of REF_DIR/cull.ply + cull_best.npy) so s_monosdf_bake.py bake --no-snap can run on it; and
      OUT_DIR/refine_stats.json: faces, open edges, unsigned distance of refined vertices to the input mesh (mm, p50/p90/p99/max)."""
import json, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "mvsa"))


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def edges_open(F):
    E = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    _, c = np.unique(E, axis=0, return_counts=True)
    return int((c == 1).sum())


def rot2q(R):
    from scipy.spatial.transform import Rotation
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return np.array([w, x, y, z]) * (1 if w >= 0 else -1)


def q2rot(q):
    from scipy.spatial.transform import Rotation
    return Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()


def export(out, step=1, mesh=None):
    import open3d as o3d
    from m_common import cams, DUMP, OUT as _o
    out = Path(out); sp = out / "scene/sparse"; im = out / "scene/images"; sp.mkdir(parents=True, exist_ok=True); im.mkdir(parents=True, exist_ok=True)
    kf, T, K, W, H, vm = cams(); sel = list(range(1, len(kf), step))
    (sp / "cameras.txt").write_text(f"# PINHOLE from cams.npz Kr\n1 PINHOLE {W} {H} {K[0,0]:.9f} {K[1,1]:.9f} {K[0,2]:.9f} {K[1,2]:.9f}\n")
    lines = ["# IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME (world->cam), empty 2D line"]
    for n, ci in enumerate(sel, 1):
        R, t = T[ci][:3, :3], T[ci][:3, 3]; Rw = R.T; tw = -R.T @ t; q = rot2q(Rw); name = f"{kf[ci]:05d}.png"
        lines += [f"{n} {q[0]:.12f} {q[1]:.12f} {q[2]:.12f} {q[3]:.12f} {tw[0]:.9f} {tw[1]:.9f} {tw[2]:.9f} 1 {name}", ""]
        dst = im / name
        if not dst.exists():
            dst.symlink_to((DUMP / "img" / name).resolve())
    (sp / "images.txt").write_text("\n".join(lines) + "\n"); (sp / "points3D.txt").write_text("# empty\n")
    # orientation check
    m = o3d.io.read_triangle_mesh(mesh); V = np.asarray(m.vertices); sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    rows = [l.split() for l in (sp / "images.txt").read_text().splitlines() if l and not l.startswith("#")]; chk = []
    for n in [len(sel) // 5, len(sel) // 2, 4 * len(sel) // 5]:
        r = rows[n]; q = np.array(r[1:5], float); tw = np.array(r[5:8], float); Rw = q2rot(q); ci = sel[n]
        Pc = V @ Rw.T + tw; z = Pc[:, 2]; ok = z > 0.05; zz = np.where(ok, z, 1)
        u = Pc[:, 0] / zz * K[0, 0] + K[0, 2]; v = Pc[:, 1] / zz * K[1, 1] + K[1, 2]; ok &= (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1); idx = np.where(ok)[0]
        Rc, tc = T[ci][:3, :3], T[ci][:3, 3]; ui, vi = u[idx].astype(int), v[idx].astype(int)
        d = np.stack([(ui + 0.5 - K[0, 2]) / K[0, 0], (vi + 0.5 - K[1, 2]) / K[1, 1], np.ones(len(ui))], 1) @ Rc.T
        th = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(tc, d.shape), d], 1).astype(np.float32)))["t_hit"].numpy()
        match = float((np.abs(th - z[idx]) < 0.02).mean())
        # control: the wrong convention (cam->world used as world->cam) must give a much lower match
        Pw = V @ Rc.T + tc; zw = Pw[:, 2]; okw = zw > 0.05; zzw = np.where(okw, zw, 1)
        uw = Pw[:, 0] / zzw * K[0, 0] + K[0, 2]; vw = Pw[:, 1] / zzw * K[1, 1] + K[1, 2]; okw &= (uw >= 0) & (uw < W - 1) & (vw >= 0) & (vw < H - 1); iw = np.where(okw)[0]
        mw = 0.0
        if len(iw):
            dw = np.stack([(uw[iw].astype(int) + 0.5 - K[0, 2]) / K[0, 0], (vw[iw].astype(int) + 0.5 - K[1, 2]) / K[1, 1], np.ones(len(iw))], 1) @ Rc.T
            thw = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(tc, dw.shape), dw], 1).astype(np.float32)))["t_hit"].numpy(); mw = float((np.abs(thw - zw[iw]) < 0.02).mean())
        chk.append(dict(kf=int(kf[ci]), n_proj=int(len(idx)), depth_match_2cm=round(match, 3), wrong_convention_match=round(mw, 3), name=r[9]))
        log("check", chk[-1])
    info = dict(made=time.strftime("%F %T"), script=__file__, cams=str(DUMP / "cams.npz"), step=step, n_images=len(sel), kf0_dropped=True, mesh=mesh, check=chk)
    (out / "export.json").write_text(json.dumps(info, indent=1)); log("export", json.dumps(info))


def prep(out, refined, ref):
    import open3d as o3d
    from scipy.spatial import cKDTree
    out = Path(out); ref = Path(ref); bk = out / "bake"; bk.mkdir(parents=True, exist_ok=True)
    m = o3d.io.read_triangle_mesh(refined); m.remove_degenerate_triangles(); m.remove_unreferenced_vertices()
    V = np.asarray(m.vertices); F = np.asarray(m.triangles).astype(np.int64)
    m0 = o3d.io.read_triangle_mesh(str(ref / "cull.ply")); V0 = np.asarray(m0.vertices); F0 = np.asarray(m0.triangles); b0 = np.load(ref / "cull_best.npy")
    _, nn = cKDTree(V0[F0].mean(1)).query(V[F].mean(1)); best = b0[nn].astype(np.int32)
    o3d.io.write_triangle_mesh(str(bk / "cull.ply"), m, write_vertex_normals=False, write_vertex_colors=False); np.save(bk / "cull_best.npy", best)
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m0))
    d = sc.compute_distance(o3d.core.Tensor(V.astype(np.float32))).numpy() * 1000
    info = dict(made=time.strftime("%F %T"), script=__file__, refined=refined, ref=str(ref / "cull.ply"), faces_in=int(len(F0)), faces=int(len(F)), verts=int(len(V)),
                open_edges_in=edges_open(F0), open_edges=edges_open(F),
                disp_mm=dict(zip(["p50", "p90", "p99", "max", "mean"], [round(float(x), 2) for x in [*np.percentile(d, [50, 90, 99]), d.max(), d.mean()]])),
                disp_rule="unsigned distance from each refined vertex to the input mesh surface (Embree closest point)", best_view="nearest input face centroid")
    (out / "refine_stats.json").write_text(json.dumps(info, indent=1)); log("prep", json.dumps(info))


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "export":
        step = int(a[a.index("--step") + 1]) if "--step" in a else 1
        mesh = a[a.index("--mesh") + 1] if "--mesh" in a else str(Path(a[1]).parent / "bake/cull.ply")
        export(a[1], step, mesh)
    elif a[0] == "prep":
        prep(a[1], a[2], a[3])
