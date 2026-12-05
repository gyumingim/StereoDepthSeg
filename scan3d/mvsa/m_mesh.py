#!/usr/bin/env python3
"""mvsa_20261205 mesh from MVSAnywhere depth of every dump_ba keyframe (CPU).
  chk  DEPTH_ALL OUT_DIR : per keyframe agreement count NA = number of the 4 neighbour keyframes (kf order +-1, +-2) whose OWN MVSA depth
       agrees within 3 % at the reprojected px (BA2 poses, nearest px, z > 0.1; same rule as m_metrics (b)/(c), every px).
       OUT/<kf>.npz: Z float32 (NaN invalid), F uint8 (1 = valid & NA >= 2 = 'checked'), V uint8 (1 = valid, unchecked), NA uint8.
  tsdf FUSED_DIR KEY OUT.ply : verbatim r_c05pl_mesh.tsdf (scanA tsdf_map: voxel 5 mm, trunc 4 cm, zmax 5 m, sigma = trunc/2 x max(1, Z/3),
       min_obs 2, weld, <= 1.5 M tri, colour = keyframe) except the valid mask = (KEY > 0) (KEY = F checked or V raw).
  holes OUT.json MESH.ply [...] : per plane of c05pl/planes_full.json (with extent): (1) area (m^2) of 10 cm plane cells inside the extent that
       contain >= 1 mesh vertex with |d| < 5 cm; (2) share of the plane's SUPPORT cells (>= 3 lifted FFS/BA inlier points, exactly the
       r_c05pl_mesh 'planes' cells) that contain such a vertex; plus the total length (m) of open boundary edges of the whole mesh.
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent; S = HERE.parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(S / "realism")); sys.path.insert(0, str(S)); sys.path.insert(0, str(S / "gsplat"))
from m_common import *  # noqa

TOLC = 0.03


def chk(dall, outd):
    outd = Path(outd); outd.mkdir(parents=True, exist_ok=True); kf, T, K, W, H, vm = cams(); t0 = time.time()
    Z = {}
    def get(ci):
        i = int(kf[ci])
        if i not in Z:
            Z[i] = np.load(Path(dall) / f"{i:05d}.npz")["Z"].astype(np.float64)
            if len(Z) > 8:
                Z.pop(next(iter(Z)))
        return Z[i]
    ys0, xs0 = np.mgrid[0:H, 0:W]; nchk = []
    for ci, i in enumerate(kf):
        D = get(ci).copy(); V = np.isfinite(D) & (D > 0.05); ys, xs = ys0[V], xs0[V]
        P = backproject(ys, xs, D[ys, xs], T[ci], K); na = np.zeros(len(ys), np.uint8)
        for d in (-2, -1, 1, 2):
            cj = ci + d
            if not (0 <= cj < len(kf)):
                continue
            Dj = get(cj); Pb = (P - T[cj][:3, 3]) @ T[cj][:3, :3]; z = Pb[:, 2]; zs = np.where(z > 0.1, z, 1)
            u = np.round(Pb[:, 0] / zs * K[0, 0] + K[0, 2]).astype(int); v = np.round(Pb[:, 1] / zs * K[1, 1] + K[1, 2]).astype(int)
            ok = (z > 0.1) & (u >= 0) & (u < W) & (v >= 0) & (v < H); dj = np.full(len(z), np.nan); dj[ok] = Dj[v[ok], u[ok]]
            na += (np.abs(z - dj) / dj < TOLC).astype(np.uint8)
        NA = np.zeros((H, W), np.uint8); NA[ys, xs] = na; F = (V & (NA >= 2)).astype(np.uint8)
        np.savez_compressed(outd / f"{i:05d}.npz", Z=np.where(V, D, np.nan).astype(np.float32), F=F, V=V.astype(np.uint8), NA=NA)
        nchk.append(float(F.sum() / max(V.sum(), 1)))
        if ci % 50 == 0:
            print(f"chk {ci}/{len(kf)} checked share {nchk[-1]:.3f} {time.time() - t0:.0f}s", flush=True)
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, src=str(dall), n=len(kf), checked_share_of_valid_median=float(np.median(nchk)),
               checked_share_of_valid_mean=float(np.mean(nchk))), outd / "meta.json")


def tsdf(fdir, key, outp):
    import open3d as o3d, tsdf_map
    from r_c05pl_mesh import TRUNC, ZMAX, MAXTRI
    t0 = time.time(); c = np.load(DUMP / "cams.npz"); kf = c["kf"].astype(int); T = c["T"].astype(np.float64); Kr = c["Kr"]
    sig = TRUNC / 2.0
    vol = tsdf_map.TSDFMap(voxel_m=0.005, z_max=ZMAX, sigma_max=max(0.08, 2 * sig), sigma_ok=0.02, min_obs=2, trunc_max=TRUNC, max_blocks=400000)
    for ci, i in enumerate(kf):
        f = np.load(Path(fdir) / f"{i:05d}.npz"); Z = f["Z"].astype(np.float32); V = (f[key] > 0) & np.isfinite(Z) & (Z > 0.05)
        bgr = cv2.imread(str(DUMP / "img" / f"{i:05d}.png"))
        vol.integrate(np.where(V, Z, np.nan).astype(np.float32), V, np.ascontiguousarray(bgr), float(Kr[0, 0]), float(Kr[0, 2]), float(Kr[1, 2]), 0.08, T[ci],
                      sigma=np.where(V, sig * np.maximum(1.0, Z / 3.0), np.inf).astype(np.float32))
        if ci % 50 == 0:
            print(f"tsdf {ci}/{len(kf)} {time.time() - t0:.0f}s", flush=True)
    vol.update_mesh(force=True); Vm, Cm, Fm = vol.mesh_arrays()
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.asarray(Vm, np.float64)), o3d.utility.Vector3iVector(np.asarray(Fm, np.int32)))
    cm = np.asarray(Cm, np.float64); m.vertex_colors = o3d.utility.Vector3dVector(cm / 255.0 if cm.max() > 1.5 else cm)
    m.merge_close_vertices(1e-5); m.remove_degenerate_triangles(); m.remove_duplicated_triangles(); n0 = len(m.triangles)
    if n0 > MAXTRI:
        m = m.simplify_quadric_decimation(MAXTRI)
    m.remove_unreferenced_vertices()
    o3d.io.write_triangle_mesh(str(outp), m, write_ascii=False, compressed=False, write_vertex_normals=False, write_vertex_colors=True, write_triangle_uvs=False)
    info = dict(made=time.strftime("%F %T"), script=__file__, fused=str(fdir), key=key, n_views=len(kf), tri_before=n0, tri=len(m.triangles), verts=len(m.vertices),
                voxel=0.005, trunc=TRUNC, zmax=ZMAX, zsig=True, weld=True, min_obs=2, runtime_s=round(time.time() - t0, 1))
    Path(str(outp)).with_suffix(".json").write_text(json.dumps(info, indent=1)); print(json.dumps(info), flush=True)


def holes(outj, meshes):
    import open3d as o3d, r_c05pl_planes as P
    PLN = json.loads((PL / "planes_full.json").read_text()); D, _ = P.lift(); Pp = D["P"].astype(np.float64); cl = D["cls"]
    grp = {"floor": cl == 1, "ceiling": cl == 3, "wall": (cl == 2) | (cl == 4)}; cell = 0.10; sup = {}
    for p in PLN["planes"]:
        if p["ext"] is None:
            continue
        n = np.array(p["n"]); o = p["o"]; Q = Pp[grp[p["kind"]]]; Q = Q[np.abs(Q @ n + o) < P.TOL]
        t1 = np.array(p["ext"]["t1"]); t2 = np.array(p["ext"]["t2"])
        k, cnt = np.unique(np.stack([np.floor(Q @ t1 / cell), np.floor(Q @ t2 / cell)], 1).astype(np.int64), axis=0, return_counts=True)
        sup[p["id"]] = {tuple(x) for x in k[cnt >= 3]}
    res = {}
    for mp in meshes:
        m = o3d.io.read_triangle_mesh(str(mp)); Vm = np.asarray(m.vertices); Fm = np.asarray(m.triangles); r = {}
        E = np.sort(np.concatenate([Fm[:, [0, 1]], Fm[:, [1, 2]], Fm[:, [2, 0]]]), 1); Eu, ec = np.unique(E, axis=0, return_counts=True); B = Eu[ec == 1]
        blen = float(np.linalg.norm(Vm[B[:, 0]] - Vm[B[:, 1]], axis=1).sum())
        for p in PLN["planes"]:
            if p["ext"] is None:
                continue
            n = np.array(p["n"]); e = p["ext"]; d = Vm @ n + p["o"]; t1 = np.array(e["t1"]); t2 = np.array(e["t2"]); u = Vm @ t1; v = Vm @ t2
            sel = (np.abs(d) < 0.05) & (u >= e["u"][0]) & (u <= e["u"][1]) & (v >= e["v"][0]) & (v <= e["v"][1])
            cells = {tuple(x) for x in np.unique(np.stack([np.floor(u[sel] / cell), np.floor(v[sel] / cell)], 1).astype(np.int64), axis=0)} if sel.any() else set()
            s = sup[p["id"]]
            r[f"{p['id']}_{p['kind']}"] = dict(area_m2=round(len(cells) * cell * cell, 2), support_cells=len(s),
                                               support_covered=round(len(s & cells) / max(len(s), 1), 4))
        res[str(mp)] = dict(planes=r, boundary_edge_m=round(blen, 1), tri=int(len(Fm)))
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, res=res), outj); print("HOLES", json.dumps(res), flush=True)


def flatarea(outj, meshes, n_pts=3_000_000):
    """flatness on AREA-UNIFORM surface samples (rng 0, n_pts per mesh) instead of vertices: quadric decimation leaves few vertices on flat
    areas and decimated MVSA (33.7 M -> 1.5 M tri) harder than c05pl (17.5 M -> 1.5 M), so vertex statistics are confounded. Same selection
    as r_c05pl_mesh.flat (inside the plane extent, |d| < 10 cm); also the sampled area (m^2) inside 1 cm / 3 cm of each plane."""
    import open3d as o3d
    PLN = json.loads((PL / "planes_full.json").read_text()); res = {}; rng = np.random.default_rng(0)
    for mp in meshes:
        m = o3d.io.read_triangle_mesh(str(mp)); V = np.asarray(m.vertices); F = np.asarray(m.triangles)
        A = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1); tot = float(A.sum())
        f = rng.choice(len(F), n_pts, p=A / tot); r1 = np.sqrt(rng.random(n_pts)); r2 = rng.random(n_pts)
        Q = V[F[f, 0]] * (1 - r1)[:, None] + V[F[f, 1]] * (r1 * (1 - r2))[:, None] + V[F[f, 2]] * (r1 * r2)[:, None]; w = tot / n_pts; r = {}
        for p in PLN["planes"]:
            if p["ext"] is None:
                continue
            n = np.array(p["n"]); e = p["ext"]; d = Q @ n + p["o"]; u = Q @ np.array(e["t1"]); v = Q @ np.array(e["t2"])
            ins = (u >= e["u"][0]) & (u <= e["u"][1]) & (v >= e["v"][0]) & (v <= e["v"][1]); sel = ins & (np.abs(d) < 0.10); dd = np.abs(d[sel]) * 100
            r[f"{p["id"]}_{p["kind"]}"] = dict(area_10cm_m2=round(float(sel.sum() * w), 2), area_3cm_m2=round(float((ins & (np.abs(d) < 0.03)).sum() * w), 2),
                                               area_1cm_m2=round(float((ins & (np.abs(d) < 0.01)).sum() * w), 2),
                                               rms_cm=round(float(np.sqrt(np.mean(dd ** 2))), 3) if len(dd) else None,
                                               median_cm=round(float(np.median(dd)), 3) if len(dd) else None,
                                               within_1cm=round(float((dd < 1).mean()), 4) if len(dd) else None)
        res[str(mp)] = dict(planes=r, total_area_m2=round(tot, 1))
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=flatarea.__doc__, res=res), outj); print("FLATAREA", json.dumps(res), flush=True)


def hybrid(chkd, outd):
    """FFS first, MVSA fill: F = 1 FFS (ffsonly_ba3 F == 1, Z > 0.05), F = 2 MVSA 'checked' depth (chk F == 1) where FFS is empty, else 0.
    (Analogue of c05b3r = FFS + MoGe fill, with the MoGe fill replaced by checked MVSA; no extra free-space test.)"""
    outd = Path(outd); outd.mkdir(parents=True, exist_ok=True); kf, T, K, W, H, vm = cams(); sh = []
    for i in kf:
        Zf, mt = ffs(int(i)); c = np.load(Path(chkd) / f"{int(i):05d}.npz"); fill = (c["F"] > 0) & ~mt
        Z = np.where(mt, Zf, np.where(fill, c["Z"], np.nan)).astype(np.float32); F = np.where(mt, 1, np.where(fill, 2, 0)).astype(np.uint8)
        np.savez_compressed(outd / f"{int(i):05d}.npz", Z=Z, F=F); sh.append([mt.mean(), fill.mean()])
    sh = np.array(sh); jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=hybrid.__doc__, ffs_share_mean=float(sh[:, 0].mean()),
                                  mvsa_fill_share_mean=float(sh[:, 1].mean())), outd / "meta.json"); print("hybrid", sh.mean(0), flush=True)


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "chk":
        chk(a[1], a[2])
    elif a[0] == "tsdf":
        tsdf(a[1], a[2], a[3])
    elif a[0] == "holes":
        holes(a[1], a[2:])
    elif a[0] == "flatarea":
        flatarea(a[1], a[2:])
    elif a[0] == "hybrid":
        hybrid(a[1], a[2])
