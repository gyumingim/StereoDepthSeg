#!/usr/bin/env python3
"""c05pl mesh view (2026-12-03, user: "바로 메시로 보여줘"). CPU only.
  tsdf  FUSED_DIR OUT.ply : fused depth (Z where F > 0, i.e. FFS + fill) of every dump_ba keyframe -> scanA tsdf_map.TSDFMap with EXACTLY the
        ffsonly2 mesh-chain settings of gsm_mesh2d.py (run_ffs_relax.sh: GSMAP_WELD=1 GSMAP_TRUNC=0.04 GSMAP_ZMAX=5.0 GSMAP_ZSIG=1, min_obs 2,
        voxel 5 mm, sigma = trunc/2 x max(1, Z/3), weld, quadric decimation to <= 1.5 M tri), colour = dump_ba/img keyframe. Only the depth
        source differs from gsm_mesh2d (fused depth instead of a 2DGS render).
  planes OUT.glb          : untextured mesh made ONLY of the fitted planes (c05pl/planes_full.json): each plane = 10 cm cells of its plane
        coordinates that contain >= 3 inlier points (lifted FFS/BA points within 3 cm), coloured by kind.
  flat  MESH.ply [...]    : flatness per plane (planes_full): mesh vertices inside the plane extent with |d| < 10 cm -> RMS / p90 |d| (cm).
        Same selection rule for every mesh. -> printed JSON.
  glb   IN.ply OUT.glb    : vertex-coloured ply -> glb (no texture).
"""
import json, os, sys, time
from pathlib import Path
import cv2
import numpy as np
HERE = Path(__file__).resolve().parent; S = HERE.parent
sys.path.insert(0, str(S)); sys.path.insert(0, str(S / "gsplat")); sys.path.insert(0, str(HERE))
V2 = S / "runs/gsmap_20261125_121801_v2"; DUMP = V2 / "ba_partners2/run/dump_ba"; PL = S / "runs/realism_20261129/c05pl"
TRUNC, ZMAX, MAXTRI = 0.04, 5.0, 1_500_000
KCOL = {"floor": (200, 140, 60), "wall": (90, 160, 220), "ceiling": (230, 230, 230)}


def tsdf(fdir, outp):
    import open3d as o3d, tsdf_map
    t0 = time.time(); c = np.load(DUMP / "cams.npz"); kf = c["kf"].astype(int); T = c["T"].astype(np.float64); Kr = c["Kr"]
    sig = TRUNC / 2.0
    vol = tsdf_map.TSDFMap(voxel_m=0.005, z_max=ZMAX, sigma_max=max(0.08, 2 * sig), sigma_ok=0.02, min_obs=2, trunc_max=TRUNC, max_blocks=400000)
    for ci, i in enumerate(kf):
        f = np.load(Path(fdir) / f"{i:05d}.npz"); Z = f["Z"].astype(np.float32); V = (f["F"] > 0) & np.isfinite(Z) & (Z > 0.05)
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
    info = dict(made=time.strftime("%F %T"), script=__file__, fused=str(fdir), n_views=len(kf), tri_before=n0, tri=len(m.triangles), verts=len(m.vertices),
                voxel=0.005, trunc=TRUNC, zmax=ZMAX, zsig=True, weld=True, min_obs=2, runtime_s=round(time.time() - t0, 1))
    Path(str(outp)).with_suffix(".json").write_text(json.dumps(info, indent=1)); print(json.dumps(info), flush=True)


def write_glb_vc(path, V, F, C):
    """minimal glTF 2.0 binary: positions + COLOR_0 (uint8 normalized) + indices, unlit."""
    V = V.astype(np.float32); C = np.concatenate([C.astype(np.uint8), np.full((len(C), 1), 255, np.uint8)], 1); I = F.astype(np.uint32).ravel()
    bufs = [V.tobytes(), C.tobytes(), I.tobytes()]; offs, blob = [], b""
    for b in bufs:
        offs.append(len(blob)); blob += b + b"\0" * ((-len(b)) % 4)
    j = {"asset": {"version": "2.0", "generator": "r_c05pl_mesh.py"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
         "extensionsUsed": ["KHR_materials_unlit"], "materials": [{"pbrMetallicRoughness": {"baseColorFactor": [1, 1, 1, 1]}, "extensions": {"KHR_materials_unlit": {}}, "doubleSided": True}],
         "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "COLOR_0": 1}, "indices": 2, "material": 0}]}],
         "buffers": [{"byteLength": len(blob)}],
         "bufferViews": [{"buffer": 0, "byteOffset": offs[0], "byteLength": len(bufs[0]), "target": 34962},
                         {"buffer": 0, "byteOffset": offs[1], "byteLength": len(bufs[1]), "target": 34962},
                         {"buffer": 0, "byteOffset": offs[2], "byteLength": len(bufs[2]), "target": 34963}],
         "accessors": [{"bufferView": 0, "componentType": 5126, "count": len(V), "type": "VEC3", "min": V.min(0).tolist(), "max": V.max(0).tolist()},
                       {"bufferView": 1, "componentType": 5121, "normalized": True, "count": len(C), "type": "VEC4"},
                       {"bufferView": 2, "componentType": 5125, "count": len(I), "type": "SCALAR"}]}
    js = json.dumps(j).encode(); js += b" " * ((-len(js)) % 4)
    out = b"glTF" + np.uint32(2).tobytes() + np.uint32(12 + 8 + len(js) + 8 + len(blob)).tobytes()
    out += np.uint32(len(js)).tobytes() + b"JSON" + js + np.uint32(len(blob)).tobytes() + b"BIN\0" + blob
    Path(path).write_bytes(out)


def planes_mesh(outp):
    import r_c05pl_planes as P
    PLN = json.loads((PL / "planes_full.json").read_text()); D, _ = P.lift(); Pp = D["P"].astype(np.float64); cl = D["cls"]
    grp = {"floor": cl == 1, "ceiling": cl == 3, "wall": (cl == 2) | (cl == 4)}; Vs, Fs, Cs = [], [], []; nv = 0; rows = []; cell = 0.10
    for p in PLN["planes"]:
        if p["ext"] is None:
            continue
        n = np.array(p["n"]); o = p["o"]; Q = Pp[grp[p["kind"]]]; Q = Q[np.abs(Q @ n + o) < P.TOL]
        t1 = np.array(p["ext"]["t1"]); t2 = np.array(p["ext"]["t2"]); u = np.floor(Q @ t1 / cell).astype(np.int64); v = np.floor(Q @ t2 / cell).astype(np.int64)
        k, cnt = np.unique(np.stack([u, v], 1), axis=0, return_counts=True); k = k[cnt >= 3]
        for a, b in k:
            for du, dv in ((0, 0), (1, 0), (1, 1), (0, 1)):
                Vs.append(((a + du) * cell) * t1 + ((b + dv) * cell) * t2 - o * n)
            Fs += [[nv, nv + 1, nv + 2], [nv, nv + 2, nv + 3]]; Cs += [KCOL[p["kind"]]] * 4; nv += 4
        rows.append(dict(id=p["id"], kind=p["kind"], cells=int(len(k)), area_m2=round(len(k) * cell * cell, 2)))
    write_glb_vc(outp, np.array(Vs), np.array(Fs), np.array(Cs)); print(json.dumps(dict(planes=rows, faces=len(Fs))), flush=True)
    return rows


def flat(meshes):
    import open3d as o3d
    PLN = json.loads((PL / "planes_full.json").read_text()); res = {}
    for mp in meshes:
        Vm = np.asarray(o3d.io.read_triangle_mesh(str(mp)).vertices); r = {}
        for p in PLN["planes"]:
            if p["ext"] is None:
                continue
            n = np.array(p["n"]); e = p["ext"]; d = Vm @ n + p["o"]; u = Vm @ np.array(e["t1"]); v = Vm @ np.array(e["t2"])
            sel = (np.abs(d) < 0.10) & (u >= e["u"][0]) & (u <= e["u"][1]) & (v >= e["v"][0]) & (v <= e["v"][1]); dd = np.abs(d[sel]) * 100
            r[f"{p['id']}_{p['kind']}"] = dict(n_vert=int(sel.sum()), rms_cm=float(np.sqrt(np.mean(dd ** 2))) if len(dd) else None,
                                               p90_cm=float(np.percentile(dd, 90)) if len(dd) else None, within_1cm=float((dd < 1).mean()) if len(dd) else None)
        res[str(mp)] = r
    print("FLAT", json.dumps(res), flush=True); return res


def ply2glb(inp, outp):
    import open3d as o3d
    m = o3d.io.read_triangle_mesh(str(inp)); write_glb_vc(outp, np.asarray(m.vertices), np.asarray(m.triangles), (np.asarray(m.vertex_colors) * 255).round())


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "tsdf":
        tsdf(a[1], a[2])
    elif a[0] == "planes":
        planes_mesh(a[1])
    elif a[0] == "flat":
        out = flat(a[2:]); Path(a[1]).write_text(json.dumps(dict(made=time.strftime("%F %T"), rule="vertices inside plane extent with |d| < 10 cm, planes_full.json", res=out), indent=1))
    elif a[0] == "glb":
        ply2glb(a[1], a[2])
