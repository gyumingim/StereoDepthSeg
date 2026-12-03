"""Export SAM 3D outputs for the web page: decimated vertex-colour GLB + raw copies.

usage: python s3d_export.py <vc_out_dir> <site_sam3d_dir> [target_faces] [tex_out_dir]
vc_out_dir: run without --texture (vertex-colour GLB + gaussian PLY).
  -> box_NN_full.glb (raw), box_NN_vc.glb (decimated to target_faces), box_NN.ply
tex_out_dir: run with --texture (official simplify + baked 1024 texture) -> box_NN.glb
"""
import glob, json, os, shutil, sys
import numpy as np
import open3d as o3d
import trimesh

src, dst = sys.argv[1], sys.argv[2]
target = int(sys.argv[3]) if len(sys.argv) > 3 else 150000
tex = sys.argv[4] if len(sys.argv) > 4 else None
os.makedirs(dst, exist_ok=True)
info = {}
for g in sorted(glob.glob(os.path.join(src, "box_*.glb"))):
    name = os.path.basename(g)[:-4]
    m = trimesh.load(g, force="mesh", process=False)
    v = np.asarray(m.vertices); f = np.asarray(m.faces)
    col = np.asarray(m.visual.vertex_colors)[:, :3] / 255.0
    om = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v), o3d.utility.Vector3iVector(f))
    om.vertex_colors = o3d.utility.Vector3dVector(col)
    om = om.remove_duplicated_vertices()
    n0 = len(om.triangles)
    if n0 > target:
        om = om.simplify_quadric_decimation(target)
    om = om.remove_unreferenced_vertices()
    tm = trimesh.Trimesh(np.asarray(om.vertices), np.asarray(om.triangles), process=False)
    tm.visual.vertex_colors = (np.clip(np.asarray(om.vertex_colors), 0, 1) * 255).astype(np.uint8)
    tm.export(os.path.join(dst, name + "_vc.glb"))
    shutil.copy2(g, os.path.join(dst, name + "_full.glb"))
    p = g[:-4] + ".ply"
    if os.path.exists(p):
        shutil.copy2(p, os.path.join(dst, name + ".ply"))
    ext = tm.bounds[1] - tm.bounds[0]
    info[name] = {"faces_full": int(len(f)), "faces_web": int(len(tm.faces)), "extent": ext.round(3).tolist(),
                  "vc_mb": round(os.path.getsize(os.path.join(dst, name + "_vc.glb")) / 1e6, 1)}
    if tex and os.path.exists(os.path.join(tex, name + ".glb")):
        tg = os.path.join(tex, name + ".glb")
        shutil.copy2(tg, os.path.join(dst, name + ".glb"))
        tt = trimesh.load(tg, force="mesh")
        info[name].update(faces_tex=int(len(tt.faces)), tex_mb=round(os.path.getsize(tg) / 1e6, 1))
    print(name, info[name], flush=True)
json.dump(info, open(os.path.join(dst, "export_info.json"), "w"), indent=1)
