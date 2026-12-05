#!/usr/bin/env python3
"""surface_20261205 task B 'native' mesh: PGSR render.py's own TSDF recipe (open3d ScalableTSDFVolume, voxel 1 cm, sdf_trunc 4 voxel = 4 cm,
depth_trunc 5 m, RGB8, then post_process_mesh(num_cluster=1) = keep only the largest connected cluster, drop clusters < 50 triangles) applied to the
PGSR plane depths already rendered by s_pgsr_depth.py (in OUR camera, so intrinsics = Kr; PGSR's render.py itself produced an EMPTY volume here,
cause not found) -> then s_decimate rules (<= 1.5 M triangles).  CPU only.
python s_o3d_tsdf.py DEPTH_DIR OUT.ply"""
import json, sys, time
from pathlib import Path
import cv2, numpy as np, open3d as o3d
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams, DUMP


def main():
    dd, outp = Path(sys.argv[1]), sys.argv[2]; kf, T, K, W, H, vm = cams(); t0 = time.time()
    vol = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=0.01, sdf_trunc=0.04, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
    intr = o3d.camera.PinholeCameraIntrinsic(W, H, K[0, 0], K[1, 1], K[0, 2], K[1, 2])
    for ci, i in enumerate(kf):
        f = np.load(dd / f"{int(i):05d}.npz"); Z = np.where(f["F"] > 0, f["Z"], 0).astype(np.float64); Z[Z > 5.0] = 0
        col = o3d.geometry.Image(np.ascontiguousarray(cv2.cvtColor(cv2.imread(str(DUMP / "img" / f"{int(i):05d}.png")), cv2.COLOR_BGR2RGB)))
        dep = o3d.geometry.Image((Z * 1000).astype(np.uint16))
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(col, dep, depth_scale=1000.0, depth_trunc=5.0, convert_rgb_to_intensity=False)
        vol.integrate(rgbd, intr, np.linalg.inv(T[ci]))
        if ci % 100 == 0:
            print(ci, f"{time.time() - t0:.0f}s", flush=True)
    m = vol.extract_triangle_mesh(); n_raw = len(m.triangles); print("raw tri", n_raw, flush=True)
    tc, nt, _ = m.cluster_connected_triangles(); tc = np.asarray(tc); nt = np.asarray(nt)
    keep = nt[tc] >= max(nt.max(), 50); m.remove_triangles_by_mask(~keep); m.remove_unreferenced_vertices(); n_cl = len(m.triangles)
    m.merge_close_vertices(1e-5); m.remove_degenerate_triangles(); m.remove_duplicated_triangles()
    if len(m.triangles) > 1_500_000:
        m = m.simplify_quadric_decimation(1_500_000)
    m.remove_unreferenced_vertices()
    o3d.io.write_triangle_mesh(outp, m, write_ascii=False, compressed=False, write_vertex_normals=False, write_vertex_colors=True, write_triangle_uvs=False)
    info = dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, depth=str(dd), tri_raw=n_raw, tri_largest_cluster=n_cl, tri=len(m.triangles),
                n_clusters=int(len(nt)), runtime_s=round(time.time() - t0, 1))
    Path(outp).with_suffix(".json").write_text(json.dumps(info, indent=1)); print(json.dumps(info), flush=True)


if __name__ == "__main__":
    main()
