import numpy as np, open3d as o3d, sys
from c2common import NAMES, OUT2, pts, load_mesh
for nm in sys.argv[1:]:
    V, F = load_mesh(OUT2 / "obj" / nm / "m1.ply"); p = pts(nm)
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
    for k in ("fit", "gold"):
        P = p[k]; d = sc.compute_distance(o3d.core.Tensor(P.astype(np.float32))).numpy()
        occ = sc.compute_occupancy(o3d.core.Tensor(P.astype(np.float32))).numpy()
        print(nm, k, len(P), "median cm", round(float(np.median(d)) * 100, 2), "inside share", round(float(occ.mean()), 3),
              "centroid", P.mean(0).round(3), "mesh centroid", V.mean(0).round(3))
    # gold vs fused nearest
    from scipy.spatial import cKDTree
    print(" gold->fused median cm", round(float(np.median(cKDTree(p["fit"]).query(p["gold"])[0])) * 100, 2))
