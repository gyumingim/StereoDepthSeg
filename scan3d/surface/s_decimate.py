#!/usr/bin/env python3
"""surface_20261205: copy a mesh with the same clean-up/decimation as m_mesh.tsdf (merge 1e-5, drop degenerate/duplicate, quadric decimation to
<= MAXTRI = 1.5 M triangles, vertex colours kept) so every compared mesh enters the metrics/texture chain at the same triangle budget.
python s_decimate.py IN.ply OUT.ply [MAXTRI]"""
import json, sys, time
from pathlib import Path
import numpy as np
import open3d as o3d

inp, outp = sys.argv[1], sys.argv[2]; mx = int(float(sys.argv[3])) if len(sys.argv) > 3 else 1_500_000
m = o3d.io.read_triangle_mesh(inp); m.merge_close_vertices(1e-5); m.remove_degenerate_triangles(); m.remove_duplicated_triangles(); n0 = len(m.triangles)
if n0 > mx:
    m = m.simplify_quadric_decimation(mx)
m.remove_unreferenced_vertices()
o3d.io.write_triangle_mesh(outp, m, write_ascii=False, compressed=False, write_vertex_normals=False, write_vertex_colors=m.has_vertex_colors(), write_triangle_uvs=False)
info = dict(made=time.strftime("%F %T"), script=__file__, inp=inp, tri_before=n0, tri=len(m.triangles), verts=len(m.vertices))
Path(outp).with_suffix(".json").write_text(json.dumps(info, indent=1)); print(json.dumps(info), flush=True)
