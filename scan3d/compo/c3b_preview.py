#!/usr/bin/env python3
"""compo: preview sheet of generated meshes (raw, seed 0/1) next to the first input crop. out: obj/gen_sheet.jpg"""
import json
import cv2
import numpy as np
import open3d as o3d
from common import OUT


def shade(V, F, az, el=25, S=240):
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
    c = (V.max(0) + V.min(0)) / 2; r = np.linalg.norm(V.max(0) - V.min(0)) * 1.1
    a, e = np.radians(az), np.radians(el); eye = c + r * np.array([np.sin(a) * np.cos(e), np.sin(e), np.cos(a) * np.cos(e)])
    rays = o3d.t.geometry.RaycastingScene.create_rays_pinhole(45, c.tolist(), eye.tolist(), [0, 1, 0], S, S)
    out = sc.cast_rays(rays); n = out["primitive_normals"].numpy(); hit = np.isfinite(out["t_hit"].numpy())
    L = np.array([0.4, 0.8, 0.45]); L /= np.linalg.norm(L); g = np.abs((n * L).sum(-1)) * 0.8 + 0.2
    return (np.where(hit, g, 0.08) * 255).astype(np.uint8)


rows = []
for d in sorted((OUT / "obj").iterdir()):
    if not (d / "gen_s0.ply").exists():
        continue
    crop = cv2.imread(str(sorted(d.glob("crop_*.png"))[0]), cv2.IMREAD_UNCHANGED); crop = cv2.resize(crop[..., :3], (240, 240))
    tiles = [crop]
    for sd in (0, 1):
        m = o3d.io.read_triangle_mesh(str(d / f"gen_s{sd}.ply")); V, F = np.asarray(m.vertices), np.asarray(m.triangles)
        for az in (30, 150):
            tiles.append(cv2.cvtColor(shade(V, F, az), cv2.COLOR_GRAY2BGR))
    t = np.hstack(tiles); cv2.putText(t, d.name, (5, 20), 0, 0.6, (0, 255, 255), 2); rows.append(t)
cv2.imwrite(str(OUT / "obj/gen_sheet.jpg"), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])
