#!/usr/bin/env python3
"""mvsa_20261205 quick mesh look (CPU, no GUI): render each mesh from a keyframe camera (BA2 pose, Kr, 960x540) by z-buffered
splatting of 20 M area-uniform surface samples with face-normal shading (lambert, light = camera direction) -> shows ripples / holes / doubled layers. Korean labels.
  python m_meshview.py OUT.jpg KF[,KF..] NAME=MESH.ply ...
"""
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m_common import *  # noqa


def sample(V, F, n, rng):
    """area-uniform surface points + their face normals (decimated meshes have big flat triangles: vertices alone leave gaps)."""
    e1 = V[F[:, 1]] - V[F[:, 0]]; e2 = V[F[:, 2]] - V[F[:, 0]]; c = np.cross(e1, e2); A = 0.5 * np.linalg.norm(c, axis=1)
    f = rng.choice(len(F), n, p=A / A.sum()); r1 = np.sqrt(rng.random(n)); r2 = rng.random(n)
    P = V[F[f, 0]] + e1[f] * (r1 * (1 - r2))[:, None] + e2[f] * (r1 * r2)[:, None]
    return P, c[f] / np.maximum(np.linalg.norm(c[f], axis=1, keepdims=True), 1e-12)


def render(P, N, Tc, K, W, H):
    Pc = (P - Tc[:3, 3]) @ Tc[:3, :3]; z = Pc[:, 2]; ok = z > 0.05
    u = np.round(Pc[ok, 0] / z[ok] * K[0, 0] + K[0, 2]).astype(int); v = np.round(Pc[ok, 1] / z[ok] * K[1, 1] + K[1, 2]).astype(int)
    s = np.abs((N[ok] @ Tc[:3, :3])[:, 2]); z = z[ok]; m = (u >= 0) & (u < W) & (v >= 0) & (v < H); u, v, z, s = u[m], v[m], z[m], s[m]
    o = np.argsort(-z, kind="stable"); zb = np.full((H, W), np.inf); img = np.zeros((H, W)); zb[v[o], u[o]] = z[o]; img[v[o], u[o]] = s[o]
    out = (np.clip(img, 0, 1) * 220 + 20).astype(np.uint8); out[~np.isfinite(zb)] = 0
    return out


def main():
    import open3d as o3d
    outp = sys.argv[1]; kfs = [int(x) for x in sys.argv[2].split(",")]; items = [a.split("=", 1) for a in sys.argv[3:]]
    kf, T, K, W, H, vm = cams(); pos = {int(i): n for n, i in enumerate(kf)}
    meshes = []
    for name, p in items:
        m = o3d.io.read_triangle_mesh(p); P_, N_ = sample(np.asarray(m.vertices), np.asarray(m.triangles), 20_000_000, np.random.default_rng(0)); meshes.append((name, P_, N_))
    f1 = ImageFont.truetype("/mnt/c/Windows/Fonts/malgun.ttf", 20); w, h = W // 2, H // 2
    canvas = Image.new("RGB", (w * (len(meshes) + 1), (h + 30) * len(kfs)), (255, 255, 255)); dr = ImageDraw.Draw(canvas)
    for r, i in enumerate(kfs):
        Tc = T[pos[i]]; canvas.paste(Image.fromarray(cv2.resize(rgb(i), (w, h), interpolation=cv2.INTER_AREA)), (0, r * (h + 30) + 30))
        dr.text((6, r * (h + 30) + 4), f"사진 kf {i}", font=f1, fill=(0, 0, 0))
        for k, (name, P_, N_) in enumerate(meshes):
            im = render(P_, N_, Tc, K, W, H); canvas.paste(Image.fromarray(cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA)).convert("RGB"), ((k + 1) * w, r * (h + 30) + 30))
            dr.text(((k + 1) * w + 6, r * (h + 30) + 4), name, font=f1, fill=(0, 0, 0))
        print("view", i, flush=True)
    canvas.save(outp, quality=88)


if __name__ == "__main__":
    main()
