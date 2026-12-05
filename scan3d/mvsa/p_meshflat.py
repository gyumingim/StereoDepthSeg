#!/usr/bin/env python3
"""mvsa plane_v1 mesh self-flatness (CPU): m_mesh.flatarea measures distance to the c05pl planes (fitted from FFS), so a flat surface that sits
2 cm off the FFS plane scores 2 cm. Here each mesh gets its OWN plane per c05pl plane region: 3 M area-uniform samples (fresh rng(0) per
mesh), inside the c05pl plane extent and |d| < 10 cm; own plane = 3x trimmed LSQ (inliers < 3 cm of the current plane, start = c05pl plane).
Reported: median |d_own| (cm), share < 1 cm, sampled area < 1 cm of the own plane (m^2), own-vs-c05pl offset at the samples' centroid (cm),
angle (deg).  python p_meshflat.py OUT.json MESH.ply [...]"""
import json, sys, time
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m_common import PL, jdump


def main():
    import open3d as o3d
    outj = sys.argv[1]; PLN = json.loads((PL / "planes_full.json").read_text()); res = {}; n_pts = 3_000_000
    for mp in sys.argv[2:]:
        rng = np.random.default_rng(0); m = o3d.io.read_triangle_mesh(mp); V = np.asarray(m.vertices); F = np.asarray(m.triangles)
        A = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1); tot = float(A.sum())
        f = rng.choice(len(F), n_pts, p=A / tot); r1 = np.sqrt(rng.random(n_pts)); r2 = rng.random(n_pts)
        Q = V[F[f, 0]] * (1 - r1)[:, None] + V[F[f, 1]] * (r1 * (1 - r2))[:, None] + V[F[f, 2]] * (r1 * r2)[:, None]; w = tot / n_pts; r = {}
        for p in PLN["planes"]:
            if p["ext"] is None:
                continue
            n0 = np.array(p["n"]); o0 = p["o"]; e = p["ext"]; d = Q @ n0 + o0; u = Q @ np.array(e["t1"]); v = Q @ np.array(e["t2"])
            X = Q[(u >= e["u"][0]) & (u <= e["u"][1]) & (v >= e["v"][0]) & (v <= e["v"][1]) & (np.abs(d) < 0.10)]
            if len(X) < 100:
                r[f"{p['id']}_{p['kind']}"] = None; continue
            n, o = n0.copy(), o0
            for _ in range(3):
                k = np.abs(X @ n + o) < 0.03
                c = X[k].mean(0); _, _, vt = np.linalg.svd(X[k] - c, full_matrices=False); n2 = vt[2] if vt[2] @ n > 0 else -vt[2]; n, o = n2, -float(n2 @ c)
            dd = np.abs(X @ n + o) * 100; c = X.mean(0)
            r[f"{p['id']}_{p['kind']}"] = dict(median_cm=round(float(np.median(dd)), 3), within_1cm=round(float((dd < 1).mean()), 4), area_1cm_m2=round(float((dd < 1).sum() * w), 2),
                                               area_10cm_m2=round(float(len(X) * w), 2), offset_vs_c05pl_cm=round(float(((c - (c @ n + o) * n) @ n0 + o0) * 100), 2),
                                               angle_deg=round(float(np.degrees(np.arccos(np.clip(abs(n @ n0), 0, 1)))), 2))
        res[mp] = dict(planes=r, total_area_m2=round(tot, 1)); print(mp, json.dumps(r), flush=True)
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, res=res), outj)


if __name__ == "__main__":
    main()
