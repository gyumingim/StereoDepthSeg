#!/usr/bin/env python3
"""compo2 M2 (CPU): primitive code per object, deterministic (no VLM: no API key on this machine).
Rules = GATE.md "M2" (+ v3: input = M1 v2 hull). Gravity frame Rf of the M1 v2 hull; init box = 2-98 % extents of the hull
vertices in that frame. Candidates: box, chamfered box (chamfer = min(8 % of the smallest side, 1.5 cm)), upright cylinder,
horizontal cylinders along a1 / a2 (elliptic: the 3 sizes are the bounding box of the primitive).
J = median(fused point -> primitive surface, cm) + 2 x (1 - mean mask IoU over the 24 desk kf at 240x135); IoU ignores pixels where
the primitive is hidden (another object's label, or fused depth > 2 cm nearer). 3 rounds of coordinate descent over centre xyz,
sizes, yaw (steps 1 cm / 3 deg, halved each round), a move kept only if J drops. Clamp: sizes in [0.85, 1.15] x init, centre
within 5 cm of init. Best candidate = lowest J.
out: runs/compo2_20261129/obj/<name>/m2.ply (world, subdivided to <= 2 cm edges for texturing), m2.json, obj/m2.json"""
import json, time

import cv2
import numpy as np
import open3d as o3d
import trimesh

from c2common import NAMES, OUT2, SEG, desk_kf, fused, load_mesh, now, odir, pts, save_mesh, wjson

DS = 4


def prim(kind, s):
    """unit-free primitive with bounding box sizes s, centred at 0, frame axes (a1, a2, up)."""
    if kind == "box":
        m = trimesh.creation.box(extents=s)
    elif kind == "chamfer_box":
        ch = min(0.08 * min(s), 0.015); P = []
        for sg in np.array(np.meshgrid([-1, 1], [-1, 1], [-1, 1])).reshape(3, -1).T:
            c = sg * s / 2
            for i in range(3):
                q = c.copy(); q[i] -= sg[i] * ch; P.append(q)
        m = trimesh.convex.convex_hull(np.array(P))
    else:
        m = trimesh.creation.cylinder(radius=0.5, height=1.0, sections=48)
        if kind == "cyl_a1":
            m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
        elif kind == "cyl_a2":
            m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
        m.apply_scale(1.0); m.vertices = m.vertices * s
    return np.asarray(m.vertices, np.float64), np.asarray(m.faces, np.int64)


def place(kind, p, Rf):
    c, s, yaw = p[:3], p[3:6], p[6]
    V, F = prim(kind, s); cy, sy = np.cos(yaw), np.sin(yaw); Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return (V @ Rz.T + c) @ Rf, F


class Judge:
    def __init__(self, oi, P, kfs, TT, K, W, H):
        self.P = P; w, h = W // DS, H // DS; K2 = K.copy(); K2[:2] /= DS
        vv, uu = np.mgrid[0:h, 0:w]; ray = np.stack([(uu + 0.5 - K2[0, 2]) / K2[0, 0], (vv + 0.5 - K2[1, 2]) / K2[1, 1], np.ones((h, w))], -1).reshape(-1, 3)
        self.rn = np.linalg.norm(ray, axis=1); self.views = []
        for k in kfs:
            T = TT[k]; L = cv2.resize(cv2.imread(str(SEG / "labels" / f"{k:05d}.png"), 0), (w, h), interpolation=cv2.INTER_NEAREST).reshape(-1)
            Z = cv2.resize(fused(k), (w, h), interpolation=cv2.INTER_NEAREST).reshape(-1); d = ray @ T[:3, :3].T
            R = np.concatenate([np.broadcast_to(T[:3, 3], d.shape), d / self.rn[:, None]], 1).astype(np.float32)
            self.views.append((o3d.core.Tensor(R), L == oi + 1, (L > 0) & (L != oi + 1), Z))

    def __call__(self, V, F):
        sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
        dist = float(np.median(sc.compute_distance(o3d.core.Tensor(self.P.astype(np.float32))).numpy())) * 100
        ious = []
        for R, m, other, Z in self.views:
            t = sc.cast_rays(R)["t_hit"].numpy(); hit = np.isfinite(t); z = np.where(hit, t / self.rn, 0)
            hid = hit & (other | ((Z > 0) & (Z < z - 0.02))); val = ~hid
            un = ((hit | m) & val).sum()
            if un == 0:
                continue
            ious.append(((hit & m & val).sum()) / un)
        iou = float(np.mean(ious)) if ious else 0.0
        return dist + 2 * (1 - iou), dist, iou


def descend(kind, p0, Rf, judge, log):
    lo_s, hi_s = 0.85 * p0[3:6], 1.15 * p0[3:6]
    def clamp(p):
        p = p.copy(); p[3:6] = np.clip(p[3:6], lo_s, hi_s); dc = p[:3] - p0[:3]; n = np.linalg.norm(dc)
        if n > 0.05:
            p[:3] = p0[:3] + dc * 0.05 / n
        return p
    p = p0.copy(); J, d, i = judge(*place(kind, p, Rf)); log.append(dict(round=0, J=round(J, 4), dist_cm=round(d, 3), iou=round(i, 4)))
    for r in range(3):
        st = np.array([0.01] * 6 + [np.radians(3)]) / 2 ** r
        for j in range(7):
            best = None
            for sg in (1, -1):
                q = p.copy(); q[j] += sg * st[j]; q = clamp(q)
                Jq, dq, iq = judge(*place(kind, q, Rf))
                if Jq < J and (best is None or Jq < best[0]):
                    best = (Jq, dq, iq, q)
            if best:
                J, d, i, p = best
        log.append(dict(round=r + 1, J=round(J, 4), dist_cm=round(d, 3), iou=round(i, 4)))
    return p, J, d, i


def main():
    kfs, TT, K, W, H, sel = desk_kf(); res = {}
    for oi, nm in enumerate(NAMES):
        t0 = time.time(); hp = OUT2 / "obj" / nm / "m1v2.ply"
        if not hp.exists():
            res[nm] = dict(skipped="no M1 v2 hull"); print(nm, "skip"); continue
        Rf = np.array(json.loads((OUT2 / "obj" / nm / "m1v2.json").read_text())["Rf"]); V1, _ = load_mesh(hp); q = V1 @ Rf.T
        lo, hi = np.percentile(q, 2, 0), np.percentile(q, 98, 0); p0 = np.concatenate([(lo + hi) / 2, hi - lo, [0.0]])
        P = pts(nm)["fit"]; P = P[np.random.default_rng(0).choice(len(P), min(6000, len(P)), replace=False)]
        judge = Judge(oi, P, kfs, TT, K, W, H); cands = {}
        for kind in ("box", "chamfer_box", "cyl_up", "cyl_a1", "cyl_a2"):
            log = []; p, J, d, i = descend(kind, p0, Rf, judge, log)
            cands[kind] = dict(J=round(J, 4), dist_cm=round(d, 3), iou=round(i, 4), params=dict(centre_frame=p[:3].round(4).tolist(), size_m=p[3:6].round(4).tolist(),
                                                                                            yaw_deg=round(float(np.degrees(p[6])), 2)), log=log, _p=p)
            print(nm, kind, cands[kind]["J"], cands[kind]["dist_cm"], cands[kind]["iou"], flush=True)
        best = min(cands, key=lambda k: cands[k]["J"]); V, F = place(best, cands[best]["_p"], Rf)
        tm = trimesh.Trimesh(V, F, process=True); v2, f2 = trimesh.remesh.subdivide_to_size(tm.vertices, tm.faces, 0.02)
        save_mesh(odir(nm) / "m2.ply", np.asarray(v2), np.asarray(f2))
        for c in cands.values():
            c.pop("_p")
        info = dict(chosen=best, init=dict(centre_frame=p0[:3].round(4).tolist(), size_m=p0[3:6].round(4).tolist()), candidates=cands, Rf=Rf.tolist(),
                    faces=int(len(f2)), vlm="none (no API key configured)", runtime_s=round(time.time() - t0, 1))
        res[nm] = info; wjson(odir(nm) / "m2.json", dict(made=now(), object=nm, **info)); print(nm, "->", best, info["runtime_s"], "s", flush=True)
    wjson(OUT2 / "obj/m2.json", dict(made=now(), rules=__doc__, objects=res))


if __name__ == "__main__":
    main()
