#!/usr/bin/env python3
"""compo step 6 (CPU): re-texture accepted objects and the planes from the real desk keyframe photos (generated colours discarded),
then assemble runs/compo_20261129/tex_121801_compo.glb.
Texture rule: xatlas UVs, texel 2.5 mm; per face the views are ranked by cos(normal, view)^2 / distance^2 among the 24 desk kf
(projected inside the image with 8 px margin, in front); per texel the best-ranked view (top 4) where the texel is the first ray
hit (|t - r| <= 1 cm) against the whole compo scene is sampled bilinearly from dump_ba/img; texels seen by no view get the mesh's mean
seen colour (counted as unseen). No exposure gain (same as w9 f2 --no-gain 1).
GLB nodes: obj_<name> (accepted generated meshes), plane_floor, plane_desk_top, scan_remainder (baseline w9 faces in R minus replaced
plane faces minus the scan pieces of accepted objects, original w9 texture bytes).
usage: c6_texture.py [seed]   (default 0)"""
import json, sys

import cv2
import numpy as np
import open3d as o3d
import xatlas

from common import OUT, BASE_GLB, desk_kf, img, now, wjson
import glb

TEXEL = 0.0025


def raster_uv(UV, F, Wt, Ht):
    """per texel: face id (-1 none) + barycentrics."""
    fid = np.full((Ht, Wt), -1, np.int64); bary = np.zeros((Ht, Wt, 3), np.float32)
    P = UV * [Wt, Ht]
    for f in range(len(F)):
        a, b, c = P[F[f]]
        x0, x1 = int(np.floor(min(a[0], b[0], c[0]))), int(np.ceil(max(a[0], b[0], c[0])))
        y0, y1 = int(np.floor(min(a[1], b[1], c[1]))), int(np.ceil(max(a[1], b[1], c[1])))
        x0, y0 = max(x0, 0), max(y0, 0); x1, y1 = min(x1, Wt - 1), min(y1, Ht - 1)
        if x1 < x0 or y1 < y0:
            continue
        ys, xs = np.mgrid[y0:y1 + 1, x0:x1 + 1]; px = xs + 0.5; py = ys + 0.5
        den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(den) < 1e-12:
            continue
        l0 = ((b[1] - c[1]) * (px - c[0]) + (c[0] - b[0]) * (py - c[1])) / den
        l1 = ((c[1] - a[1]) * (px - c[0]) + (a[0] - c[0]) * (py - c[1])) / den; l2 = 1 - l0 - l1
        m = (l0 >= -0.02) & (l1 >= -0.02) & (l2 >= -0.02)
        fid[ys[m], xs[m]] = f; bary[ys[m], xs[m]] = np.stack([l0[m], l1[m], l2[m]], -1)
    return fid, bary


def remap(im, u, v, w=4096):
    n = len(u); m = int(np.ceil(n / w)) * w; U = np.zeros(m, np.float32); Vv = np.zeros(m, np.float32); U[:n] = u; Vv[:n] = v
    return cv2.remap(im, U.reshape(-1, w), Vv.reshape(-1, w), cv2.INTER_LINEAR).reshape(-1, 3)[:n]


def texture_mesh(V, F, scene, views, K, W, H, name):
    vm, idx, uv = xatlas.parametrize(V.astype(np.float32), F.astype(np.uint32))
    V2 = V[vm]; F2 = idx.astype(np.int64)
    area = np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1).sum() / 2
    side = int(np.clip(np.sqrt(area / TEXEL ** 2 * 1.6), 256, 4096)); side = int(np.ceil(side / 4) * 4)
    fid, bary = raster_uv(uv, F2, side, side)
    tm = fid >= 0; fi = fid[tm]; bc = bary[tm]
    X = (bc[:, :1] * V2[F2[fi, 0]] + bc[:, 1:2] * V2[F2[fi, 1]] + bc[:, 2:3] * V2[F2[fi, 2]])
    N = np.cross(V2[F2[:, 1]] - V2[F2[:, 0]], V2[F2[:, 2]] - V2[F2[:, 0]]); N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    C = V2[F2].mean(1)
    # face x view score
    S = np.zeros((len(F2), len(views)))
    for j, (k, T) in enumerate(views):
        Ti = np.linalg.inv(T); Pc = C @ Ti[:3, :3].T + Ti[:3, 3]; z = Pc[:, 2]
        u = Pc[:, 0] / np.maximum(z, 1e-6) * K[0, 0] + K[0, 2]; v = Pc[:, 1] / np.maximum(z, 1e-6) * K[1, 1] + K[1, 2]
        dv = T[:3, 3] - C; dist = np.linalg.norm(dv, axis=1); cs = np.abs((N * dv).sum(1)) / dist   # two-sided (generated meshes may flip)
        ok = (z > 0.1) & (u > 8) & (u < W - 8) & (v > 8) & (v < H - 8)
        S[:, j] = np.where(ok, cs ** 2 / dist ** 2, 0)
    rank = np.argsort(-S, 1)[:, :4]
    col = np.zeros((len(X), 3), np.float32); done = np.zeros(len(X), bool)
    imgs = {}
    for r in range(4):
        vj = rank[fi, r]; sc_ok = S[fi, vj] > 0
        for j in np.unique(vj[~done & sc_ok]):
            sel = np.nonzero(~done & sc_ok & (vj == j))[0]; k, T = views[j]
            d = X[sel] - T[:3, 3]; rr = np.linalg.norm(d, axis=1)
            th = scene.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(T[:3, 3], d.shape), d / rr[:, None]], 1).astype(np.float32)))["t_hit"].numpy()
            vis = np.abs(th - rr) <= 0.01; sel = sel[vis]
            if not len(sel):
                continue
            if k not in imgs:
                imgs[k] = img(k).astype(np.float32)
            Ti = np.linalg.inv(T); Pc = X[sel] @ Ti[:3, :3].T + Ti[:3, 3]
            u = (Pc[:, 0] / Pc[:, 2] * K[0, 0] + K[0, 2] - 0.5).astype(np.float32); v = (Pc[:, 1] / Pc[:, 2] * K[1, 1] + K[1, 2] - 0.5).astype(np.float32)
            col[sel] = remap(imgs[k], u, v); done[sel] = True
    unseen = float(1 - done.mean())
    if done.any():
        col[~done] = col[done].mean(0)
    tex = np.zeros((side, side, 3), np.float32); tex[tm] = col
    # gutter dilation
    filled = tm.copy(); t8 = tex.copy()
    for _ in range(6):
        dil = cv2.dilate(t8, np.ones((3, 3), np.uint8)); cnt = cv2.dilate(filled.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        nb = cnt & ~filled
        if not nb.any():
            break
        s = cv2.blur(t8 * filled[..., None], (3, 3)); w = cv2.blur(filled.astype(np.float32), (3, 3))
        t8[nb] = s[nb] / np.maximum(w[nb, None], 1e-6); filled |= nb
    ok, buf = cv2.imencode(".jpg", np.clip(t8, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 92])
    cv2.imwrite(str(OUT / "tex" / f"{name}.jpg"), np.clip(t8, 0, 255).astype(np.uint8))
    return dict(name=name, V=V2, F=F2, UV=uv, img_bytes=buf.tobytes(), mime="image/jpeg"), dict(side=side, texels=int(tm.sum()), unseen_texel_share=round(unseen, 4), faces=int(len(F2)))


def main():
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    (OUT / "tex").mkdir(exist_ok=True)
    kfs, TT, K, W, H, sel = desk_kf(); views = [(k, TT[k]) for k in kfs]
    fitj = json.loads((OUT / "obj/fit.json").read_text())["objects"]
    base = np.load(OUT / "baseline_R.npz"); BV, BF = base["V"], base["F"]
    pl = np.load(OUT / "planes/planes.npz"); pj = json.loads((OUT / "planes/planes.json").read_text())
    remove = np.zeros(len(BF), bool); remove[pl["replaced_rows"]] = True
    bfix = json.loads((OUT / "obj/fit_bfix.json").read_text())["objects"]   # accept after the (b) mask-limit bug fix (c4b_bfix.py)
    acc = [n for n, o in bfix.items() if o.get(f"s{seed}", {}).get("accept_fixed")]
    objs = {}
    for n in acc:
        import trimesh
        m = trimesh.load(OUT / "obj" / n / f"fitted_s{seed}.ply", process=False); objs[n] = (np.asarray(m.vertices, np.float64), np.asarray(m.faces, np.int64))
        remove[np.load(OUT / "obj" / n / "scan_piece.npz")["face_rows"]] = True
    RF = BF[~remove]
    # plane meshes split by plane: rebuild from planes.npz (one mesh holding both planes is fine for texturing; split by normal)
    PV, PF = pl["V"], pl["F"]
    # visibility scene = remainder + planes + accepted objects
    allV = [BV, PV] + [v for v, f in objs.values()]; allF = [RF, PF]; off = len(BV) + len(PV)
    for v, f in objs.values():
        allF.append(f + off); off += len(v)
    allF[1] = PF + len(BV)
    sc = o3d.t.geometry.RaycastingScene(nthreads=8)
    sc.add_triangles(o3d.core.Tensor(np.concatenate(allV).astype(np.float32)), o3d.core.Tensor(np.concatenate(allF).astype(np.uint32)))
    meshes, info = [], {}
    for n, (v, f) in objs.items():
        m, i = texture_mesh(v, f, sc, views, K, W, H, f"obj_{n}"); m["extras"] = dict(kind="generated shape fitted to measured depth, texture from real photos", seed=seed)
        meshes.append(m); info[f"obj_{n}"] = i; print(n, i, flush=True)
    # planes: split connected by plane equation
    for nm, p in pj["planes"].items():
        if not p.get("found"):
            continue
        n_, d_ = np.array(p["n"]), p["d"]; Cp = PV[PF].mean(1); fsel = np.abs(Cp @ n_ + d_) < 1e-4
        used = np.unique(PF[fsel]); remap = -np.ones(len(PV), np.int64); remap[used] = np.arange(len(used))
        m, i = texture_mesh(PV[used], remap[PF[fsel]], sc, views, K, W, H, f"plane_{nm}"); m["extras"] = dict(kind="RANSAC plane from measured depth, texture from real photos")
        meshes.append(m); info[f"plane_{nm}"] = i; print(nm, i, flush=True)
    # remainder with the original w9 texture bytes
    used = np.unique(RF); remap = -np.ones(len(BV), np.int64); remap[used] = np.arange(len(used))
    raw, mime = glb.raw_image_of_single(BASE_GLB)
    meshes.append(dict(name="scan_remainder", V=BV[used], F=remap[RF], UV=base["UV"][used], img_bytes=raw, mime=mime,
                       extras=dict(kind="baseline w9 scan faces in R (incl. rejected objects' scan pieces), original texture")))
    out = OUT / f"tex_121801_compo{'' if seed == 0 else '_s%d' % seed}.glb"; glb.write(out, meshes)
    # baseline crop GLB (same region, same w9 texture) for side-by-side + the judge
    used = np.unique(BF); remap = -np.ones(len(BV), np.int64); remap[used] = np.arange(len(used))
    glb.write(OUT / "tex_121801_baselineR.glb", [dict(name="baseline_R", V=BV[used], F=remap[BF], UV=base["UV"][used], img_bytes=raw, mime=mime)])
    wjson(OUT / "tex" / f"tex_s{seed}.json", dict(made=now(), rules=__doc__, seed=seed, accepted=acc, meshes=info, remainder_faces=int(len(RF)),
                                                  removed_baseline_faces=int(remove.sum()), glb=str(out)))
    print("wrote", out)


if __name__ == "__main__":
    main()
