#!/usr/bin/env python3
"""appear_20261129 E2 (CPU): re-texture the WHOLE current mesh (baseline w9 GLB: same vertices, faces, UV atlas 8192^2) with other
colour rules; only texel colours change (same geometry, same UVs, same resolution, same JPEG q88 as gsm_atlas8k).
Views: all 494 keyframes except index 0 (mis-posed, = w9 --drop-views 0), dump_ba/img 960x540 photos (= compo texturer source), ba2 poses.
Texels: every texel covered by a UV triangle (compo raster_uv rule, barycentric tolerance -0.02), world point from barycentrics.
Per face the views are ranked by cos(normal, view)^2 / distance^2 at the face centroid (two-sided cos, z > 0.1, centroid inside the
image with 8 px margin) = compo c6_texture rule. Per texel a view 'sees' it when the first ray hit from the camera is within 1 cm.
  Tcx  exact compo rule: top-4 ranked views, first visible one, bilinear sample; texels seen by none get the mean seen colour
       (here: of the whole mesh). Seen mask saved.
  Tc   same + the centroid must also be inside the valid (undistorted) image area (vmask, gsm_rjudge rule) - compo's 8 px margin does
       not exclude the black undistortion corners. Unseen -> mean seen colour. Seen mask saved.
  Tcw  = Tc but unseen texels keep the w9 colour (separates the seen-texel rule from the mean fill).
  Tr   reflection-filtering bake (research rec. 3): top-8 ranked views (vmask rule) that see the texel; colour = the sample at the
       weighted 30 % luminance quantile, weights = cos^2/dist^2 (favours head-on, close views); unseen -> w9 colour. Seen mask saved.
Chart gutters: new colours dilated 4 px into texels no triangle covers (rest keeps the w9 bytes).
out: runs/appear_20261129/e2/tex_121801_<arm>.glb, seen_<arm>.png, e2bake.json"""
import sys
import time

import cv2
import numpy as np

from common import BASE_GLB, DUMP, OUT, cams, load_glb, luma, now, remap, scene, vmask, wjson
sys.path.insert(0, str(OUT.parent.parent / "gsmap"))
from gsm_texture import write_glb  # noqa: E402


def raster_uv(UV, F, side):
    fid = np.full((side, side), -1, np.int32); bary = np.zeros((side, side, 2), np.float32)
    P = UV.astype(np.float64) * side
    for f in range(len(F)):
        a, b, c = P[F[f]]
        x0, x1 = int(np.floor(min(a[0], b[0], c[0]))), int(np.ceil(max(a[0], b[0], c[0])))
        y0, y1 = int(np.floor(min(a[1], b[1], c[1]))), int(np.ceil(max(a[1], b[1], c[1])))
        x0, y0 = max(x0, 0), max(y0, 0); x1, y1 = min(x1, side - 1), min(y1, side - 1)
        if x1 < x0 or y1 < y0:
            continue
        den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(den) < 1e-12:
            continue
        ys, xs = np.mgrid[y0:y1 + 1, x0:x1 + 1]; px = xs + 0.5; py = ys + 0.5
        l0 = ((b[1] - c[1]) * (px - c[0]) + (c[0] - b[0]) * (py - c[1])) / den
        l1 = ((c[1] - a[1]) * (px - c[0]) + (a[0] - c[0]) * (py - c[1])) / den; l2 = 1 - l0 - l1
        m = (l0 >= -0.02) & (l1 >= -0.02) & (l2 >= -0.02)
        fid[ys[m], xs[m]] = f; bary[ys[m], xs[m], 0] = l0[m]; bary[ys[m], xs[m], 1] = l1[m]
        if f % 200000 == 0:
            print("raster", f, len(F), flush=True)
    return fid, bary


def rank_views(C, N, views, K, W, H, k, vm=None):
    nF = len(C); topS = np.zeros((nF, k), np.float32); topJ = np.zeros((nF, k), np.int32)
    for j, (kk, T) in enumerate(views):
        Ti = np.linalg.inv(T); Pc = C @ Ti[:3, :3].T + Ti[:3, 3]; z = Pc[:, 2]
        u = Pc[:, 0] / np.maximum(z, 1e-6) * K[0, 0] + K[0, 2]; v = Pc[:, 1] / np.maximum(z, 1e-6) * K[1, 1] + K[1, 2]
        dv = T[:3, 3] - C; dist = np.linalg.norm(dv, axis=1); cs = np.abs((N * dv).sum(1)) / dist
        ok = (z > 0.1) & (u > 8) & (u < W - 8) & (v > 8) & (v < H - 8)
        if vm is not None:
            ok[ok] &= vm[v[ok].astype(int), u[ok].astype(int)]
        S = np.where(ok, cs ** 2 / dist ** 2, 0).astype(np.float32)
        allS = np.concatenate([topS, S[:, None]], 1); allJ = np.concatenate([topJ, np.full((nF, 1), j, np.int32)], 1)
        o = np.argpartition(-allS, k - 1, axis=1)[:, :k]
        topS = np.take_along_axis(allS, o, 1); topJ = np.take_along_axis(allJ, o, 1)
    o = np.argsort(-topS, 1); return np.take_along_axis(topS, o, 1), np.take_along_axis(topJ, o, 1)


def sample_ranks(X, fi, topS, topJ, views, K, imgs, sc, nr):
    """per rank r < nr: visible flag and BGR sample (uint8) of view topJ[fi, r] at texel points X."""
    import open3d as o3d
    n = len(X); vis = np.zeros((nr, n), bool); col = np.zeros((nr, n, 3), np.uint8)
    for r in range(nr):
        vj = topJ[fi, r]; act = topS[fi, r] > 0; idx = np.nonzero(act)[0]; o = np.argsort(vj[idx], kind="stable"); idx = idx[o]
        js = vj[idx]; bnd = np.searchsorted(js, np.arange(len(views) + 1))
        for j in range(len(views)):
            sel = idx[bnd[j]:bnd[j + 1]]
            if not len(sel):
                continue
            T = views[j][1]; d = X[sel] - T[:3, 3]; rr = np.linalg.norm(d, axis=1)
            th = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(T[:3, 3], d.shape), d / rr[:, None]], 1).astype(np.float32)), nthreads=8)["t_hit"].numpy()
            ok = np.abs(th - rr) <= 0.01; sel = sel[ok]
            if not len(sel):
                continue
            Ti = np.linalg.inv(T); Pc = X[sel] @ Ti[:3, :3].T + Ti[:3, 3]
            u = (Pc[:, 0] / Pc[:, 2] * K[0, 0] + K[0, 2] - 0.5).astype(np.float32); v = (Pc[:, 1] / Pc[:, 2] * K[1, 1] + K[1, 2] - 0.5).astype(np.float32)
            col[r, sel] = np.clip(remap(imgs[j], u, v) + 0.5, 0, 255).astype(np.uint8); vis[r, sel] = True
        print("rank", r, "visible", round(float(vis[r].mean()), 4), flush=True)
    return vis, col


def dilate_into(tex, have, iters=4):
    t = tex.astype(np.float32); filled = have.copy()
    for _ in range(iters):
        nb = cv2.dilate(filled.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) & ~filled
        if not nb.any():
            break
        s = cv2.blur(t * filled[..., None], (3, 3)); w = cv2.blur(filled.astype(np.float32), (3, 3))
        t[nb] = s[nb] / np.maximum(w[nb, None], 1e-6); filled |= nb
    return t, filled


def main():
    t0 = time.time(); (OUT / "e2").mkdir(parents=True, exist_ok=True)
    V, F, UV, tex0 = load_glb(BASE_GLB); side = tex0.shape[0]; assert tex0.shape[0] == tex0.shape[1]
    kf, T, K, (W, H), c = cams(); vm = vmask(c, W, H)
    views = [(int(kf[j]), T[j]) for j in range(len(kf)) if j != 0]
    imgs = [cv2.imread(str(DUMP / "img" / f"{k:05d}.png")) for k, _ in views]
    sc = scene(V, F)
    P0, P1, P2 = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]; C = (P0 + P1 + P2) / 3
    N = np.cross(P1 - P0, P2 - P0); N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    fid, bary = raster_uv(UV, F, side); tm = fid >= 0; fi = fid[tm].astype(np.int64); bc = bary[tm]
    X = (bc[:, :1] * V[F[fi, 0]] + bc[:, 1:2] * V[F[fi, 1]] + (1 - bc[:, :1] - bc[:, 1:2]) * V[F[fi, 2]]).astype(np.float64)
    del fid, bary
    print("texels", len(X), "of", side * side, round(time.time() - t0), "s", flush=True)
    info = dict(made=now(), script=__file__, rules=__doc__, inputs=dict(mesh_uv_base=str(BASE_GLB), photos=str(DUMP / "img"), poses=str(DUMP / "cams.npz")),
                atlas=side, texels=int(len(X)), n_views=len(views), arms={})
    old = tex0[tm].astype(np.float32)

    def finish(name, col, seen):
        t = tex0.astype(np.float32).copy(); t[tm] = col
        td, filled = dilate_into(np.where(tm[..., None], t, 0), tm.copy())
        out_t = np.where(tm[..., None], t, np.where(filled[..., None], td, tex0.astype(np.float32)))
        ok, jpg = cv2.imencode(".jpg", np.clip(out_t + 0.5, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 88])
        g = OUT / "e2" / f"tex_121801_{name}.glb"; write_glb(str(g), V.astype(np.float32), UV, F.astype(np.uint32), jpg.tobytes())
        if seen is not None:
            sm = np.zeros((side, side), np.uint8); sm[tm] = np.where(seen, 255, 0); cv2.imwrite(str(OUT / "e2" / f"seen_{name}.png"), sm)
        info["arms"][name] = dict(glb=str(g), seen_share=None if seen is None else round(float(seen.mean()), 4),
                                  mean_abs_change_vs_w9=round(float(np.abs(col - old).mean()), 3))
        print(name, info["arms"][name], round(time.time() - t0), "s", flush=True)

    # exact compo rule (no valid-area mask), top 4
    S4, J4 = rank_views(C, N, views, K, W, H, 4)
    vis, col = sample_ranks(X, fi, S4, J4, views, K, imgs, sc, 4)
    first = np.argmax(vis, 0); seen = vis.any(0); c_ = col[first, np.arange(len(X))].astype(np.float32)
    c_[~seen] = c_[seen].mean(0); finish("Tcx", c_, seen); del vis, col, S4, J4
    # valid-area masked ranking, top 8 (Tc / Tcw from ranks 0-3, Tr from 0-7)
    S8, J8 = rank_views(C, N, views, K, W, H, 8, vm)
    vis, col = sample_ranks(X, fi, S8, J8, views, K, imgs, sc, 8)
    v4 = vis[:4]; first = np.argmax(v4, 0); seen = v4.any(0); c_ = col[first, np.arange(len(X))].astype(np.float32)
    cw = c_.copy(); cw[~seen] = old[~seen]; c_[~seen] = c_[seen].mean(0)
    finish("Tc", c_, seen); finish("Tcw", cw, seen); del c_, cw
    cr = np.zeros((len(X), 3), np.float32); seen8 = np.zeros(len(X), bool)
    for a0 in range(0, len(X), 4_000_000):   # chunked weighted 30 % luminance quantile
        sl = slice(a0, min(a0 + 4_000_000, len(X))); ar = np.arange(sl.stop - sl.start)
        L = luma(col[:, sl].astype(np.float32)); L = np.where(vis[:, sl], L, np.inf)
        wgt = np.where(vis[:, sl], S8[fi[sl]].T, 0).astype(np.float64)
        o = np.argsort(L, 0); cum = np.cumsum(np.take_along_axis(wgt, o, 0), 0); tot = cum[-1]
        q = np.argmax(cum >= 0.3 * np.maximum(tot, 1e-30), 0); pick = o[q, ar]
        cr[sl] = col[pick, ar + sl.start]; seen8[sl] = tot > 0
    cr[~seen8] = old[~seen8]
    nvis = vis.sum(0); info["Tr_visible_views"] = dict(mean=round(float(nvis[seen8].mean()), 3), share_ge3=round(float((nvis >= 3).mean()), 4))
    finish("Tr", cr, seen8)
    info["runtime_s"] = round(time.time() - t0, 1); wjson(OUT / "e2" / "e2bake.json", info); print("done", flush=True)


if __name__ == "__main__":
    main()
