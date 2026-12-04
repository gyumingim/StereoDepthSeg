#!/usr/bin/env python3
"""room1 phase A step 4 (2026-12-04): texture every shell surface as a flat unwrapped image. CPU.
  texels : 5 mm grid (coarser if a side would exceed 4096) inside the surface polygon mask (r1_shell surfaces.npz).
  views  : all dump_ba keyframes EXCEPT ruler_v3/hold_frames.txt (kept out for the render-vs-photo check), BA2 poses.
  a view may colour a texel if: the camera is in front of the plane, the texel projects inside the valid undistorted area, the pixel is NOT
           in any furniture / person mask (sam_furn + sam_extra person, dilated 5 px), and
           - pixel has FFS depth: |Z_ffs - z_texel| <= max(4 cm, 3 % z) (closer = something in front -> occluded, farther = see-through), or
           - no FFS depth: the pixel's SAM planar label is the surface's group (floor / wall+door / ceiling).
  best view per texel = max cos(incidence)^2 / z * sharpness (Laplacian variance of the view / median, clipped 0.5..1.5); colour bilinear.
  never-seen texels: alpha 0 (OUT/tex/s<k>_rgba.png), painted grey-violet in the GLB so they are visible; hole share per surface.
Out: OUT/tex/*, OUT/texture.json, site/room1/shell.glb (unlit, one textured primitive per surface, BA2 world frame like c05pl_tex.glb).
  py.sh r1_texture.py
"""
import json, os, shutil, time
import cv2
import numpy as np
from r1_common import *  # noqa

TAG = os.environ.get("SURF", ""); SFX = "_" + TAG if TAG else ""   # SURF=closed -> surfaces_closed.*, tex_closed/, texture_closed.json
# 2026-12-04 pm: BLEED=1 -> stricter bleed rule (a pixel paints a surface only if (a) FFS depth exists and |Z - plane z| <= 4 cm (fixed) and outside
#   furniture masks dilated 5 px, or (b) no FFS depth AND SAM planar group matches AND outside furniture/person masks dilated 10 px AND no FFS
#   depth > 5 cm in front of the plane within +-4 px). OTAG=v3 -> writes tex<SFX>_<OTAG>/, texture<SFX>_<OTAG>.json, site/room1/shell_<OTAG>.glb
#   (shell.glb untouched).
BLEED = os.environ.get("BLEED", "0") == "1"; OTAG = os.environ.get("OTAG", ""); OSFX = SFX + ("_" + OTAG if OTAG else "")
TOL_A = 0.04; FRONT = 0.05; OBJ_DIL_B = 10
TEX_M = 0.005; MAXSIDE = 4096; HOLE_RGB = (176, 128, 184)
GID = {"floor": 1, "wall": 2, "door": 2, "ceiling": 3}


def load_views(kf, H, W, hold):
    V = {}; t0 = time.time()
    for ci, i in enumerate(kf):
        if int(i) in hold:
            continue
        bgr = cv2.imread(str(DUMP / "img" / f"{i:05d}.png")); g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        Z, mt = ffs_load(i); cls, inst, icls, sc = planar_label(i, H, W)
        grp = np.zeros_like(cls); grp[cls == 1] = 1; grp[(cls == 2) | (cls == 4)] = 2; grp[cls == 3] = 3
        V[ci] = dict(rgb=bgr[..., ::-1].copy(), Z=np.where(mt, Z, 0).astype(np.float32), obj=object_union(i, H, W, dil=5), grp=grp,
                     sharp=float(cv2.Laplacian(g, cv2.CV_64F).var()))
        if BLEED:
            V[ci]["obj10"] = object_union(i, H, W, dil=OBJ_DIL_B)
    med = np.median([v["sharp"] for v in V.values()])
    for v in V.values():
        v["sk"] = float(np.clip(v["sharp"] / med, 0.5, 1.5))
    print(f"views loaded {len(V)} {time.time() - t0:.0f}s", flush=True)
    return V


def bilinear(img, x, y):
    x0 = np.floor(x).astype(np.int64); y0 = np.floor(y).astype(np.int64); fx = (x - x0)[:, None]; fy = (y - y0)[:, None]
    x1 = np.minimum(x0 + 1, img.shape[1] - 1); y1 = np.minimum(y0 + 1, img.shape[0] - 1)
    a = img[y0, x0].astype(np.float32); b = img[y0, x1].astype(np.float32); c = img[y1, x0].astype(np.float32); d = img[y1, x1].astype(np.float32)
    return (a * (1 - fx) * (1 - fy) + b * fx * (1 - fy) + c * (1 - fx) * fy + d * fx * fy)


def texture_surface(k, Sf, typ, V, T, K, W, H, vm):
    m = Sf[f"s{k}_mask"]; t1, t2, p0 = Sf[f"s{k}_frame"]; u0, v0 = Sf[f"s{k}_uv0"]; nn = Sf[f"s{k}_n"]; n, o = nn[:3], nn[3]; cell = float(Sf["cell"])
    f = int(round(cell / TEX_M))
    while max(m.shape) * f > MAXSIDE and f > 1:
        f -= 1
    tex_m = cell / f; Ht, Wt = m.shape[0] * f, m.shape[1] * f
    mt = cv2.resize(m.astype(np.uint8), (Wt, Ht), interpolation=cv2.INTER_NEAREST).astype(bool)
    rr, cc = np.nonzero(mt)
    U = u0 + (cc + 0.5) * tex_m; Vv = v0 + (rr + 0.5) * tex_m
    X = p0 + U[:, None] * t1 + Vv[:, None] * t2
    N = len(X); best = np.zeros(N, np.float32); col = np.zeros((N, 3), np.float32); bview = np.full(N, -1, np.int32); nviews_ok = np.zeros(N, np.uint16)
    g = GID[typ]; used = 0
    sub = np.arange(0, N, max(1, N // 2000))
    for ci, v in V.items():
        Tc = T[ci]; C = Tc[:3, 3]
        if C @ n + o < 0.05:
            continue
        z, x, y = project_f(X[sub], Tc, K)
        if not ((z > 0.1) & (x >= 0) & (x < W - 1) & (y >= 0) & (y < H - 1)).any():
            continue
        z, x, y = project_f(X, Tc, K)
        ok = (z > 0.1) & (z < 8.0) & (x >= 0) & (x < W - 1) & (y >= 0) & (y < H - 1)
        idx = np.nonzero(ok)[0]
        if not len(idx):
            continue
        xi = np.round(x[idx]).astype(np.int64); yi = np.round(y[idx]).astype(np.int64); zz = z[idx]
        good = vm[yi, xi] & ~v["obj"][yi, xi]
        Zp = v["Z"][yi, xi]; has = Zp > 0
        if BLEED:
            # plane depth per (half-res) pixel; FFS depth > 5 cm in front of it = something real in front; dilate +-2 half-res px (+-4 px)
            Zh = v["Z"][::2, ::2]; hh, ww = Zh.shape
            yy, xx = np.mgrid[0:hh, 0:ww]; dcam = np.stack([(2 * xx - K[0, 2]) / K[0, 0], (2 * yy - K[1, 2]) / K[1, 1], np.ones_like(xx, float)], -1)
            den = dcam.reshape(-1, 3) @ (Tc[:3, :3].T @ n); zpl = (-(C @ n + o) / np.where(np.abs(den) > 1e-9, den, -1e-9)).reshape(hh, ww)
            front = (Zh > 0) & (zpl > 0) & (Zh < zpl - FRONT)
            front = cv2.dilate(front.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
            ruleb = (v["grp"][yi, xi] == g) & ~v["obj10"][yi, xi] & ~front[np.minimum(yi // 2, hh - 1), np.minimum(xi // 2, ww - 1)]
            good &= np.where(has, np.abs(Zp - zz) <= TOL_A, ruleb)
        else:
            tol = np.maximum(0.04, 0.03 * zz)
            good &= np.where(has, np.abs(Zp - zz) <= tol, v["grp"][yi, xi] == g)
        idx = idx[good]
        if not len(idx):
            continue
        dvec = X[idx] - C; dist = np.linalg.norm(dvec, axis=1); cosi = np.abs(dvec @ n) / dist
        sc = (cosi ** 2 / z[idx] * v["sk"]).astype(np.float32)
        nviews_ok[idx] += 1
        upd = sc > best[idx]
        if upd.any():
            ii = idx[upd]; best[ii] = sc[upd]; bview[ii] = ci
            col[ii] = bilinear(v["rgb"], x[ii], y[ii])
        used += 1
    seen = bview >= 0
    rgba = np.zeros((Ht, Wt, 4), np.uint8); rgba[rr, cc, :3] = np.clip(col, 0, 255).astype(np.uint8); rgba[rr, cc, 3] = np.where(seen, 255, 0)
    vis = rgba[..., :3].copy(); hole = mt.copy(); hole[rr[seen], cc[seen]] = False; vis[hole] = HOLE_RGB
    stats = dict(id=k, type=typ, texel_mm=round(tex_m * 1000, 2), tex_wh=[Wt, Ht], texels=int(N), seen_share=round(float(seen.mean()), 4),
                 hole_share=round(float(1 - seen.mean()), 4), views_used=used, median_views_per_seen_texel=float(np.median(nviews_ok[seen])) if seen.any() else 0,
                 n_best_views=int(len(np.unique(bview[seen]))))
    return rgba, vis, stats


def write_glb_tex(path, prims):
    """prims: list of (V float32 (n,3), UV float32 (n,2), F uint32 (m,3), jpeg bytes, name). Unlit, double sided."""
    blob = b""; bvs = []; accs = []; meshes = []; mats = []; imgs = []; texs = []; nodes = []

    def addbuf(b, target=None):
        nonlocal blob
        off = len(blob); blob += b + b"\0" * ((-len(b)) % 4)
        bv = {"buffer": 0, "byteOffset": off, "byteLength": len(b)}
        if target:
            bv["target"] = target
        bvs.append(bv); return len(bvs) - 1
    for pi, (V, UV, F, jpg, name) in enumerate(prims):
        V = V.astype(np.float32); UV = UV.astype(np.float32); I = F.astype(np.uint32).ravel()
        a0 = len(accs); accs.append({"bufferView": addbuf(V.tobytes(), 34962), "componentType": 5126, "count": len(V), "type": "VEC3", "min": V.min(0).tolist(), "max": V.max(0).tolist()})
        accs.append({"bufferView": addbuf(UV.tobytes(), 34962), "componentType": 5126, "count": len(UV), "type": "VEC2"})
        accs.append({"bufferView": addbuf(I.tobytes(), 34963), "componentType": 5125, "count": len(I), "type": "SCALAR"})
        imgs.append({"bufferView": addbuf(jpg), "mimeType": "image/jpeg"}); texs.append({"source": pi, "sampler": 0})
        mats.append({"name": name, "pbrMetallicRoughness": {"baseColorTexture": {"index": pi}, "metallicFactor": 0, "roughnessFactor": 1},
                     "extensions": {"KHR_materials_unlit": {}}, "doubleSided": True})
        meshes.append({"name": name, "primitives": [{"attributes": {"POSITION": a0, "TEXCOORD_0": a0 + 1}, "indices": a0 + 2, "material": pi}]})
        nodes.append({"mesh": pi, "name": name})
    j = {"asset": {"version": "2.0", "generator": "room1 r1_texture.py"}, "scene": 0, "scenes": [{"nodes": list(range(len(nodes)))}], "nodes": nodes,
         "meshes": meshes, "materials": mats, "images": imgs, "textures": texs,
         "samplers": [{"magFilter": 9729, "minFilter": 9987, "wrapS": 33071, "wrapT": 33071}], "extensionsUsed": ["KHR_materials_unlit"],
         "buffers": [{"byteLength": len(blob)}], "bufferViews": bvs, "accessors": accs}
    js = json.dumps(j).encode(); js += b" " * ((-len(js)) % 4)
    out = b"glTF" + np.uint32(2).tobytes() + np.uint32(12 + 8 + len(js) + 8 + len(blob)).tobytes()
    out += np.uint32(len(js)).tobytes() + b"JSON" + js + np.uint32(len(blob)).tobytes() + b"BIN\0" + blob
    Path(path).write_bytes(out)


def main():
    t0 = time.time(); Sf = np.load(OUT / f"surfaces{SFX}.npz"); info = json.loads((OUT / f"surfaces{SFX}.json").read_text())
    kf, T, K, W, H, vm = cams(); hold = hold_set(); V = load_views(kf, H, W, hold); t_load = time.time() - t0
    TD = OUT / f"tex{OSFX}"; TD.mkdir(exist_ok=True); prims = []; rows = []
    for r in info["surfaces"]:
        k = r["id"]; t1 = time.time()
        rgba, vis, st = texture_surface(k, Sf, r["type"], {} if r.get("source") == "user hint" else V, T, K, W, H, vm)   # user-hint walls: forced never-seen
        cv2.imwrite(str(TD / f"s{k:02d}_rgba.png"), cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGRA))
        ok, jpg = cv2.imencode(".jpg", vis[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
        cv2.imwrite(str(TD / f"s{k:02d}_vis.jpg"), vis[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
        V3 = Sf[f"s{k}_V"]; V2 = Sf[f"s{k}_V2"]; F = Sf[f"s{k}_F"]; nv, nu = Sf[f"s{k}_mask"].shape
        UV = np.stack([V2[:, 0] / nu, V2[:, 1] / nv], 1)
        if len(F):
            prims.append((V3, UV, F, jpg.tobytes(), f"s{k:02d}_{r['type']}"))
        st.update(area_m2=r["area_m2"], sec=round(time.time() - t1, 1)); rows.append(st); print(st, flush=True)
    (SITE / "room1").mkdir(exist_ok=True)
    if TAG and not OTAG and not (SITE / "room1" / "shell_v0.glb").exists():   # keep the pre-closure shell
        shutil.copy2(SITE / "room1" / "shell.glb", SITE / "room1" / "shell_v0.glb")
    GLB = SITE / "room1" / (f"shell_{OTAG}.glb" if OTAG else "shell.glb")
    write_glb_tex(GLB, prims)
    A = np.array([r["area_m2"] for r in rows]); hs = np.array([r["hole_share"] for r in rows])
    res = dict(made=time.strftime("%F %T"), script=__file__, inputs=[str(OUT / f"surfaces{SFX}.npz"), str(DUMP / "img"), str(FFS), str(SAM_FURN), str(SAM_EXTRA)],
               held_out_views=sorted(hold), n_views_used=len(V), texel_m=TEX_M, area_weighted_hole_share=round(float((A * hs).sum() / A.sum()), 4),
               surfaces=rows, glb=str(GLB), glb_mb=round(GLB.stat().st_size / 1e6, 1), bleed_rule=BLEED,
               load_s=round(t_load, 1), runtime_s=round(time.time() - t0, 1))
    jdump(res, OUT / f"texture{OSFX}.json"); print("DONE hole share (area-weighted)", res["area_weighted_hole_share"], res["glb_mb"], "MB", res["runtime_s"], "s", flush=True)


if __name__ == "__main__":
    main()
