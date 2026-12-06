#!/usr/bin/env python3
"""surface_20261205: MonoSDF mesh -> "observed space" cull + NEURAL colour bake (colour network, not photo re-projection). No training.

cull  MESH.ply OUT_DIR : keep a face if its centroid is seen by >= --min-views keyframes (BA2 dump_ba cams, Kr, 960x540, vm mask,
      0.05 < z < 5 m, keyframe 0 dropped = mis-posed as in gsm_texture3 --drop-views 0) WITH an occlusion test: the face depth must be
      within max(--tol-m, --tol-rel * z) of the mesh z-buffer depth of that keyframe (Embree ray cast of the uncut mesh through the pixel).
      Then drop connected pieces with area < --min-area m^2. Per face also stores the keyframe that sees it most frontally (best view).
      Writes OUT_DIR/cull.ply, cull_best.npy, cull.json (faces kept, open boundary edges after welding).
bake  OUT_DIR CONF CKPT DATA_SCAN_DIR [--no-snap] : xatlas UV (same as gsm_texture3 v2 chain: chunk 0.75 m, resolution 8192, padding 4, cap 7168 INTER_AREA),
      per texel surface point -> 1 Newton snap onto the SDF zero level -> colour network rgb(x, grad, view dir, feature, code) with
      view dir = unit ray from the face's best keyframe centre to the point, code = MEAN of the per-image appearance embeddings of keyframes
      1..493 (fixed for all texels). --no-snap: skip the Newton snap, query colour at the mesh point itself (for meshes moved off the
      SDF surface, e.g. OpenMVS RefineMesh). Gutters dilated 8 px. Writes OUT_DIR/neuraltex.glb (+ neuralvc.glb vertex colours, same rule per vertex).
render OUT_DIR CAMJSON OUT.png : headless check render (Embree ray cast, unlit atlas lookup) from a neural_view camera json (cam_world, R_c2w, K, 960x480).
Run with cwd = monosdf/code (bake)."""
import json, struct, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "mvsa")); sys.path.insert(0, str(HERE.parent / "gsmap"))


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def edges_open(F):
    E = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    _, c = np.unique(E, axis=0, return_counts=True)
    return int((c == 1).sum())


def cull(mesh, out, min_views=2, tol_m=0.03, tol_rel=0.02, min_area=0.05):
    import open3d as o3d
    from m_common import cams
    t0 = time.time(); out = Path(out); out.mkdir(parents=True, exist_ok=True)
    m = o3d.io.read_triangle_mesh(mesh); m.merge_close_vertices(1e-6); m.remove_degenerate_triangles(); m.remove_unreferenced_vertices()
    V = np.asarray(m.vertices).astype(np.float64); F = np.asarray(m.triangles).astype(np.int64); C = V[F].mean(1); nF = len(F)
    Nf = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); area = 0.5 * np.linalg.norm(Nf, axis=1); Nf /= np.maximum(2 * area, 1e-12)[:, None]
    kf, T, K, W, H, vm = cams()
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    ys, xs = np.mgrid[0:H, 0:W]; d_cam = np.stack([(xs - K[0, 2]) / K[0, 0], (ys - K[1, 2]) / K[1, 1], np.ones_like(xs, float)], -1).reshape(-1, 3)
    cnt = np.zeros(nF, np.int32); best = np.full(nF, -1, np.int32); bcos = np.full(nF, -2.0); log("cull: faces", nF, "views", len(kf) - 1)
    for ci in range(1, len(kf)):
        R, t = T[ci][:3, :3], T[ci][:3, 3]
        rays = np.concatenate([np.broadcast_to(t, d_cam.shape), d_cam @ R.T], 1).astype(np.float32)
        zb = sc.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy().reshape(H, W)   # direction has camera z = 1 -> t_hit = depth z
        Pc = (C - t) @ R; z = Pc[:, 2]; ok = (z > 0.05) & (z < 5.0); zz = np.where(ok, z, 1)
        u = np.round(Pc[:, 0] / zz * K[0, 0] + K[0, 2]).astype(int); v = np.round(Pc[:, 1] / zz * K[1, 1] + K[1, 2]).astype(int)
        ok &= (u >= 0) & (u < W) & (v >= 0) & (v < H); idx = np.where(ok)[0]; idx = idx[vm[v[idx], u[idx]]]
        zr = zb[v[idx], u[idx]]; idx = idx[np.abs(z[idx] - zr) < np.maximum(tol_m, tol_rel * z[idx])]
        cnt[idx] += 1
        vd = t - C[idx]; cs = np.abs((vd * Nf[idx]).sum(1)) / np.linalg.norm(vd, axis=1); b = cs > bcos[idx]; bcos[idx[b]] = cs[b]; best[idx[b]] = ci
        if ci % 50 == 0:
            log(f"cull view {ci}/{len(kf) - 1} {time.time() - t0:.0f}s")
    keep = cnt >= min_views; n_vis = int(keep.sum())
    m.remove_triangles_by_mask(~keep); m.remove_unreferenced_vertices(); bestk = best[keep]; ak = area[keep]
    cl, _, _ = m.cluster_connected_triangles(); cl = np.asarray(cl); ca = np.bincount(cl, weights=ak); small = ca[cl] < min_area
    m.remove_triangles_by_mask(small); m.remove_unreferenced_vertices(); bestk = bestk[~small]
    m.merge_close_vertices(1e-6); Fk = np.asarray(m.triangles).astype(np.int64)
    o3d.io.write_triangle_mesh(str(out / "cull.ply"), m, write_vertex_normals=False, write_vertex_colors=False); np.save(out / "cull_best.npy", bestk)
    info = dict(made=time.strftime("%F %T"), script=__file__, mesh_in=mesh, faces_in=nF, min_views=min_views, tol_m=tol_m, tol_rel=tol_rel, min_area_m2=min_area,
                depth_ref="mesh z-buffer of the input (uncut) mesh, Embree ray cast per keyframe pixel", cams="gsmap_20261125_121801_v2/ba_partners2/run/dump_ba/cams.npz (kf 0 dropped)",
                faces_seen_ge_min=n_vis, pieces_dropped=int((ca < min_area).sum()), faces_small_dropped=int(small.sum()), faces_kept=len(Fk),
                kept_pct=round(100 * len(Fk) / nF, 2), area_kept_m2=round(float(ak[~small].sum()), 2), open_edges=edges_open(Fk), runtime_s=round(time.time() - t0, 1))
    (out / "cull.json").write_text(json.dumps(info, indent=1)); log("cull", json.dumps(info))


def load_model(conf_p, ckpt):
    import os, torch
    sys.path.insert(0, os.getcwd())
    from pyhocon import ConfigFactory
    import utils.general as utils
    conf = ConfigFactory.parse_file(conf_p); model = utils.get_class(conf.get_string("train.model_class"))(conf=conf.get_config("model")).cuda().eval()
    sd = torch.load(ckpt, map_location="cuda", weights_only=False)["model_state_dict"]; model.load_state_dict({k[7:] if k.startswith("module.") else k: v for k, v in sd.items()})
    for p in model.parameters():
        p.requires_grad_(False)
    return model


def neural_rgb(model, Xw, Cw, cen, r, code, chunk=131072, snap=True):
    """Xw world surface points, Cw world viewer centres (per point) -> rgb (n,3) float 0..1, snapped points, sdf after snap."""
    import torch
    out = np.zeros((len(Xw), 3), np.float32); dsn = np.zeros(len(Xw), np.float32)
    imp, ren = model.implicit_network, model.rendering_network
    for s in range(0, len(Xw), chunk):
        x = torch.from_numpy(((Xw[s:s + chunk] - cen) / r).astype(np.float32)).cuda(); cw = torch.from_numpy(((Cw[s:s + chunk] - cen) / r).astype(np.float32)).cuda()
        for it in range(2):
            with torch.enable_grad():
                x = x.detach().requires_grad_(True); o = imp(x); sdf = o[:, :1]
                g = torch.autograd.grad(sdf.sum(), x)[0]
            x = x.detach(); g = g.detach(); sdf = sdf.detach(); feat = o[:, 1:].detach()
            if it == 0 and snap:   # one Newton step onto the zero level (clamped to 1 cm world); snap=False: query at the mesh point itself
                st = (sdf * g / (g * g).sum(1, keepdim=True).clamp_min(1e-12)).clamp(-0.01 / r, 0.01 / r); x = x - st
        dirs = x - cw; dirs = dirs / dirs.norm(dim=1, keepdim=True).clamp_min(1e-9)
        rgb = ren(x, g, dirs, feat, None) if code is None else _ren(ren, x, g, dirs, feat, code)
        out[s:s + chunk] = rgb.cpu().numpy(); dsn[s:s + chunk] = (sdf[:, 0] * r).cpu().numpy()
    return out, dsn


def _ren(ren, x, g, dirs, feat, code):
    import torch
    vd = ren.embedview_fn(dirs) if ren.embedview_fn is not None else dirs
    h = torch.cat([x, vd, g, feat, code.expand(len(x), -1)], -1)
    for l in range(ren.num_layers - 1):
        h = getattr(ren, "lin" + str(l))(h)
        if l < ren.num_layers - 2:
            h = ren.relu(h)
    return ren.sigmoid(h)


def write_vc_glb(path, V, F, C):
    V = V.astype(np.float32); F = F.astype(np.uint32).ravel(); C = (np.clip(C, 0, 1) * 255).astype(np.uint8)
    C4 = np.concatenate([C, np.full((len(C), 1), 255, np.uint8)], 1)
    bufs = [V.tobytes(), C4.tobytes(), F.tobytes()]; offs, blob = [], b""
    for b in bufs:
        offs.append(len(blob)); blob += b + b"\0" * ((-len(b)) % 4)
    j = {"asset": {"version": "2.0", "generator": "s_monosdf_bake.py"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
         "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "COLOR_0": 1}, "indices": 2, "material": 0}]}],
         "materials": [{"pbrMetallicRoughness": {"metallicFactor": 0.0, "roughnessFactor": 1.0}, "doubleSided": True, "extensions": {"KHR_materials_unlit": {}}}],
         "extensionsUsed": ["KHR_materials_unlit"], "buffers": [{"byteLength": len(blob)}],
         "bufferViews": [{"buffer": 0, "byteOffset": offs[0], "byteLength": len(bufs[0]), "target": 34962},
                         {"buffer": 0, "byteOffset": offs[1], "byteLength": len(bufs[1]), "target": 34962},
                         {"buffer": 0, "byteOffset": offs[2], "byteLength": len(bufs[2]), "target": 34963}],
         "accessors": [{"bufferView": 0, "componentType": 5126, "count": len(V), "type": "VEC3", "min": V.min(0).tolist(), "max": V.max(0).tolist()},
                       {"bufferView": 1, "componentType": 5121, "normalized": True, "count": len(C4), "type": "VEC4"},
                       {"bufferView": 2, "componentType": 5125, "count": len(F), "type": "SCALAR"}]}
    js = json.dumps(j).encode(); js += b" " * ((-len(js)) % 4)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(blob))); f.write(struct.pack("<II", len(js), 0x4E4F534A)); f.write(js)
        f.write(struct.pack("<II", len(blob), 0x004E4942)); f.write(blob)


def bake(out, conf_p, ckpt, data, atlas=8192, cap=7168, chunk_m=0.75, snap=True):
    import cv2, torch, xatlas, open3d as o3d
    from m_common import cams
    from gsm_texture import write_glb
    t0 = time.time(); tm = {}; out = Path(out)
    m = o3d.io.read_triangle_mesh(str(out / "cull.ply")); V = np.asarray(m.vertices).astype(np.float64); F = np.asarray(m.triangles).astype(np.int64)
    best = np.load(out / "cull_best.npy"); nf = len(F); assert len(best) == nf
    kf, T, K, W, H, vm = cams(); camC = T[:, :3, 3]
    meta = json.loads((Path(data) / "meta.json").read_text()); cen = np.array(meta["centre"]); r = float(meta["r"])
    model = load_model(conf_p, ckpt); emb = model.rendering_network.embeddings.detach()
    code = emb[1:len(kf)].mean(0, keepdim=True)
    code_info = dict(choice="mean of keyframes 1..%d embeddings" % (len(kf) - 1), norm_mean=float(code.norm()), norm_kf_mean=float(emb[1:len(kf)].norm(dim=1).mean()),
                     norm_kf0=float(emb[0].norm()))
    # sdf sign at camera centres (free space side) -- sanity
    with torch.no_grad():
        sc_ = model.implicit_network(torch.from_numpy(((camC - cen) / r).astype(np.float32)).cuda())[:, 0].cpu().numpy()
    log("bake: faces", nf, "sdf>0 at cam centres", float((sc_ > 0).mean()), code_info)
    # xatlas per chunk (as gsm_texture3 --chunk 0.75)
    cen_ = V[F].mean(1); ck = np.floor(cen_ / chunk_m).astype(np.int64); _, cid = np.unique(ck, axis=0, return_inverse=True); cid = cid.ravel()
    perm = np.argsort(cid, kind="stable"); F = F[perm]; best = best[perm]; cid = cid[perm]
    bounds = np.flatnonzero(np.diff(np.r_[-1, cid, cid.max() + 1])); atl = xatlas.Atlas(); chunks = []
    for b0, b1 in zip(bounds[:-1], bounds[1:]):
        Fc = F[b0:b1]; uv_, inv_ = np.unique(Fc.ravel(), return_inverse=True); atl.add_mesh(V[uv_].astype(np.float32), inv_.reshape(-1, 3).astype(np.uint32)); chunks.append(uv_)
    co = xatlas.ChartOptions(); po = xatlas.PackOptions(); po.resolution = atlas; po.padding = 4; po.bilinear = True; atl.generate(co, po)
    Vout, Fis, UVs, off = [], [], [], 0
    for k_, uv_ in enumerate(chunks):
        vm_, Fi_, UV_ = atl[k_]; Vout.append(V[uv_[vm_]]); Fis.append(Fi_.astype(np.int64) + off); UVs.append(UV_); off += len(vm_)
    Vout = np.concatenate(Vout); Fi = np.concatenate(Fis); UV = np.concatenate(UVs); A, Ah = atl.width, atl.height
    tm["xatlas"] = round(time.time() - t0, 1); log("xatlas", A, Ah, tm)
    # rasterise in UV space (same as gsm_texture3)
    UVp = UV * np.array([A, Ah]); T2 = UVp[Fi]
    texf = np.full((Ah, A), -1, np.int32); texb = np.zeros((Ah, A, 2), np.float32)
    x0 = np.floor(T2[:, :, 0].min(1)).astype(int); x1 = np.ceil(T2[:, :, 0].max(1)).astype(int); y0 = np.floor(T2[:, :, 1].min(1)).astype(int); y1 = np.ceil(T2[:, :, 1].max(1)).astype(int)
    bw, bh = x1 - x0 + 1, y1 - y0 + 1
    for s0 in range(0, nf, 20000):
        ids = np.arange(s0, min(nf, s0 + 20000)); cnt = bw[ids] * bh[ids]
        rep = np.repeat(ids, cnt); off = np.arange(cnt.sum()) - np.repeat(np.cumsum(cnt) - cnt, cnt)
        px = x0[rep] + off % bw[rep]; py = y0[rep] + off // bw[rep]
        ok = (px >= 0) & (px < A) & (py >= 0) & (py < Ah); rep, px, py = rep[ok], px[ok], py[ok]
        p = np.stack([px + 0.5, py + 0.5], 1); t_ = T2[rep]
        v0, v1, v2 = t_[:, 1] - t_[:, 0], t_[:, 2] - t_[:, 0], p - t_[:, 0]
        d00 = (v0 * v0).sum(1); d01 = (v0 * v1).sum(1); d11 = (v1 * v1).sum(1); d20 = (v2 * v0).sum(1); d21 = (v2 * v1).sum(1)
        den = d00 * d11 - d01 * d01; den = np.where(np.abs(den) < 1e-12, 1e-12, den)
        b1 = (d11 * d20 - d01 * d21) / den; b2 = (d00 * d21 - d01 * d20) / den; b0 = 1 - b1 - b2
        ins = (b0 >= -0.02) & (b1 >= -0.02) & (b2 >= -0.02)
        texf[py[ins], px[ins]] = rep[ins]; texb[py[ins], px[ins]] = np.stack([b1[ins], b2[ins]], 1)
    tm["raster"] = round(time.time() - t0, 1)
    yy, xx = np.nonzero(texf >= 0); ff = texf[yy, xx]; b1 = texb[yy, xx, 0].astype(np.float64); b2 = texb[yy, xx, 1].astype(np.float64); b0 = 1 - b1 - b2
    tri = F[ff]; X = b0[:, None] * V[tri[:, 0]] + b1[:, None] * V[tri[:, 1]] + b2[:, None] * V[tri[:, 2]]
    log("texels", len(ff), "of", A * Ah, tm)
    torch.cuda.reset_peak_memory_stats(); col = np.zeros((len(ff), 3), np.float32); dsn = np.zeros(len(ff), np.float32); S = 4_000_000
    for s in range(0, len(ff), S):
        c_, d_ = neural_rgb(model, X[s:s + S], camC[best[ff[s:s + S]]], cen, r, code, snap=snap); col[s:s + S] = c_; dsn[s:s + S] = d_
        log(f"texels {s + len(c_)}/{len(ff)} {time.time() - t0:.0f}s maxmem {torch.cuda.max_memory_allocated() / 1e9:.2f} GB")
    tm["neural"] = round(time.time() - t0, 1)
    tex = np.zeros((Ah, A, 3), np.uint8); tex[yy, xx] = (np.clip(col, 0, 1) * 255 + 0.5).astype(np.uint8)[:, ::-1]
    filled = texf >= 0
    for _ in range(8):
        d = cv2.dilate(tex, np.ones((3, 3), np.uint8)); dm = cv2.dilate(filled.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        new = dm & ~filled; tex[new] = d[new]; filled |= new
    tex_full = tex
    if cap and max(A, Ah) > cap:
        tex = cv2.resize(tex, (cap, cap), interpolation=cv2.INTER_AREA)
    ok_, jpg = cv2.imencode(".jpg", tex, [cv2.IMWRITE_JPEG_QUALITY, 92]); write_glb(str(out / "neuraltex.glb"), Vout, UV, Fi, jpg.tobytes())
    cv2.imwrite(str(out / "neuraltex_atlas_preview.jpg"), cv2.resize(tex, (2048, 2048), interpolation=cv2.INTER_AREA))
    np.savez_compressed(out / "neuraltex_mesh.npz", V=Vout.astype(np.float32), UV=UV.astype(np.float32), F=Fi.astype(np.int32)); cv2.imwrite(str(out / "neuraltex_atlas.png"), tex)
    # % near-black faces at UV centroid (final atlas)
    ct = UV[Fi].mean(1); h_, w_ = tex.shape[:2]
    px = np.clip((ct[:, 0] * w_).astype(int), 0, w_ - 1); py = np.clip((ct[:, 1] * h_).astype(int), 0, h_ - 1)
    black = float((tex[py, px].astype(int).sum(1) < 40).mean() * 100)
    tm["atlas"] = round(time.time() - t0, 1)
    # vertex-colour variant: per vertex, best view of any face using it
    vb = np.zeros(len(V), np.int64); vb[F.ravel()] = np.repeat(best, 3)
    vc, _ = neural_rgb(model, V, camC[vb], cen, r, code, snap=snap); write_vc_glb(str(out / "neuralvc.glb"), V, F, vc)
    tm["vc"] = round(time.time() - t0, 1)
    info = dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, ckpt=ckpt, conf=conf_p, mesh=str(out / "cull.ply"), faces=nf, atlas_baked=[A, Ah], cap=cap,
                texels=int(len(ff)), snap=snap, appearance=code_info, view_dir="unit ray from the face's best (most frontal, occlusion-checked) keyframe centre to the point",
                sdf_pos_at_cams=float((sc_ > 0).mean()), snap_resid_m_p50_p99_or_sdf_at_mesh_if_no_snap=[float(np.percentile(np.abs(dsn), 50)), float(np.percentile(np.abs(dsn), 99))],
                black_pct_uv_centroid=round(black, 2), glb_mb=round((out / "neuraltex.glb").stat().st_size / 2 ** 20, 2), vc_glb_mb=round((out / "neuralvc.glb").stat().st_size / 2 ** 20, 2),
                maxmem_GB=round(torch.cuda.max_memory_allocated() / 1e9, 2), times_s=tm, total_s=round(time.time() - t0, 1))
    (out / "bake.json").write_text(json.dumps(info, indent=1)); log("bake", json.dumps({k: v for k, v in info.items() if k != "rule"}))


def render(out, camjson, png):
    import cv2, open3d as o3d
    out = Path(out); z = np.load(out / "neuraltex_mesh.npz"); V, UV, F = z["V"], z["UV"], z["F"]; tex = cv2.imread(str(out / "neuraltex_atlas.png"))
    cj = json.loads(Path(camjson).read_text()); Cw = np.array(cj["cam_world"]); R = np.array(cj["R_c2w"]); K = np.array(cj["K"]); W, H = 960, 480
    sc = o3d.t.geometry.RaycastingScene(); tm = o3d.t.geometry.TriangleMesh(); tm.vertex.positions = o3d.core.Tensor(V); tm.triangle.indices = o3d.core.Tensor(F); sc.add_triangles(tm)
    ys, xs = np.mgrid[0:H, 0:W]; d = np.stack([(xs + 0.5 - K[0, 2]) / K[0, 0], (ys + 0.5 - K[1, 2]) / K[1, 1], np.ones_like(xs, float)], -1).reshape(-1, 3) @ R.T
    rays = np.concatenate([np.broadcast_to(Cw, d.shape), d], 1).astype(np.float32); h = sc.cast_rays(o3d.core.Tensor(rays))
    pid = h["primitive_ids"].numpy().astype(np.int64); buv = h["primitive_uvs"].numpy(); hit = np.isfinite(h["t_hit"].numpy())
    img = np.full((H * W, 3), (36, 32, 32), np.uint8); p = pid[hit]; u, v = buv[hit, 0], buv[hit, 1]
    t = (1 - u - v)[:, None] * UV[F[p, 0]] + u[:, None] * UV[F[p, 1]] + v[:, None] * UV[F[p, 2]]; hh, ww = tex.shape[:2]
    mx = (t[:, 0] * ww - 0.5).astype(np.float32); my = (t[:, 1] * hh - 0.5).astype(np.float32); pad = (-len(mx)) % 4096
    img[hit] = cv2.remap(tex, np.pad(mx, (0, pad)).reshape(-1, 4096), np.pad(my, (0, pad)).reshape(-1, 4096), cv2.INTER_LINEAR).reshape(-1, 3)[:len(mx)]
    cv2.imwrite(png, img.reshape(H, W, 3)); log("render", png, "hit %", round(100 * hit.mean(), 1))


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "cull":
        cull(sys.argv[2], sys.argv[3])
    elif cmd == "bake":
        bake(*sys.argv[2:6], snap="--no-snap" not in sys.argv)
    elif cmd == "render":
        render(*sys.argv[2:5])
