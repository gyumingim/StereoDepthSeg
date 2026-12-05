#!/usr/bin/env python3
"""surface_20261205 task D: merge the per-mesh plane_v1 metrics (run_D_metrics.sh) into one table + floor-hole top-down picture + photo similarity.
  table  OUT_DIR NAME[,NAME..]           : metrics/<name>_{holes,flatarea,meshflat}.json -> OUT/table.json (per mesh: per plane + sums over
                                           walls (ids 2-5)); 'holes' area = 10 cm cells within 5 cm of the c05pl plane (inside its extent).
  floor  OUT.png NAME=MESH.ply ...       : top view of the floor plane (c05pl plane 0, extent): 3 M area samples per mesh (rng 0), 2 cm cells with a
                                           sample within 5 cm of the floor = mesh colour; floor SUPPORT cells (10 cm, >= 3 lifted FFS/BA floor
                                           points, as in m_mesh.holes) without any such sample = red (= hole where the floor was observed); other = white.
  photo  OUT.json NAME=MESH.glb ...      : textured GLB rendered at 13 keyframes (every 41st of 494, BA2 pose, Kr) by ray casting (open3d
                                           RaycastingScene, barycentric UV, bilinear atlas lookup) vs the keyframe photo: PSNR / SSIM (gray) on pixels
                                           hit by the mesh & inside vm, plus hit share. NOT held out (every mesh and texture used all keyframes).
"""
import json, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent; S = HERE.parent
sys.path.insert(0, str(S / "mvsa")); sys.path.insert(0, str(S / "realism")); sys.path.insert(0, str(S)); sys.path.insert(0, str(S / "gsplat"))
from m_common import PL, cams, rgb, jdump  # noqa
MET = S / "runs/surface_20261205/metrics"
PIDS = ["0_floor", "1_ceiling", "2_wall", "3_wall", "4_wall", "5_wall"]


def table(outd, names):
    outd = Path(outd); outd.mkdir(parents=True, exist_ok=True); res = {}
    for n in names:
        h = json.loads((MET / f"{n}_holes.json").read_text())["res"]; h = list(h.values())[0]
        fa = list(json.loads((MET / f"{n}_flatarea.json").read_text())["res"].values())[0]
        mf = list(json.loads((MET / f"{n}_meshflat.json").read_text())["res"].values())[0]
        r = dict(tri=h["tri"], boundary_edge_m=h["boundary_edge_m"], total_area_m2=fa["total_area_m2"], planes={})
        for p in PIDS:
            hp = h["planes"].get(p); fp = fa["planes"].get(p); mp = mf["planes"].get(p)
            r["planes"][p] = dict(area5cm_m2=hp and hp["area_m2"], support_covered=hp and hp["support_covered"],
                                  area1cm_c05pl_m2=fp and fp["area_1cm_m2"], median_cm_c05pl=fp and fp["median_cm"],
                                  area1cm_own_m2=mp and mp["area_1cm_m2"], median_cm_own=mp and mp["median_cm"],
                                  offset_cm=mp and mp["offset_vs_c05pl_cm"], angle_deg=mp and mp["angle_deg"])
        w = [r["planes"][p] for p in PIDS[2:]]
        r["walls"] = dict(area5cm_m2=round(sum(x["area5cm_m2"] or 0 for x in w), 2), area1cm_own_m2=round(sum(x["area1cm_own_m2"] or 0 for x in w), 2),
                          area1cm_c05pl_m2=round(sum(x["area1cm_c05pl_m2"] or 0 for x in w), 2),
                          median_cm_own_mean=round(float(np.mean([x["median_cm_own"] for x in w if x["median_cm_own"] is not None])), 3))
        res[n] = r
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, res=res), outd / "table.json"); print(json.dumps(res, indent=0)[:3000])


def floor(outp, items):
    import open3d as o3d, cv2
    import r_c05pl_planes as P
    from PIL import Image, ImageDraw, ImageFont
    PLN = json.loads((PL / "planes_full.json").read_text()); p = [q for q in PLN["planes"] if q["id"] == 0][0]
    n = np.array(p["n"]); o = p["o"]; e = p["ext"]; t1 = np.array(e["t1"]); t2 = np.array(e["t2"])
    D, _ = P.lift(); Q = D["P"].astype(np.float64)[D["cls"] == 1]; Q = Q[np.abs(Q @ n + o) < P.TOL]
    k, cnt = np.unique(np.stack([np.floor(Q @ t1 / 0.1), np.floor(Q @ t2 / 0.1)], 1).astype(np.int64), axis=0, return_counts=True); sup = k[cnt >= 3]
    c = 0.02; u0, u1 = e["u"]; v0, v1 = e["v"]; Wc = int(np.ceil((u1 - u0) / c)); Hc = int(np.ceil((v1 - v0) / c))
    supm = np.zeros((Hc, Wc), bool)
    for a, b in sup:
        ua = int((a * 0.1 - u0) / c); va = int((b * 0.1 - v0) / c); supm[max(va, 0):max(va + 5, 0), max(ua, 0):max(ua + 5, 0)] = True
    f1 = ImageFont.truetype("/mnt/c/Windows/Fonts/malgun.ttf", 22); tiles = []; stats = {}
    for name, mp in items:
        m = o3d.io.read_triangle_mesh(mp); V = np.asarray(m.vertices); F = np.asarray(m.triangles); rng = np.random.default_rng(0); N = 3_000_000
        A = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
        f = rng.choice(len(F), N, p=A / A.sum()); r1 = np.sqrt(rng.random(N)); r2 = rng.random(N)
        X = V[F[f, 0]] * (1 - r1)[:, None] + V[F[f, 1]] * (r1 * (1 - r2))[:, None] + V[F[f, 2]] * (r1 * r2)[:, None]
        d = X @ n + o; u = X @ t1; v = X @ t2; s = (np.abs(d) < 0.05) & (u >= u0) & (u < u1) & (v >= v0) & (v < v1)
        occ = np.zeros((Hc, Wc), bool); occ[((v[s] - v0) / c).astype(int).clip(0, Hc - 1), ((u[s] - u0) / c).astype(int).clip(0, Wc - 1)] = True
        img = np.full((Hc, Wc, 3), 255, np.uint8); img[supm & ~occ] = (220, 40, 40); img[occ] = (90, 120, 160)
        hole = float((supm & ~occ).sum() / max(supm.sum(), 1)); stats[name] = dict(floor_support_hole_share_2cm=round(hole, 4))
        im = Image.fromarray(img).resize((Wc * 2, Hc * 2), Image.NEAREST); can = Image.new("RGB", (im.width, im.height + 34), (255, 255, 255))
        can.paste(im, (0, 34)); ImageDraw.Draw(can).text((6, 4), f"{name}  바닥 구멍 {hole * 100:.1f}%", font=f1, fill=(0, 0, 0)); tiles.append(can)
        print(name, hole, flush=True)
    cols = 3; rows = (len(tiles) + cols - 1) // cols; tw, th = tiles[0].size
    out = Image.new("RGB", (tw * cols, th * rows), (255, 255, 255))
    for i, t in enumerate(tiles):
        out.paste(t, ((i % cols) * tw, (i // cols) * th))
    out.save(outp); jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=floor.__doc__ or __doc__, stats=stats, cell_m=c), Path(outp).with_suffix(".json"))


def photo(outj, items):
    import open3d as o3d, trimesh, cv2
    from skimage.metrics import structural_similarity
    kf, T, K, W, H, vm = cams(); sel = list(range(0, len(kf), 41)); res = {}
    ys, xs = np.mgrid[0:H, 0:W]; dirs_c = np.stack([(xs - K[0, 2]) / K[0, 0], (ys - K[1, 2]) / K[1, 1], np.ones_like(xs, float)], -1).reshape(-1, 3)
    for name, gp in items:
        sc = trimesh.load(gp, force="mesh", process=False); V = np.asarray(sc.vertices, np.float32); F = np.asarray(sc.faces, np.int32)
        UV = np.asarray(sc.visual.uv, np.float32); tex = np.asarray(sc.visual.material.baseColorTexture.convert("RGB"), np.float32)
        th, tw = tex.shape[:2]; rs = o3d.t.geometry.RaycastingScene(); rs.add_triangles(o3d.core.Tensor(V), o3d.core.Tensor(F.astype(np.uint32))); per = []
        for ci in sel:
            Tc = T[ci]; d = dirs_c @ Tc[:3, :3].T; d /= np.linalg.norm(d, axis=1, keepdims=True)
            rays = np.concatenate([np.repeat(Tc[:3, 3][None], len(d), 0), d], 1).astype(np.float32)
            hit = rs.cast_rays(o3d.core.Tensor(rays)); tid = hit["primitive_ids"].numpy(); bu = hit["primitive_uvs"].numpy(); ok = np.isfinite(hit["t_hit"].numpy())
            tri = F[tid[ok]]; b1, b2 = bu[ok, 0], bu[ok, 1]; uv = UV[tri[:, 0]] * (1 - b1 - b2)[:, None] + UV[tri[:, 1]] * b1[:, None] + UV[tri[:, 2]] * b2[:, None]
            px = uv[:, 0] * tw - 0.5; py = (1 - uv[:, 1]) * th - 0.5   # glTF: v = 0 at the top of the image -> trimesh flips; handled below
            px = np.clip(px, 0, tw - 1.001); py = np.clip(py, 0, th - 1.001); x0 = px.astype(int); y0 = py.astype(int); fx = (px - x0)[:, None]; fy = (py - y0)[:, None]
            col = (tex[y0, x0] * (1 - fx) * (1 - fy) + tex[y0, x0 + 1] * fx * (1 - fy) + tex[y0 + 1, x0] * (1 - fx) * fy + tex[y0 + 1, x0 + 1] * fx * fy)
            img = np.zeros((H * W, 3), np.float32); img[ok] = col; img = img.reshape(H, W, 3); m = ok.reshape(H, W) & vm
            gt = rgb(int(kf[ci])).astype(np.float32); mse = float(np.mean((img[m] - gt[m]) ** 2)); psnr = 10 * np.log10(255 ** 2 / max(mse, 1e-6))
            g1 = cv2.cvtColor(img.astype(np.uint8), cv2.COLOR_RGB2GRAY); g2 = cv2.cvtColor(gt.astype(np.uint8), cv2.COLOR_RGB2GRAY)
            _, smap = structural_similarity(g1, g2, full=True, data_range=255); per.append(dict(kf=int(kf[ci]), psnr=round(psnr, 2), ssim=round(float(smap[m].mean()), 4), hit=round(float(m.mean() / vm.mean()), 4)))
            if ci == sel[3]:
                cv2.imwrite(str(Path(outj).parent / f"photo_{name}_{int(kf[ci]):05d}.jpg"), cv2.cvtColor(np.hstack([gt, img]).astype(np.uint8), cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 85])
        res[name] = dict(psnr_mean=round(float(np.mean([p["psnr"] for p in per])), 2), ssim_mean=round(float(np.mean([p["ssim"] for p in per])), 4),
                         hit_mean=round(float(np.mean([p["hit"] for p in per])), 4), per=per)
        print(name, res[name]["psnr_mean"], res[name]["ssim_mean"], res[name]["hit_mean"], flush=True)
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=photo.__doc__ or __doc__, kf_sel=[int(kf[c]) for c in sel], res=res), outj)


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "table":
        table(a[1], a[2].split(","))
    elif a[0] == "floor":
        floor(a[1], [x.split("=", 1) for x in a[2:]])
    elif a[0] == "photo":
        photo(a[1], [x.split("=", 1) for x in a[2:]])
