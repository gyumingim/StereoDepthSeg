#!/usr/bin/env python3
"""realism_20261129 c17 - N3 close-up duel: textured FFS mesh vs splat at 30-60 cm (gate: runs/realism_20261129/c17/GATE.md).
Builds the material only; the blind judging is done later by an independent agent (never by this script / its builder).

1 poses (CPU, saved to OUT/poses.npz BEFORE any render; an existing poses.npz is reused unchanged):
  12 anchors = keyframes evenly spaced along the path (cams() order by frame index, linspace over 0..n-1). From the anchor camera centre a
  ray along the view axis is cast to ruler_v2/ffs_mesh.ply; if no hit within 2 m the view axis is yawed +60 then -60 deg about the floor
  normal (ba2 world y). If none of the three hits, the next keyframe along the path is tried (recorded as fallback). Camera centre =
  hit + d * n (n = face normal turned toward the anchor, d ~ U(0.30, 0.60), rng 20261130; if the normal ray is blocked earlier, d is cut
  to 0.8 x the free length, floor 0.30, recorded), looking along -n; image x axis = world down x view (anchor x axis if the view is
  near vertical). K, size = ruler (ruler_v2/side_poses.npz K = cams() Kr, 960x540).
2 mesh render (CPU): open3d raycast of ffsonly_ba2/b/tex_121801_ffsonly2.glb + barycentric bilinear texture lookup; no hit = black.
3 splat render (GPU): r_v2.Map(base_s0) with R_NO_ISP=1 (what the viewer shows: the export does not bake the ISP); alpha-composited on black.
4 duel: 12 real pairs (mesh vs splat, left/right random per pair) + 2 controls (identical image twice; one image vs a blurred copy,
  Gaussian sigma 3 px), presented in random order as duel/pair_NN.jpg (A = left, B = right) + duel/sheet.jpg + duel/duel_pairs.json
  (public). Hidden key (which side is which, control kinds, expected control answers): OUT/duel_key.json - never give it to the judge.
Rule (applied later by the judge step): >= 9/12 "mesh better" -> "mesh up close" becomes a viewer candidate; a wrongly judged control voids.
  python r_c17_closeup.py OUTDIR [--mesh-only] [--n-render N]
"""
import json, os, sys, time
from pathlib import Path

os.environ.setdefault("R_NO_ISP", "1")
import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
SC3 = HERE.parent
RV = SC3 / "runs/realism_20261129/ruler_v2"
GLB = SC3 / "runs/gsmap_20261125_121801_v2/ffsonly_ba2/b/tex_121801_ffsonly2.glb"
SPLAT = SC3 / "runs/gsmap_20261125_121801_v2/ffsonly_ba2/b/gs/gaussians.pt"
SEED = 20261130
DOWN = np.array([0.0, 1.0, 0.0])   # ba2 world: y down


def now():
    return time.strftime("%F %T")


def yaw(R, a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ R


def cast1(sc, o, d):
    import open3d as o3d
    r = sc.cast_rays(o3d.core.Tensor(np.r_[o, d][None].astype(np.float32)))
    return float(r["t_hit"].numpy()[0]), r["primitive_normals"].numpy()[0].astype(np.float64)


def make_poses(out):
    import open3d as o3d
    from common import cams
    kf, T, K, (W, H), _ = cams(); sp = np.load(RV / "side_poses.npz"); K = sp["K"].astype(np.float64); W, H = [int(v) for v in sp["size"]]
    m = o3d.io.read_triangle_mesh(str(RV / "ffs_mesh.ply")); Vm = np.asarray(m.vertices); Fm = np.asarray(m.triangles)
    sc = o3d.t.geometry.RaycastingScene(nthreads=8); sc.add_triangles(o3d.core.Tensor(Vm.astype(np.float32)), o3d.core.Tensor(Fm.astype(np.uint32)))
    rng = np.random.default_rng(SEED); order = np.argsort(kf); anchors = np.linspace(0, len(kf) - 1, 12).round().astype(int)
    P, meta, used = [], [], set()
    for a in anchors:
        done = False
        for step in range(0, 20):   # fallback: next keyframes along the path
            j = int(order[min(a + step, len(kf) - 1)])
            if j in used:
                continue
            R0 = T[j][:3, :3]; o = T[j][:3, 3]
            for yd in (0, 60, -60):
                dv = yaw(R0, np.deg2rad(yd))[:, 2]; dv /= np.linalg.norm(dv); t, n = cast1(sc, o, dv)
                if not (np.isfinite(t) and t <= 2.0):
                    continue
                hit = o + t * dv; n /= np.linalg.norm(n)
                if n @ (-dv) < 0:
                    n = -n
                d = float(rng.uniform(0.30, 0.60)); d0 = d
                tf, _ = cast1(sc, hit + 0.01 * n, n); blocked = bool(np.isfinite(tf) and tf + 0.01 < d)
                if blocked:
                    d = max(0.30, 0.8 * (tf + 0.01))
                z = -n; x = np.cross(DOWN, z); vert = bool(np.linalg.norm(x) < 0.3)
                if vert:
                    x = R0[:, 0] - (R0[:, 0] @ z) * z
                x /= np.linalg.norm(x); y = np.cross(z, x)
                Tn = np.eye(4); Tn[:3, :3] = np.stack([x, y, z], 1); Tn[:3, 3] = hit + d * n
                P.append(Tn); used.add(j)
                meta.append(dict(anchor_path_idx=int(a), fallback_steps=step, kf_c=j, kf_frame=int(kf[j]), yaw_deg=yd, t_hit_m=t, hit=hit.tolist(),
                                 normal=n.tolist(), d_draw_m=d0, d_m=d, normal_ray_blocked=blocked, free_len_m=tf if np.isfinite(tf) else None,
                                 near_vertical_view=vert, normal_dot_down=float(n @ DOWN)))
                done = True; break
            if done:
                break
        if not done:
            meta.append(dict(anchor_path_idx=int(a), skipped=True))
    P = np.stack(P)
    np.savez(out / "poses.npz", T=P, K=K, size=np.array([W, H]), made=now())
    (out / "poses.json").write_text(json.dumps(dict(made=now(), rules=__doc__.split("2 mesh render")[0], mesh=str(RV / "ffs_mesh.ply"), seed=SEED,
                                                    n=len(P), poses=meta), indent=1))
    return P, K, W, H


def mesh_render(P, K, W, H, out, n_render):
    from common import load_glb, scene, tex_lookup
    import open3d as o3d
    V, F, UV, tex = load_glb(GLB); sc = scene(V, F); ims, stats = [], []
    uf, vf = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    ray = np.stack([(uf - K[0, 2]) / K[0, 0], (vf - K[1, 2]) / K[1, 1], np.ones_like(uf)], -1).reshape(-1, 3); nr = np.linalg.norm(ray, axis=1)
    for i, Tn in enumerate(P[:n_render]):
        dw = ray @ Tn[:3, :3].T / nr[:, None]
        r = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(Tn[:3, 3], dw.shape), dw], 1).astype(np.float32)), nthreads=8)
        pid = r["primitive_ids"].numpy(); hit = pid != 4294967295; img = np.zeros((H * W, 3), np.float64)
        img[hit] = tex_lookup(tex, UV, F, pid[hit].astype(np.int64), r["primitive_uvs"].numpy()[hit])
        im = np.clip(img, 0, 255).astype(np.uint8).reshape(H, W, 3); ims.append(im)
        z = (r["t_hit"].numpy() / nr).reshape(H, W); c = z[H // 2 - 20:H // 2 + 20, W // 2 - 20:W // 2 + 20]
        stats.append(dict(hit_share=float(hit.mean()), centre_depth_m=float(np.nanmedian(np.where(np.isfinite(c), c, np.nan)))))
        cv2.imwrite(str(out / "renders" / f"mesh_{i:02d}.png"), im)
    return ims, stats, dict(glb=str(GLB), n_v=len(V), n_f=len(F), tex=list(tex.shape))


def splat_render(P, K, out, n_render):
    import torch
    from r_v2 import Map
    mp = Map(str(SPLAT)); ims, stats = [], []
    for i, Tn in enumerate(P[:n_render]):
        rgb, ed, al = mp.render(np.linalg.inv(Tn), K)
        im = cv2.cvtColor((rgb.cpu().numpy() * 255 + 0.5).astype(np.uint8), cv2.COLOR_RGB2BGR); ims.append(im)
        a = al.cpu().numpy(); e = ed.cpu().numpy(); H, W = a.shape
        stats.append(dict(alpha_gt05_share=float((a > 0.5).mean()), centre_depth_m=float(np.median(e[H // 2 - 20:H // 2 + 20, W // 2 - 20:W // 2 + 20]))))
        cv2.imwrite(str(out / "renders" / f"splat_{i:02d}.png"), im)
    info = dict(mp.info, path=str(SPLAT), R_NO_ISP=os.environ.get("R_NO_ISP")); del mp; torch.cuda.empty_cache()
    return ims, stats, info


def label(im, s):
    im = im.copy(); cv2.rectangle(im, (0, 0), (70, 44), (0, 0, 0), -1); cv2.putText(im, s, (14, 36), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (255, 255, 255), 3)
    return im


def duel(mesh, splat, out):
    rng = np.random.default_rng(SEED + 17); n = len(mesh); items = []
    for i in range(n):
        left = "mesh" if rng.random() < 0.5 else "splat"
        items.append(dict(kind="real", pose=i, left=left, right="splat" if left == "mesh" else "mesh",
                          L=mesh[i] if left == "mesh" else splat[i], R=splat[i] if left == "mesh" else mesh[i]))
    pi = int(rng.integers(n)); src = "mesh" if rng.random() < 0.5 else "splat"; im = (mesh if src == "mesh" else splat)[pi]
    items.append(dict(kind="control_identical", pose=pi, left=src, right=src, L=im, R=im.copy(), expected="same"))
    pj = int(rng.integers(n)); src = "splat" if rng.random() < 0.5 else "mesh"; im = (mesh if src == "mesh" else splat)[pj]
    bl = cv2.GaussianBlur(im, (0, 0), 3.0); sharp_left = bool(rng.random() < 0.5)
    items.append(dict(kind="control_blur", pose=pj, left=src + ("" if sharp_left else "_blurred"), right=src + ("_blurred" if sharp_left else ""),
                      L=im if sharp_left else bl, R=bl if sharp_left else im, expected="A" if sharp_left else "B"))
    perm = rng.permutation(len(items)); dd = out / "duel"; dd.mkdir(exist_ok=True); pub, key, thumbs = [], [], []
    for k, ix in enumerate(perm):
        it = items[ix]; gap = np.full((it["L"].shape[0], 12, 3), 128, np.uint8)
        pair = np.concatenate([label(it["L"], "A"), gap, label(it["R"], "B")], 1); fn = f"pair_{k + 1:02d}.jpg"
        cv2.imwrite(str(dd / fn), pair, [cv2.IMWRITE_JPEG_QUALITY, 95]); thumbs.append(cv2.resize(pair, (pair.shape[1] // 3, pair.shape[0] // 3), interpolation=cv2.INTER_AREA))
        pub.append(dict(pair=k + 1, file=f"duel/{fn}"))
        key.append(dict(pair=k + 1, kind=it["kind"], pose=it["pose"], A=it["left"], B=it["right"], expected=it.get("expected")))
    th = thumbs[0].shape; rows = []
    for r0 in range(0, len(thumbs), 2):
        row = thumbs[r0:r0 + 2] + ([np.zeros(th, np.uint8)] if r0 + 1 >= len(thumbs) else [])
        row = [cv2.putText(t.copy(), f"{r0 + q + 1}", (8, th[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2) for q, t in enumerate(row)]
        rows.append(np.concatenate([row[0], np.full((th[0], 16, 3), 255, np.uint8), row[1]], 1))
    cv2.imwrite(str(dd / "sheet.jpg"), np.concatenate(rows, 0), [cv2.IMWRITE_JPEG_QUALITY, 90])
    (dd / "duel_pairs.json").write_text(json.dumps(dict(made=now(), question=(
        "Each image shows two renders (A = left, B = right) of the same indoor surface seen from 30-60 cm. For each pair answer which looks more "
        "like a real photo of the place up close: 'A', 'B', or 'same' (no visible difference). Judge sharpness, plausible texture, no smears, "
        "holes or seams. Some pairs are checks."), pairs=pub, sheet="duel/sheet.jpg"), indent=1))
    (out / "duel_key.json").write_text(json.dumps(dict(made=now(), seed=SEED + 17, note="HIDDEN KEY - do not show to the judge", pairs=key), indent=1))
    return len(items)


def main():
    args = sys.argv[1:]; out = Path(args.pop(0)); mesh_only = "--mesh-only" in args
    n_render = int(args[args.index("--n-render") + 1]) if "--n-render" in args else 99
    out.mkdir(parents=True, exist_ok=True); (out / "renders").mkdir(exist_ok=True); t0 = time.time()
    if (out / "poses.npz").exists():
        z = np.load(out / "poses.npz"); P, K = z["T"], z["K"]; W, H = [int(v) for v in z["size"]]; reused = True
    else:
        P, K, W, H = make_poses(out); reused = False
    print("poses", len(P), "reused" if reused else "new", flush=True)
    mims, mst, minfo = mesh_render(P, K, W, H, out, n_render); print("mesh", mst, flush=True)
    o = dict(made=now(), script=__file__, rules=__doc__, gate="runs/realism_20261129/c17/GATE.md", poses_reused=reused,
             inputs=dict(poses=str(out / "poses.npz"), glb=str(GLB), splat=str(SPLAT), ffs_mesh=str(RV / "ffs_mesh.ply")), mesh=minfo, mesh_stats=mst)
    if not mesh_only:
        sims, sst, sinfo = splat_render(P, K, out, n_render); o.update(splat=sinfo, splat_stats=sst); print("splat", sst, flush=True)
        if len(mims) == 12 and len(sims) == 12:
            o["n_duel_pairs"] = duel(mims, sims, out)
        else:
            o["n_duel_pairs"] = 0; o["note"] = f"duel not built: {len(mims)} mesh / {len(sims)} splat renders (need 12)"
    o["runtime_s"] = round(time.time() - t0, 1)
    (out / "closeup.json").write_text(json.dumps(o, indent=1))


if __name__ == "__main__":
    sys.path.insert(0, str(SC3 / "appear"))
    main()
