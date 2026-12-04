#!/usr/bin/env python3
"""room1 metrics (2026-12-04): new plane shell vs the c05pl TSDF mesh (site/c05pl/c05pl_tex.glb, textured, holes filled by gsm_texture3). CPU.
  coverage : 5 cm samples inside every shell surface polygon; a sample is covered by c05pl if the c05pl mesh is within 5 cm of it
             (open3d exact point-to-mesh). Shell geometry has no holes by construction; its TEXTURE hole share is texture.json.
             Also on the shell's SEEN texels only (where a real photo of the plane exists): there c05pl should be close to the plane.
  flatness : c05pl mesh vertices whose projection falls inside a shell surface polygon and |d| < 10 cm -> share with |d| < 1 cm, RMS.
             The shell is flat by construction (vertices are on the planes) -> 100 %, listed for completeness only.
  render   : held-out keyframes (ruler_v3/hold_frames.txt; NOT used for the shell texture; c05pl_tex DID use them: skip_held 0) every
             ~1/8 of the list: per pixel ray-cast (open3d) of both textured meshes at the BA2 pose. Scored px = SAM planar label (floor / wall /
             ceiling / door) and not in a furniture / person mask, where the mesh gives a colour (shell: seen texel; c05pl: any hit).
             PSNR / mean abs error on px both cover (common), plus each mesh's coverage of the scored px.
Out: OUT/metrics.json, site/room1/render_<kf>.jpg (photo | c05pl | shell; grey = no colour).
  py.sh r1_metrics.py
"""
import json, os, time
import cv2
import numpy as np
import open3d as o3d
import trimesh
from r1_common import *  # noqa

C05 = SITE / "c05pl" / "c05pl_tex.glb"
TAG = os.environ.get("SURF", ""); SFX = "_" + TAG if TAG else ""
TSFX = SFX + ("_" + os.environ["OTAG"] if os.environ.get("OTAG") else "")   # texture / output version (e.g. OTAG=v3 -> tex_closed_v2_v3)   # SURF=closed -> closed shell


def load_c05():
    sc = trimesh.load(str(C05)); g = list(sc.geometry.values()) if hasattr(sc, "geometry") else [sc]
    assert len(g) == 1, len(g)
    m = g[0]; V = np.asarray(m.vertices, np.float64); F = np.asarray(m.faces, np.int64)
    # apply scene graph transform if any
    if hasattr(sc, "graph"):
        nm = sc.graph.nodes_geometry[0]; Tm, _ = sc.graph[nm]; V = V @ Tm[:3, :3].T + Tm[:3, 3]
    uv = np.asarray(m.visual.uv, np.float64); img = np.asarray(m.visual.material.baseColorTexture.convert("RGB"))
    return V, F, uv, img


def ray_scene(V, F):
    s = o3d.t.geometry.RaycastingScene(); s.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32))); return s


def main():
    t0 = time.time(); Sf = np.load(OUT / f"surfaces{SFX}.npz"); info = json.loads((OUT / f"surfaces{SFX}.json").read_text())
    tex = json.loads((OUT / f"texture{TSFX}.json").read_text())
    Vc, Fc, uvc, imgc = load_c05(); scC = ray_scene(Vc, Fc); print("c05pl mesh", Vc.shape, Fc.shape, imgc.shape, f"{time.time() - t0:.0f}s", flush=True)
    cell = float(Sf["cell"]); rows = []; cov_num = cov_den = 0; fl_in = fl_n = 0; cs_num = []; cs_den = []
    for r in info["surfaces"]:
        k = r["id"]; m = Sf[f"s{k}_mask"]; t1, t2, p0 = Sf[f"s{k}_frame"]; u0, v0 = Sf[f"s{k}_uv0"]; nn = Sf[f"s{k}_n"]
        rr, cc = np.nonzero(m[::2, ::2]); rr, cc = rr * 2, cc * 2   # 4 cm samples
        X = p0 + (u0 + (cc + 0.5) * cell)[:, None] * t1 + (v0 + (rr + 0.5) * cell)[:, None] * t2
        d = scC.compute_distance(o3d.core.Tensor(X.astype(np.float32))).numpy(); cov = float((d < 0.05).mean())
        al = cv2.imread(str(OUT / f"tex{TSFX}" / f"s{k:02d}_rgba.png"), cv2.IMREAD_UNCHANGED)[..., 3]; fct = al.shape[0] // m.shape[0]
        seen = al[np.minimum(rr * fct + fct // 2, al.shape[0] - 1), np.minimum(cc * fct + fct // 2, al.shape[1] - 1)] > 0
        cov_seen = float((d[seen] < 0.05).mean()) if seen.any() else None; cs_num.append((d[seen] < 0.05).sum()); cs_den.append(seen.sum())
        # flatness of c05pl vertices inside this polygon
        dv = Vc @ nn[:3] + nn[3]; near = np.abs(dv) < 0.10; Q = Vc[near] - p0
        iu = ((Q @ t1 - u0) / cell).astype(np.int64); iv = ((Q @ t2 - v0) / cell).astype(np.int64)
        ok = (iu >= 0) & (iv >= 0) & (iu < m.shape[1]) & (iv < m.shape[0]); inside = np.zeros(len(Q), bool); inside[ok] = m[iv[ok], iu[ok]]
        dd = np.abs(dv[near][inside]) * 100
        rows.append(dict(id=k, type=r["type"], area_m2=r["area_m2"], c05pl_coverage=round(cov, 4), c05pl_hole_share=round(1 - cov, 4), c05pl_coverage_on_shell_seen=round(cov_seen, 4) if cov_seen is not None else None,
                         c05pl_n_vert=int(len(dd)), c05pl_within_1cm=round(float((dd < 1).mean()), 4) if len(dd) else None,
                         c05pl_rms_cm=round(float(np.sqrt(np.mean(dd ** 2))), 2) if len(dd) else None,
                         shell_tex_hole_share=next(t["hole_share"] for t in tex["surfaces"] if t["id"] == k)))
        cov_num += cov * r["area_m2"]; cov_den += r["area_m2"]; fl_in += int((dd < 1).sum()); fl_n += len(dd)
    print("coverage/flatness done", f"{time.time() - t0:.0f}s", flush=True)
    # ---- render vs photo
    kf, T, K, W, H, vm = cams(); hold = sorted(hold_set() & set(int(i) for i in kf)); pick = hold[:: max(1, len(hold) // 8)][:8]
    Vs, Fs, UVs, texs, alphas = [], [], [], [], []; off = 0; prim = []
    for r in info["surfaces"]:
        k = r["id"]; F = Sf[f"s{k}_F"]
        if not len(F):
            continue
        V2 = Sf[f"s{k}_V2"]; nv, nu = Sf[f"s{k}_mask"].shape; rgba = cv2.cvtColor(cv2.imread(str(OUT / f"tex{TSFX}" / f"s{k:02d}_rgba.png"), cv2.IMREAD_UNCHANGED), cv2.COLOR_BGRA2RGBA)
        Vs.append(Sf[f"s{k}_V"]); Fs.append(F + off); UVs.append(np.stack([V2[:, 0] / nu, V2[:, 1] / nv], 1)); off += len(V2)
        prim += [len(texs)] * len(F); texs.append(rgba)
    Vsh = np.concatenate(Vs); Fsh = np.concatenate(Fs); UVsh = np.concatenate(UVs); prim = np.array(prim); scS = ray_scene(Vsh, Fsh)
    yy, xx = np.mgrid[0:H, 0:W]; ys, xs = yy.ravel(), xx.ravel(); per = []
    for i in pick:
        ci = int(np.nonzero(kf == i)[0][0]); Tc = T[ci]; C = Tc[:3, 3]; d = rays(ys, xs, Tc, K); d = d / np.linalg.norm(d, axis=1, keepdims=True)
        R = o3d.core.Tensor(np.concatenate([np.repeat(C[None], len(d), 0), d], 1).astype(np.float32))
        photo = cv2.imread(str(DUMP / "img" / f"{i:05d}.png"))[..., ::-1]
        outs = {}
        for name, sc, Fm, UVm in (("c05pl", scC, Fc, uvc), ("shell", scS, Fsh, UVsh)):
            h = sc.cast_rays(R); tid = h["primitive_ids"].numpy().astype(np.int64); bu = h["primitive_uvs"].numpy(); hitm = np.isfinite(h["t_hit"].numpy())
            img = np.full((H * W, 3), 128, np.uint8); valid = np.zeros(H * W, bool); q = np.nonzero(hitm)[0]
            f = Fm[tid[q]]; w1, w2 = bu[q, 0], bu[q, 1]; w0 = 1 - w1 - w2
            uv = UVm[f[:, 0]] * w0[:, None] + UVm[f[:, 1]] * w1[:, None] + UVm[f[:, 2]] * w2[:, None]
            if name == "c05pl":
                th, tw = imgc.shape[:2]; px = np.clip((uv[:, 0] * tw).astype(int), 0, tw - 1); py = np.clip(((1 - uv[:, 1]) * th).astype(int), 0, th - 1)
                # trimesh flips glTF v on load (uv origin bottom-left) -> row = (1 - v) * h
                img[q] = imgc[py, px]; valid[q] = True
            else:
                pr = prim[tid[q]]
                for p in np.unique(pr):
                    s = pr == p; t = texs[p]; th, tw = t.shape[:2]
                    px = np.clip((uv[s, 0] * tw).astype(int), 0, tw - 1); py = np.clip((uv[s, 1] * th).astype(int), 0, th - 1)
                    a = t[py, px, 3] > 0; qq = q[s]; img[qq[a]] = t[py[a], px[a], :3]; valid[qq[a]] = True
            outs[name] = (img.reshape(H, W, 3), valid.reshape(H, W))
        cls, inst, icls, sc_ = planar_label(i, H, W); score = (cls > 0) & ~object_union(i, H, W, dil=3) & vm
        both = score & outs["c05pl"][1] & outs["shell"][1]; e = {}
        for name in ("c05pl", "shell"):
            img, val = outs[name]; diff = (img[both].astype(float) - photo[both].astype(float))
            mse = float(np.mean(diff ** 2)) if both.any() else float("nan")
            e[name] = dict(coverage=round(float((val & score).sum() / max(1, score.sum())), 4), psnr_common=round(10 * np.log10(255 ** 2 / mse), 2) if both.any() else None,
                           mae_common=round(float(np.mean(np.abs(diff))), 2) if both.any() else None)
        per.append(dict(kf=int(i), scored_px=int(score.sum()), common_px=int(both.sum()), **e))
        side = np.concatenate([photo, outs["c05pl"][0], outs["shell"][0]], 1).copy()
        for xo, t in ((0, "photo (held out)"), (W, "c05pl TSDF mesh"), (2 * W, "room1 plane shell")):
            cv2.putText(side, t, (xo + 10, 28), 0, 0.8, (0, 0, 0), 4); cv2.putText(side, t, (xo + 10, 28), 0, 0.8, (255, 255, 255), 2)
        cv2.imwrite(str(SITE / "room1" / f"render{TSFX}_{i:05d}.jpg"), cv2.resize(side, None, fx=0.5, fy=0.5)[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85])
        print(per[-1], flush=True)
    agg = {}
    for name in ("c05pl", "shell"):
        agg[name] = dict(coverage_mean=round(float(np.mean([p[name]["coverage"] for p in per])), 4),
                         psnr_common_mean=round(float(np.nanmean([p[name]["psnr_common"] or np.nan for p in per])), 2),
                         mae_common_mean=round(float(np.nanmean([p[name]["mae_common"] or np.nan for p in per])), 2))
    res = dict(made=time.strftime("%F %T"), script=__file__, c05pl_mesh=str(C05), shell=str(SITE / "room1" / "shell.glb"),
               shell_area_m2=round(cov_den, 2), c05pl_coverage_area_weighted=round(cov_num / cov_den, 4), c05pl_hole_share_area_weighted=round(1 - cov_num / cov_den, 4),
               c05pl_coverage_on_shell_seen_area=round(float(sum(cs_num) / max(1, sum(cs_den))), 4),
               shell_geom_hole_share=0.0, shell_tex_hole_share_area_weighted=tex["area_weighted_hole_share"],
               c05pl_within_1cm_all=round(fl_in / max(1, fl_n), 4), c05pl_n_vert_scored=fl_n, shell_within_1cm="1.0 by construction",
               per_surface=rows, render=dict(held_out_kfs=pick, per_view=per, mean=agg,
                                             note="c05pl_tex used these held-out photos for its texture (skip_held 0); the shell did not."),
               runtime_s=round(time.time() - t0, 1))
    jdump(res, OUT / f"metrics{TSFX}.json"); print("DONE", {k: v for k, v in res.items() if k not in ("per_surface", "render")}, agg, flush=True)


if __name__ == "__main__":
    main()
