#!/usr/bin/env python3
"""room1 phase B step 6 (2026-12-04): place each SAM 3D object in the BA2 world and fit it to our measured points. Run in sam3d_env (CPU).
  init  : SAM 3D layout (quaternion / translation / scale, PyTorch3D camera frame of the best view; pointmap = MoGe-2 scaled to FFS)
          -> OpenCV camera -> x depth ratio r (median over mask px of Z_ffs / mesh z-buffer, about the camera centre) -> world (BA2 pose).
          The GLB axis convention is the official one (layout_post_optimization_utils.get_mesh: v_local = v_glb @ A^T, then
          s * v_local @ R(q) + t); 3 other conventions are tried and used only if their projected-mesh mask IoU is > 0.15 higher (logged).
  fit   : robust similarity ICP (Umeyama, 40 it): measured points (FFS of all the object's views, 1 cm voxels) -> nearest of 60k mesh surface
          samples; pairs trimmed to the best 80 % and < max(3 x median, 2 cm); scale step clamped to x0.8..1.25 per iteration.
  check : silhouette IoU (vertex splat, under-estimates) of the fitted mesh vs the SAM mask in the best view; 'suspect' if it fell below
          0.6 x the initial IoU (one-sided point->mesh error cannot see a mesh that grew too big).
  error : median / p90 exact point-to-mesh distance (open3d RaycastingScene) of the measured points; reject if median > 5 cm (kept listed).
Out: OUT/align.json, site/room1/objects/obj_XXX.glb (SAM 3D textured GLB, texture downsized to 512 px), site/room1/scene.json.
  sam3d_env/bin/python r1_align.py
"""
import json, os, shutil, sys, time
from pathlib import Path
import numpy as np
import cv2
import trimesh
import open3d as o3d
import torch
from pytorch3d.transforms import quaternion_to_matrix
from pytorch3d.renderer import look_at_view_transform
sys.path.insert(0, str(Path(__file__).resolve().parent))
from r1_common import DUMP, cams, load_masks, ffs_load, project_f, OUT, SITE, SAM_FURN, jdump  # noqa

A_GLB = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)   # official to_glb: v_glb = v_local @ A_GLB
REJECT_CM = 5.0


def rr_matrix():
    R, _ = look_at_view_transform(eye=np.array([[0, 0, -1]]), at=np.array([[0, 0, 0]]), up=np.array([[0, -1, 0]]))
    return R[0].numpy().astype(float)   # p3d = cv @ Rr  (Transform3d.rotate = right-multiplication)


def M4(R=np.eye(3), t=np.zeros(3), s=1.0):
    M = np.eye(4); M[:3, :3] = s * R; M[:3, 3] = t; return M


def apply(M, V):
    return V @ M[:3, :3].T + M[:3, 3]


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0); xs, xd = src - mu_s, dst - mu_d
    C = xd.T @ xs / len(src); U, D, Vt = np.linalg.svd(C); Sg = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        Sg[2, 2] = -1
    R = U @ Sg @ Vt; var = (xs ** 2).sum() / len(src); s = np.trace(np.diag(D) @ Sg) / var
    return s, R, mu_d - s * R @ mu_s


def proj_mask(Vw, Tc, K, W, H):
    z, x, y = project_f(Vw, Tc, K); ok = (z > 0.05) & (x >= 0) & (x < W) & (y >= 0) & (y < H)
    m = np.zeros((H, W), np.uint8); zb = np.full((H, W), np.inf)
    xi, yi = x[ok].astype(int), y[ok].astype(int); m[yi, xi] = 1
    np.minimum.at(zb, (yi, xi), z[ok])
    m = cv2.morphologyEx(cv2.dilate(m, np.ones((3, 3), np.uint8)), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)).astype(bool)
    return m, zb


def main():
    t0 = time.time(); kf_all, T, K, W, H, vm = cams(); ci_of = {int(k): i for i, k in enumerate(kf_all)}
    objs = {o["id"]: o for o in json.loads((OUT / "objects.json").read_text())["objects"]}
    st = json.loads((OUT / "s3d_out" / "stats_gaussian_mesh_fp32_ds1_tex.json").read_text())
    Rr = rr_matrix(); rows = []; scene = []
    dst = SITE / "room1" / "objects"; dst.mkdir(parents=True, exist_ok=True)
    only = {int(x) for x in os.environ.get("ONLY", "").split(",") if x}
    for res in st["results"]:
        oid = res["n"]
        if only and oid not in only:
            continue
        o = objs[oid]; row = dict(id=oid, label=o["g"], kf=res["kf"], j=res["j"], ok=res.get("ok", False), s3d_s=res.get("total_s"))
        if not res.get("ok"):
            row.update(status="SAM 3D failed", error=res.get("error")); rows.append(row); continue
        t1 = time.time()
        tm = trimesh.load(res["glb"], force="mesh"); Vg = np.asarray(tm.vertices, float)
        q = torch.tensor(res["rotation"], dtype=torch.float32); Rq = quaternion_to_matrix(q)[0].numpy().astype(float)
        s0 = float(res["scale"][0][0]); t3 = np.array(res["translation"][0], float)
        ci = ci_of[res["kf"]]; Tc = T[ci]; Mc = M4(Tc[:3, :3], Tc[:3, 3])
        Ms, _, _ = load_masks(SAM_FURN, res["kf"], W); mask = Ms[res["j"]]
        Zf, mt = ffs_load(res["kf"])
        best = None; ious = {}
        for name, MA, Rl in (("A,R", A_GLB, Rq), ("A,R^T", A_GLB, Rq.T), ("I,R", np.eye(3), Rq), ("I,R^T", np.eye(3), Rq.T)):
            M_l2c = M4(Rr) @ M4(Rl.T, t3, s0) @ M4(MA)          # column form: cv = Rr (s Rl^T (A v) + t)
            Vc = apply(M_l2c, Vg)
            pm, zb = proj_mask(apply(Mc, Vc), Tc, K, W, H)
            iou = (pm & mask).sum() / max(1, (pm | mask).sum()); ious[name] = round(float(iou), 3)
            if best is None or iou > best[0] + (0.15 if best[1] == "A,R" else 0):   # official convention (A,R) unless another is clearly better
                best = (iou, name, M_l2c, zb)
        iou0, conv, M_l2c, zb = best
        if os.environ.get("DBG"):
            pm, _ = proj_mask(apply(Mc, apply(M_l2c, Vg)), Tc, K, W, H); im = cv2.imread(str(DUMP / "img" / f"{res['kf']:05d}.png"))
            im[mask] = (0.5 * im[mask] + [0, 0, 120]).astype(np.uint8); im[pm] = (0.5 * im[pm] + [120, 0, 0]).astype(np.uint8)
            cv2.imwrite(str(OUT / f"dbg_init_{oid:03d}.jpg"), im)
        sel = mask & mt & np.isfinite(zb)
        r = float(np.median(Zf[sel] / zb[sel])) if sel.sum() >= 20 else 1.0
        M_init = Mc @ M4(s=r) @ M_l2c
        Pm = np.load(OUT / "objects" / f"obj_{oid:03d}_pts.npy").astype(float)
        samp, _ = trimesh.sample.sample_surface(tm, 60000, seed=0); samp = np.asarray(samp, float)
        Mcur = M_init.copy(); from scipy.spatial import cKDTree
        hist = []
        for it in range(40):
            S = apply(Mcur, samp); d, idx = cKDTree(S).query(Pm, k=1)
            thr = max(3 * np.median(d), 0.02); keep = d < thr
            if keep.sum() > 10:
                kk = np.nonzero(keep)[0]; kk = kk[np.argsort(d[kk])[: max(10, int(0.8 * len(kk)))]]
            else:
                kk = np.argsort(d)[: max(10, int(0.5 * len(d)))]
            s, R, t = umeyama(S[idx[kk]], Pm[kk]); s = float(np.clip(s, 0.8, 1.25))
            t = Pm[kk].mean(0) - s * R @ S[idx[kk]].mean(0)
            Mcur = M4(R, t, s) @ Mcur; hist.append(float(np.median(d)))
            if it > 5 and abs(hist[-2] - hist[-1]) < 1e-5:
                break
        def p2m(M):
            sc = o3d.t.geometry.RaycastingScene(); Vw = apply(M, Vg).astype(np.float32)
            sc.add_triangles(o3d.core.Tensor(Vw), o3d.core.Tensor(np.asarray(tm.faces, np.uint32)))
            return sc.compute_distance(o3d.core.Tensor(Pm.astype(np.float32))).numpy()
        d0 = p2m(M_init); d1 = p2m(Mcur)
        pmf, _ = proj_mask(apply(Mcur, Vg), Tc, K, W, H); iou1 = float((pmf & mask).sum() / max(1, (pmf | mask).sum()))
        pmi, _ = proj_mask(apply(M_init, Vg), Tc, K, W, H); iou_i = float((pmi & mask).sum() / max(1, (pmi | mask).sum()))
        s_tot = float(np.cbrt(abs(np.linalg.det(Mcur[:3, :3])))); s_init = float(np.cbrt(abs(np.linalg.det(M_init[:3, :3]))))
        ext = (apply(Mcur, Vg).max(0) - apply(Mcur, Vg).min(0))
        med = float(np.median(d1) * 100)
        row.update(conv=conv, init_mask_iou=round(float(iou0), 3), ious=ious, final_mask_iou=round(iou1, 3),
                   suspect=bool(iou1 < 0.6 * iou_i), depth_ratio=round(r, 3), n_meas=int(len(Pm)),
                   init_med_cm=round(float(np.median(d0) * 100), 2), fit_med_cm=round(med, 2), fit_p90_cm=round(float(np.percentile(d1, 90) * 100), 2),
                   within_2cm=round(float((d1 < 0.02).mean()), 3), scale_sam3d=round(s0, 4), scale_init=round(s_init, 4), scale_final=round(s_tot, 4),
                   icp_scale_factor=round(s_tot / s_init, 3), icp_iters=len(hist), mesh_extent_m=np.round(ext, 3).tolist(),
                   meas_size_m=o["size_m"], status="ok" if med <= REJECT_CM else f"rejected (fit {med:.1f} cm > {REJECT_CM:.0f} cm)", sec=round(time.time() - t1, 1))
        # export: texture downsized to 512 for the web page
        g = trimesh.load(res["glb"])
        for geo in (g.geometry.values() if hasattr(g, "geometry") else [g]):
            try:
                img = geo.visual.material.baseColorTexture
                if img is not None and max(img.size) > 512:
                    geo.visual.material.baseColorTexture = img.resize((512, 512))
            except Exception:
                pass
        fn = f"obj_{oid:03d}.glb"; g.export(dst / fn)
        scene.append(dict(id=oid, file=f"objects/{fn}", label=o["g"], status=row["status"], fit_med_cm=row["fit_med_cm"], suspect=row["suspect"],
                          M_world_from_glb_rowmajor=np.round(Mcur, 6).tolist(), size_m=np.round(ext, 3).tolist(), n_views=o["n_views"], kf=res["kf"]))
        rows.append(row); print(row, flush=True)
    ok = [r for r in rows if r.get("status") == "ok"]
    summ = dict(n=len(rows), n_ok=len(ok), n_rejected=sum(1 for r in rows if str(r.get("status", "")).startswith("rejected")),
                n_failed=sum(1 for r in rows if r.get("status") == "SAM 3D failed"),
                fit_med_cm_median_all=round(float(np.median([r["fit_med_cm"] for r in rows if "fit_med_cm" in r])), 2) if rows else None,
                fit_med_cm_median_ok=round(float(np.median([r["fit_med_cm"] for r in ok])), 2) if ok else None,
                n_suspect=sum(1 for r in rows if r.get("suspect")),
                conv_counts={c: sum(1 for r in rows if r.get("conv") == c) for c in ("A,R", "A,R^T", "I,R", "I,R^T")})
    jdump(dict(made=time.strftime("%F %T"), script=__file__, inputs=[str(OUT / "s3d_out"), str(OUT / "objects")], reject_cm=REJECT_CM, summary=summ,
               objects=rows, runtime_s=round(time.time() - t0, 1)), OUT / ("align.json" if not only else "align_test.json"))
    if not only:
        jdump(dict(made=time.strftime("%F %T"), frame="BA2 world (y down); three.js: rotate root by pi about x", shell="shell.glb",
                   objects=scene), SITE / "room1" / "scene.json")
    print("DONE", summ, flush=True)


if __name__ == "__main__":
    main()
