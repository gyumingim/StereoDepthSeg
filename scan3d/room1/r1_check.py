#!/usr/bin/env python3
"""room1 object size check + constrained re-fit (2026-12-04, after lunch task 1). CPU, sam3d_env.
Why: r1_align fits measured -> mesh only (one-sided); a mesh that grew too big still has ~0 error (desks #54 #36 3.5-4.7x too big).
Views    : object's keyframes re-found (kf_min..kf_max): measured points (2000 sample) projected, hidden ones (FFS > 5 cm in front) removed,
           >= 60 visible in image; the same-group SAM furniture mask (3-px dilated) holding the most of them, accepted if >= 50 %;
           up to 8 views, spread over the accepted list (best containment first in ties).
Per view : exact mesh render by ray casting (open3d, every 2nd px; t_hit = camera z because ray dir has unit z).
           S = mesh silhouette, occl = FFS valid & FFS < mesh z - 5 cm (something real in front), S_vis = S & ~occl.
           iou_vis = |S_vis & M| / |S_vis | M|  (M = SAM mask);  viol = |S & ~dil(M,5) & FFS valid & FFS > mesh z + 5 cm| / |S|
           (we see *through* where the mesh claims a surface = free-space violation).
           mesh->meas: hit points of S_vis -> nearest measured point (median / p90 / share > 5 cm).
Size     : gravity box of r1_objects (up + horizontal PCA of measured pts, 3-97 %); mesh vertices 1-99 % on the same axes;
           ratio per axis; 'visible axis' = measured extent >= 10 cm.
Flag     : max ratio on visible axes > 1.6, or median iou_vis < 0.5, or median viol > 0.15, or share of visible mesh px with |mesh z - FFS z| > 5 cm > 0.4.
           Pass (refit or keep) also needs mesh silhouette area <= 1.5 x mask; bbox bound only if FFS covers >= 60 % of the mask.
           Note: meas->mesh distance uses cbrt(det) scaling = exact for uniform scale only; 'refit' label of one-axis refinements can be wrong (matrix is right).
Re-fit   : flagged only. uniform scale 0.3..1.1 x current (10 steps) + one-axis shrink 0.3..0.8 on each gravity axis, then one-axis
           refinement of the best (all about the mesh centroid, centroid moved to the measured centroid),
           each followed by trimmed rigid ICP (measured -> mesh samples, 25 it, scale fixed); hard bound: visible-axis ratio <= 1.6;
           score = median iou_vis - median viol - 2 * meas->mesh median (m). Accepted if iou_vis >= 0.5, viol <= 0.25, ratio <= 1.6,
           meas->mesh median <= 3 cm; else 'excluded' (kept listed, files kept).
Out: OUT/check.json, site/room1/scene_v2.json (+ scene.json updated, scene_v1.json = copy of the old one), objects_meta.json (+ check fields,
     old copy objects_meta_v1.json).
  sam3d_env/bin/python r1_check.py      (ONLY=54,36 for a test)
"""
import json, os, shutil, sys, time
from pathlib import Path
import numpy as np
import cv2
import trimesh
import open3d as o3d
from scipy.spatial import cKDTree
sys.path.insert(0, str(Path(__file__).resolve().parent))
from r1_common import cams, load_masks, ffs_load, project_f, OUT, SITE, SAM_FURN, jdump  # noqa

LG = {"box": "box", "cabinet": "cabinet", "locker": "cabinet", "refrigerator": "cabinet", "shelf": "shelf", "bookshelf": "shelf",
      "desk": "desk", "table": "desk", "chair": "chair", "monitor": "monitor"}
ST = 2; MAXV = 8; RATIO = 1.6; IOU_MIN = 0.5; VIOL_MAX = 0.15; VIS_AX = 0.10; DBAD_MAX = 0.4; AREA_MAX = 1.5; COVER_BBOX = 0.6


def M4(R=np.eye(3), t=np.zeros(3), s=1.0):
    M = np.eye(4); M[:3, :3] = s * R; M[:3, 3] = t; return M


def apply(M, V):
    return V @ M[:3, :3].T + M[:3, 3]


def umeyama_rigid(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0); C = (dst - mu_d).T @ (src - mu_s); U, D, Vt = np.linalg.svd(C); Sg = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        Sg[2, 2] = -1
    R = U @ Sg @ Vt; return R, mu_d - R @ mu_s


class Obj:
    def __init__(s, oid, glb, P, up, T, K, W, H):
        tm = trimesh.load(glb, force="mesh"); s.V = np.asarray(tm.vertices, float); s.F = np.asarray(tm.faces, np.uint32)
        s.sc = o3d.t.geometry.RaycastingScene()
        s.sc.add_triangles(o3d.core.Tensor(s.V.astype(np.float32)), o3d.core.Tensor(s.F))
        samp, _ = trimesh.sample.sample_surface(tm, 40000, seed=0); s.samp = np.asarray(samp, float)
        s.P = P; s.kd = cKDTree(P); s.T, s.K, s.W, s.H = T, K, W, H
        h = P @ up; Q = P - np.outer(h, up); c = Q.mean(0); _, _, vt = np.linalg.svd(Q - c, full_matrices=False)
        a1 = vt[0] - (vt[0] @ up) * up; a1 /= np.linalg.norm(a1); s.ax = np.stack([a1, np.cross(up, a1), up])
        s.meas_ext = np.array([np.percentile(P @ a, 97) - np.percentile(P @ a, 3) for a in s.ax])
        ys, xs = np.mgrid[0:H:ST, 0:W:ST]; s.ys, s.xs = ys.ravel(), xs.ravel()
        s.dcam = np.stack([(s.xs - K[0, 2]) / K[0, 0], (s.ys - K[1, 2]) / K[1, 1], np.ones(len(s.xs))], 1)

    def size(s, M):
        Vw = apply(M, s.V); me = np.array([np.percentile(Vw @ a, 99) - np.percentile(Vw @ a, 1) for a in s.ax])
        vis = s.meas_ext >= VIS_AX; ratio = me / np.maximum(s.meas_ext, 1e-3)
        return me, ratio, float(ratio[vis].max()) if vis.any() else float("nan")

    def view(s, M, ci, mask, Z, mt):
        Tc = s.T[ci]; Minv = np.linalg.inv(M)
        # restrict to the projected bbox of the mesh (+margin)
        z, x, y = project_f(apply(M, s.V[:: max(1, len(s.V) // 5000)]), Tc, s.K)
        ok = z > 0.05
        if ok.sum() < 10:
            return None
        x0, x1 = np.percentile(x[ok], 0) - 8, np.percentile(x[ok], 100) + 8; y0, y1 = np.percentile(y[ok], 0) - 8, np.percentile(y[ok], 100) + 8
        sel = (s.xs >= x0) & (s.xs <= x1) & (s.ys >= y0) & (s.ys <= y1)
        msel = mask[s.ys, s.xs]
        sel |= msel
        ii = np.nonzero(sel)[0]
        o = np.repeat(Tc[:3, 3][None], len(ii), 0); d = s.dcam[ii] @ Tc[:3, :3].T
        ol = apply(Minv, o); dl = d @ Minv[:3, :3].T
        r = s.sc.cast_rays(o3d.core.Tensor(np.concatenate([ol, dl], 1).astype(np.float32)))
        t = r["t_hit"].numpy().astype(float); hit = np.isfinite(t)
        S = np.zeros(len(s.xs), bool); S[ii[hit]] = True; dm = np.full(len(s.xs), np.inf); dm[ii[hit]] = t[hit]
        zf = Z[s.ys, s.xs]; v = mt[s.ys, s.xs]
        occl = S & v & (zf < dm - 0.05); Svis = S & ~occl
        md = cv2.dilate(mask.astype(np.uint8), np.ones((11, 11), np.uint8)).astype(bool)[s.ys, s.xs]
        viol = S & ~md & v & (zf > dm + 0.05)
        iou = float((Svis & msel).sum() / max(1, (Svis | msel).sum()))
        # mesh->measured on the visible mesh part: per pixel |mesh z - FFS z| where both exist (no FFS = unknown, not counted)
        k = Svis & v; ad = np.abs(dm[k] - zf[k])
        return dict(kf=None, iou_vis=round(iou, 3), viol=round(float(viol.sum() / max(1, S.sum())), 3), sil_px=int(S.sum()), mask_px=int(msel.sum()),
                    occl_share=round(float(occl.sum() / max(1, S.sum())), 3), area_ratio=round(float(Svis.sum() / max(1, msel.sum())), 3),
                    mask_ffs_cover=round(float((msel & v).sum() / max(1, msel.sum())), 3), m2p=ad)

    def evaluate(s, M, views):
        rows = []; allm = []
        for (ci, kf, mask, Z, mt) in views:
            r = s.view(M, ci, mask, Z, mt)
            if r is None:
                continue
            r["kf"] = int(kf); allm.append(r.pop("m2p")); rows.append(r)
        m2p = np.concatenate(allm) if allm else np.zeros(0)
        p2m = s.p2m(M)
        me, ratio, rmax = s.size(M)
        return dict(views=rows, iou_vis_med=round(float(np.median([r["iou_vis"] for r in rows])), 3) if rows else None,
                    viol_med=round(float(np.median([r["viol"] for r in rows])), 3) if rows else None,
                    area_ratio_med=round(float(np.median([r["area_ratio"] for r in rows])), 3) if rows else None,
                    cover_med=round(float(np.median([r["mask_ffs_cover"] for r in rows])), 3) if rows else None,
                    mesh2meas_med_cm=round(float(np.median(m2p) * 100), 2) if len(m2p) else None,
                    mesh2meas_p90_cm=round(float(np.percentile(m2p, 90) * 100), 2) if len(m2p) else None,
                    mesh2meas_over5cm=round(float((m2p > 0.05).mean()), 3) if len(m2p) else None,
                    meas2mesh_med_cm=round(float(np.median(p2m) * 100), 2), meas2mesh_p90_cm=round(float(np.percentile(p2m, 90) * 100), 2),
                    mesh_ext_m=np.round(me, 3).tolist(), meas_ext_m=np.round(s.meas_ext, 3).tolist(), ratio=np.round(ratio, 2).tolist(),
                    ratio_vis_max=round(rmax, 2) if np.isfinite(rmax) else None, scale=round(float(np.cbrt(abs(np.linalg.det(M[:3, :3])))), 4))

    def p2m(s, M):
        Minv = np.linalg.inv(M); Pl = apply(Minv, s.P).astype(np.float32)
        return s.sc.compute_distance(o3d.core.Tensor(Pl)).numpy() * float(np.cbrt(abs(np.linalg.det(M[:3, :3]))))

    def icp_rigid(s, M, it=25):
        Mc = M.copy()
        for _ in range(it):
            Sm = apply(Mc, s.samp); d, idx = cKDTree(Sm).query(s.P, k=1)
            thr = max(3 * np.median(d), 0.02); kk = np.nonzero(d < thr)[0]
            if len(kk) < 10:
                kk = np.argsort(d)[: max(10, len(d) // 2)]
            kk = kk[np.argsort(d[kk])[: max(10, int(0.8 * len(kk)))]]
            R, t = umeyama_rigid(Sm[idx[kk]], s.P[kk]); Mc = M4(R, t) @ Mc
        return Mc


def score(ev):
    return ev["iou_vis_med"] - ev["viol_med"] - 0.5 * (ev["mesh2meas_over5cm"] or 0) - 2 * ev["meas2mesh_med_cm"] / 100


def passes(ev, bound):
    return (ev["iou_vis_med"] is not None and ev["iou_vis_med"] >= IOU_MIN and ev["viol_med"] <= VIOL_MAX and (ev["mesh2meas_over5cm"] or 0) <= DBAD_MAX
            and ev["meas2mesh_med_cm"] <= 3.0 and (ev["area_ratio_med"] or 9) <= AREA_MAX
            and (not bound or ev["ratio_vis_max"] is None or ev["ratio_vis_max"] <= RATIO))


def flagged(ev):
    why = []
    if ev["ratio_vis_max"] is not None and ev["ratio_vis_max"] > RATIO:
        why.append(f"bbox {ev['ratio_vis_max']}x measured")
    if ev["iou_vis_med"] is not None and ev["iou_vis_med"] < IOU_MIN:
        why.append(f"silhouette IoU {ev['iou_vis_med']}")
    if ev["viol_med"] is not None and ev["viol_med"] > VIOL_MAX:
        why.append(f"free-space violation {ev['viol_med']}")
    if (ev["mesh2meas_over5cm"] or 0) > DBAD_MAX:
        why.append(f"mesh depth off FFS > 5 cm on {ev['mesh2meas_over5cm']}")
    if ev["iou_vis_med"] is None:
        why.append("no usable view")
    return why


def main():
    t0 = time.time(); kf_all, T, K, W, H, vm = cams()
    objs = {o["id"]: o for o in json.loads((OUT / "objects.json").read_text())["objects"]}
    st = {r["n"]: r for r in json.loads((OUT / "s3d_out" / "stats_gaussian_mesh_fp32_ds1_tex.json").read_text())["results"]}
    scene_p = SITE / "room1" / "scene.json"; scene = json.loads(scene_p.read_text())
    if not (SITE / "room1" / "scene_v1.json").exists():
        shutil.copy(scene_p, SITE / "room1" / "scene_v1.json")
    scene = json.loads((SITE / "room1" / "scene_v1.json").read_text())
    up = np.array(json.loads((OUT / "surfaces.json").read_text())["up"])
    only = {int(x) for x in os.environ.get("ONLY", "").split(",") if x}
    ids = [o["id"] for o in scene["objects"] if (not only or o["id"] in only)]
    rng = np.random.default_rng(0)
    Ps = {i: np.load(OUT / "objects" / f"obj_{i:03d}_pts.npy").astype(float) for i in ids}
    Pss = {i: Ps[i][rng.choice(len(Ps[i]), min(2000, len(Ps[i])), replace=False)] for i in ids}
    # pass 1: views
    cand = {i: [] for i in ids}
    for ci, kf in enumerate(kf_all):
        act = [i for i in ids if objs[i]["kf_min"] <= kf <= objs[i]["kf_max"]]
        if not act:
            continue
        Ms, pr, sc = load_masks(SAM_FURN, int(kf), W)
        if not len(pr):
            continue
        Z, mt = ffs_load(int(kf))
        Md = None
        for i in act:
            g = objs[i]["g"]; js = [j for j in range(len(pr)) if LG.get(pr[j]) == g]
            if not js:
                continue
            z, x, y = project_f(Pss[i], T[ci], K); ok = (z > 0.1) & (x >= 0) & (x < W - 0.5) & (y >= 0) & (y < H - 0.5)
            xi = np.round(x[ok]).astype(int).clip(0, W - 1); yi = np.round(y[ok]).astype(int).clip(0, H - 1)
            vis = ~(mt[yi, xi] & (Z[yi, xi] < z[ok] - 0.05)) & vm[yi, xi]
            if vis.sum() < 60:
                continue
            best = (0, -1)
            for j in js:
                md = cv2.dilate(Ms[j].astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
                c = float(md[yi[vis], xi[vis]].mean())
                if c > best[0]:
                    best = (c, j)
            if best[0] >= 0.5:
                cand[i].append((best[0], ci, int(kf), best[1]))
        if ci % 100 == 0:
            print(f"views {ci}/{len(kf_all)} {time.time() - t0:.0f}s", flush=True)
    rows = []; new_objs = []
    for so in scene["objects"]:
        i = so["id"]
        if i not in ids:
            continue
        t1 = time.time(); o = objs[i]; c = cand[i]
        # always include the SAM 3D source view
        res = st[i]; ci_src = int(np.nonzero(kf_all == res["kf"])[0][0])
        if not any(v[2] == res["kf"] for v in c):
            c.append((1.0, ci_src, int(res["kf"]), int(res["j"])))
        c.sort(key=lambda v: v[2])
        pick = c if len(c) <= MAXV else [c[k] for k in np.linspace(0, len(c) - 1, MAXV).round().astype(int)]
        views = []
        for (_, ci, kf, j) in pick:
            Ms, _, _ = load_masks(SAM_FURN, kf, W); Z, mt = ffs_load(kf); views.append((ci, kf, Ms[j] & vm, Z, mt & vm))
        ob = Obj(i, res["glb"], Ps[i], up, T, K, W, H)
        M0 = np.array(so["M_world_from_glb_rowmajor"], float)
        ev0 = ob.evaluate(M0, views); why = flagged(ev0)
        row = dict(id=i, label=o["g"], n_views_obj=o["n_views"], n_views_found=len(c), n_views_used=len(views), before=ev0, flags=why)
        Mnew = M0; status = "ok"
        if why:
            cen_m = Ps[i].mean(0); best = None; tried = []
            bound = (ev0["cover_med"] or 0) >= COVER_BBOX      # bbox bound only where FFS covers the mask well (else measured extent is partial)
            row["bbox_bound_applies"] = bool(bound)
            def consider(Mf, tag):
                nonlocal best
                _, _, rv = ob.size(Mf)
                if bound and np.isfinite(rv) and rv > RATIO:
                    tried.append(dict(t=tag, skipped=f"ratio {rv:.2f}")); return
                Mf = ob.icp_rigid(Mf); ev = ob.evaluate(Mf, views)
                if ev["iou_vis_med"] is None:
                    return
                sc_ = score(ev)
                tried.append(dict(t=tag, iou=ev["iou_vis_med"], viol=ev["viol_med"], area=ev["area_ratio_med"], dbad=ev["mesh2meas_over5cm"],
                                  m2m=ev["meas2mesh_med_cm"], ratio=ev["ratio_vis_max"], score=round(sc_, 3)))
                if (ev["area_ratio_med"] or 9) <= AREA_MAX and (best is None or sc_ > best[0]):
                    best = (sc_, tag, Mf, ev)
            Vw = apply(M0, ob.samp); cm = Vw.mean(0)
            for f in np.geomspace(0.3, 1.1, 10):
                consider(M4(t=cen_m) @ M4(s=f) @ M4(t=-cm) @ M0, f"s{f:.3f}")
            for k in range(3):        # anisotropic from the original: one gravity-box axis shrunk (e.g. square box mesh vs 47x18 cm box)
                for g in (0.3, 0.4, 0.5, 0.65, 0.8):
                    A = np.eye(3) + (g - 1) * np.outer(ob.ax[k], ob.ax[k]); Ma = np.eye(4); Ma[:3, :3] = A; Ma[:3, 3] = cen_m - A @ cm
                    consider(Ma @ M0, f"ax{k}x{g}")
            if best is not None:      # anisotropic step on the best uniform result: one gravity-box axis at a time
                Mb = best[2]; cb = apply(Mb, ob.samp).mean(0)
                for k in range(3):
                    for g in (0.45, 0.6, 0.75, 0.9):
                        A = np.eye(3) + (g - 1) * np.outer(ob.ax[k], ob.ax[k])
                        Ma = np.eye(4); Ma[:3, :3] = A; Ma[:3, 3] = cb - A @ cb
                        consider(Ma @ Mb, best[1] + f" ax{k}x{g}")
            row["refit_tried"] = tried
            if best is not None:
                _, tag, Mf, ev = best
                row["after"] = ev; row["refit"] = tag
                row["refit_scale_factor"] = round(float(np.cbrt(abs(np.linalg.det(Mf[:3, :3])) / abs(np.linalg.det(M0[:3, :3])))), 3)
                if passes(ev, bound) and score(ev) >= score(ev0):
                    status = "refitted"; Mnew = Mf
            if status == "ok":
                status = "kept (flag only)" if passes(ev0, bound) else "excluded"
        row["status"] = status; row["sec"] = round(time.time() - t1, 1)
        ns = dict(so); ns["status_v1"] = so["status"]; ns["check"] = status; ns["check_flags"] = why
        ns["status"] = "ok" if status != "excluded" else "excluded (size check)"
        ns["M_world_from_glb_rowmajor"] = np.round(Mnew, 6).tolist()
        ns["size_m"] = (row.get("after") or ev0)["mesh_ext_m"] if status == "refitted" else ev0["mesh_ext_m"]
        new_objs.append(ns); rows.append(row)
        print(i, o["g"], status, why, "iou", ev0["iou_vis_med"], "->", row.get("after", {}).get("iou_vis_med"), "ratio", ev0["ratio_vis_max"], "->",
              row.get("after", {}).get("ratio_vis_max"), f"{row['sec']}s", flush=True)
    summ = dict(n=len(rows), n_flagged=sum(1 for r in rows if r["flags"]), n_refitted=sum(1 for r in rows if r["status"] == "refitted"),
                n_excluded=sum(1 for r in rows if r["status"] == "excluded"), n_kept_flag_only=sum(1 for r in rows if r["status"].startswith("kept")),
                flagged=[r["id"] for r in rows if r["flags"]], refitted=[r["id"] for r in rows if r["status"] == "refitted"],
                excluded=[r["id"] for r in rows if r["status"] == "excluded"], kept_flag_only=[r["id"] for r in rows if r["status"].startswith("kept")])
    out = OUT / ("check.json" if not only else "check_test.json")
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rules=dict(stride=ST, max_views=MAXV, ratio=RATIO, iou_min=IOU_MIN, viol_max=VIOL_MAX, vis_axis_m=VIS_AX, dbad_max=DBAD_MAX, area_max=AREA_MAX, cover_bbox=COVER_BBOX),
               inputs=[str(OUT / "objects"), str(SITE / "room1" / "scene_v1.json"), str(SAM_FURN)], summary=summ, objects=rows,
               runtime_s=round(time.time() - t0, 1)), out)
    if not only:
        sc2 = dict(scene); sc2["objects"] = new_objs; sc2["made"] = time.strftime("%F %T"); sc2["check"] = "r1_check.py (size check + constrained re-fit)"
        jdump(sc2, SITE / "room1" / "scene_v2.json"); jdump(sc2, scene_p)
        mp = SITE / "room1" / "objects_meta.json"
        if not (SITE / "room1" / "objects_meta_v1.json").exists():
            shutil.copy(mp, SITE / "room1" / "objects_meta_v1.json")
        meta = json.loads((SITE / "room1" / "objects_meta_v1.json").read_text()); byid = {r["id"]: r for r in rows}
        for m in meta:
            r = byid.get(m["id"])
            if r:
                b = r["before"]; a = r.get("after")
                m.update(check=r["status"], check_flags=r["flags"], iou_vis=b["iou_vis_med"], viol=b["viol_med"], ratio_vis=b["ratio_vis_max"],
                         mesh2meas_cm=b["mesh2meas_med_cm"], n_check_views=r["n_views_used"],
                         iou_vis_after=a["iou_vis_med"] if a else None, ratio_vis_after=a["ratio_vis_max"] if a else None,
                         refit_scale_factor=r.get("refit_scale_factor"))
        jdump(meta, mp)
    print("DONE", summ, f"{time.time() - t0:.0f}s", flush=True)


if __name__ == "__main__":
    main()
