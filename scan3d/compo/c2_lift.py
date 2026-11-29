#!/usr/bin/env python3
"""compo step 2 (CPU): per object, lift seg2 masks with measured depth and ba2 poses (pre-processing data, saved before any fit).
  fit points  = fused FFS (ffsonly_ba2/fused, F==1) inside the 3 px eroded mask, all 24 desk kf, cleaned (largest 3 cm cluster)
  eval points = gold FFS (eval2/ref/gold_ffs.npz, 480x270, independent) inside the eroded mask, x global gold->fused scale (region.json
                sanity median, one number for the whole window), gross filter: within 5 cm of the cleaned fit cloud
  crops       = 4 RGBA crops (mask = alpha) from the kf with the largest unclipped masks, spread over the window (TRELLIS input)
  scan piece  = baseline (w9) faces in R that are the first ray hit inside the object's (uneroded) mask in >= 2 desk kf (480x270 cast)
out: obj/<name>/points.npz, crop_*.png, scan_piece.npz, obj/lift.json"""
import json, sys

import cv2
import numpy as np
from scipy.spatial import cKDTree

from common import OUT, img, fused, gold, lift, desk_kf, now, wjson

SEG = OUT / (sys.argv[1] if len(sys.argv) > 1 else "seg2")


def clean(P, eps=0.03):
    import open3d as o3d
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    pc, _ = pc.remove_statistical_outlier(20, 2.0); Q = np.asarray(pc.points)
    lab = np.array(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(Q)).cluster_dbscan(eps, 10))
    if (lab >= 0).sum() == 0:
        return Q
    big = np.bincount(lab[lab >= 0]).argmax(); return Q[lab == big]


def main():
    reg = json.loads((OUT / "region.json").read_text()); s = json.loads((SEG / "seg.json").read_text())
    kfs, TT, K, W, H, sel = desk_kf(); names = s["names"]; ci = dict(zip(kfs, sel))
    gscale = 1.0 / (1.0 + reg["sanity"]["gold_minus_fused_rel"]["median"])
    base = np.load(OUT / "baseline_R.npz"); BV, BF = base["V"], base["F"]; BC = BV[BF].mean(1)
    LAB = {k: cv2.imread(str(SEG / "labels" / f"{k:05d}.png"), 0) for k in kfs}
    ker = np.ones((7, 7), np.uint8); info = {}
    import open3d as o3d
    sc = o3d.t.geometry.RaycastingScene(nthreads=8); sc.add_triangles(o3d.core.Tensor(BV.astype(np.float32)), o3d.core.Tensor(BF.astype(np.uint32)))
    w2, h2 = W // 2, H // 2; vv, uu = np.mgrid[0:h2, 0:w2]
    ray = np.stack([(uu + 0.5 - K[0, 2] / 2) / (K[0, 0] / 2), (vv + 0.5 - K[1, 2] / 2) / (K[1, 1] / 2), np.ones((h2, w2))], -1).reshape(-1, 3)
    HIT = {}
    for k in kfs:
        T = TT[k]; d = ray @ T[:3, :3].T
        r = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(T[:3, 3], d.shape), d], 1).astype(np.float32)), nthreads=8)
        HIT[k] = r["primitive_ids"].numpy().astype(np.int64)
    for oi, nm in enumerate(names):
        od = OUT / "obj" / nm; od.mkdir(parents=True, exist_ok=True)
        Pf, Pg, Kf, Kg, areas = [], [], [], [], {}
        for k in kfs:
            m = cv2.erode((LAB[k] == oi + 1).astype(np.uint8), ker).astype(bool); areas[k] = int(m.sum())
            if m.sum() < 50:
                continue
            p = lift(fused(k), K, TT[k], m); Pf.append(p); Kf.append(np.full(len(p), k))
            mg = cv2.resize(m.astype(np.uint8), (W // 2, H // 2), interpolation=cv2.INTER_NEAREST).astype(bool)
            q = lift(gold(ci[k]) * gscale, K, TT[k], mg, scale=2.0); Pg.append(q); Kg.append(np.full(len(q), k))
        # scan piece (independent of depth coverage)
        votes = np.zeros(len(BF), np.int32)
        for k in kfs:
            mg = cv2.resize((LAB[k] == oi + 1).astype(np.uint8), (w2, h2), interpolation=cv2.INTER_NEAREST).reshape(-1).astype(bool)
            pid = HIT[k][mg]; pid = np.unique(pid[pid < len(BF)]); votes[pid] += 1
        fsel = np.nonzero(votes >= 2)[0]; np.savez_compressed(od / "scan_piece.npz", face_rows=fsel, votes=votes[fsel])
        cat = lambda L, n: np.concatenate(L) if L else np.zeros((0, n))  # noqa: E731
        Pf = cat(Pf, 3); Pg = cat(Pg, 3); Kf = cat(Kf, 1).ravel() if Kf else np.zeros(0); Kg = cat(Kg, 1).ravel() if Kg else np.zeros(0)
        if len(Pf) < 200:
            np.savez_compressed(od / "points.npz", fit=np.zeros((0, 3)), gold=np.zeros((0, 3)), fit_raw=Pf, gold_raw=Pg)
            info[nm] = dict(n_fit_raw=int(len(Pf)), n_fit=0, n_gold_raw=int(len(Pg)), n_gold=0, scan_piece_faces=int(len(fsel)),
                            note="no measured (fused F==1) depth inside the mask in the desk window -> cannot fit to measured depth")
            print(nm, "NO DEPTH", len(Pf), len(fsel), flush=True); continue
        C = clean(Pf[::2] if len(Pf) > 400000 else Pf)
        tr = cKDTree(C); keepf = tr.query(Pf, distance_upper_bound=0.015)[0] < 0.015
        keepg = tr.query(Pg, distance_upper_bound=0.05)[0] < 0.05
        np.savez_compressed(od / "points.npz", fit=Pf[keepf], fit_kf=Kf[keepf], fit_raw=Pf, fit_raw_kf=Kf, gold=Pg[keepg], gold_kf=Kg[keepg],
                            gold_raw=Pg, gold_raw_kf=Kg)
        # crops: 4 largest unclipped masks, at least 3 kf apart
        cand = []
        for k in kfs:
            m = LAB[k] == oi + 1
            if m.sum() < 400:
                continue
            ys, xs = np.nonzero(m); x0, x1, y0, y1 = xs.min(), xs.max(), ys.min(), ys.max()
            clipped = x0 < 3 or y0 < 3 or x1 > W - 4 or y1 > H - 4
            cand.append((clipped, -m.sum(), k, (x0, x1, y0, y1)))
        cand.sort(); pick = []
        for c in cand:
            if all(abs(kfs.index(c[2]) - kfs.index(p[2])) >= 3 for p in pick):
                pick.append(c)
            if len(pick) == 4:
                break
        crops = []
        for j, (cl, na, k, (x0, x1, y0, y1)) in enumerate(pick):
            m = (LAB[k] == oi + 1).astype(np.uint8) * 255; im = img(k)
            side = int(max(x1 - x0, y1 - y0) * 1.15) + 8; cx, cy = (x0 + x1) // 2, (y0 + y1) // 2
            pad = side; imp = cv2.copyMakeBorder(im, pad, pad, pad, pad, cv2.BORDER_CONSTANT); mp = cv2.copyMakeBorder(m, pad, pad, pad, pad, cv2.BORDER_CONSTANT)
            a0, b0 = cy - side // 2 + pad, cx - side // 2 + pad
            rgba = np.dstack([imp[a0:a0 + side, b0:b0 + side], mp[a0:a0 + side, b0:b0 + side]])
            cv2.imwrite(str(od / f"crop_{j}_{k}.png"), rgba); crops.append(dict(kf=int(k), clipped=bool(cl), area=int(-na)))
        info[nm] = dict(n_fit_raw=int(len(Pf)), n_fit=int(keepf.sum()), n_gold_raw=int(len(Pg)), n_gold=int(keepg.sum()),
                        kf_with_mask=int(sum(a >= 50 for a in areas.values())), crops=crops, scan_piece_faces=int(len(fsel)),
                        fit_extent_m=(np.percentile(Pf[keepf], 98, 0) - np.percentile(Pf[keepf], 2, 0)).round(3).tolist())
        print(nm, info[nm]["n_fit"], info[nm]["n_gold"], len(fsel), info[nm]["fit_extent_m"], flush=True)
    wjson(OUT / "obj" / "lift.json", dict(made=now(), seg=str(SEG), gold_scale=gscale, mask_erode_px=3,
                                          rules=__doc__, objects=info))


if __name__ == "__main__":
    main()
