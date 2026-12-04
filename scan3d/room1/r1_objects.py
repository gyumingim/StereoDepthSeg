#!/usr/bin/env python3
"""room1 phase B step 5 (2026-12-04): object instances from SAM 3.1 furniture masks, grouped across keyframes by 3D overlap. CPU.
  instances : c05pl/sam_furn masks (score >= .4) of label groups box / cabinet(+locker, refrigerator) / shelf(+bookshelf) / desk(+table) / chair /
              monitor (whiteboard skipped: planar wall item); mask >= 400 px; FFS F == 1 px inside the 2-px-eroded mask -> world (BA2);
              >= 60 FFS points; cleaned = largest 3 cm voxel 26-connected component.
  grouping  : per label group, instances sorted by point count; an instance joins an object if >= 40 % of its 5 cm voxels are in the object's
              voxel union, its size (bbox diagonal) is within x0.5..x2 of the object's, and the object has no instance from that keyframe yet.
  cleanup   : 'group masks' (object containing >= 2 other same-group objects' voxels >= 70 %) dropped; keep n_views >= 2, bbox max >= 8 cm,
              >= 1 view not touching the frame border; shelf/cabinet objects larger than 1.6 m are listed but not sent to SAM 3D (huge).
  dedupe    : within one keyframe, same-group masks with IoU > 0.8 (e.g. desk + table prompts on one desk) -> higher score only.
  SAM 3D    : sent if label box/cabinet/chair/monitor, or (desk/shelf) whose 2nd measured size >= 15 cm (else the FFS points are just an edge).
  scope     : objects with >= 1 view in keyframes 0..1000 (shelf area).
  best view : max  mask_px * completeness, views touching the border excluded; completeness = share of the object's points (all views) that
              project into the (3-px dilated) mask among those projecting into the image and not hidden by FFS depth (> 5 cm in front).
Out: OUT/objects.json (table), OUT/objects/obj_XXX_pts.npy (measured world points), OUT/s3d_boxes.json (n, kf, j for s3d_run.py).
  py.sh r1_objects.py
"""
import json, time
import cv2
import numpy as np
from scipy import ndimage
from r1_common import *  # noqa

LG = {"box": "box", "cabinet": "cabinet", "locker": "cabinet", "refrigerator": "cabinet", "shelf": "shelf", "bookshelf": "shelf",
      "desk": "desk", "table": "desk", "chair": "chair", "monitor": "monitor"}
KF_MAX = 1000; HUGE = 1.6


def clean(P):
    k = np.floor(P / 0.03).astype(np.int64); k0 = k.min(0); kk = k - k0; dims = kk.max(0) + 1
    if np.prod(dims) > 3e7:
        return P
    g = np.zeros(dims, bool); g[kk[:, 0], kk[:, 1], kk[:, 2]] = True
    lab, nl = ndimage.label(g, np.ones((3, 3, 3)))
    if nl <= 1:
        return P
    cnt = np.bincount(lab[kk[:, 0], kk[:, 1], kk[:, 2]]); cnt[0] = 0
    return P[lab[kk[:, 0], kk[:, 1], kk[:, 2]] == np.argmax(cnt)]


def vkeys(P, v=0.05):
    return set(map(tuple, np.floor(P / v).astype(np.int64)))


def main():
    t0 = time.time(); kf, T, K, W, H, vm = cams(); rng = np.random.default_rng(0)
    inst = []; ker = np.ones((5, 5), np.uint8)
    for ci, i in enumerate(kf):
        M, pr, sc = load_masks(SAM_FURN, i, W)
        if not len(pr):
            continue
        Z, mt = ffs_load(i)
        dup = set()   # same object found by two prompts in one keyframe (e.g. desk + table): mask IoU > 0.8 within a group -> keep higher score
        for a in range(len(pr)):
            for b in range(len(pr)):
                if a != b and LG.get(pr[a]) is not None and LG.get(pr[a]) == LG.get(pr[b]) and (sc[b], b) > (sc[a], a):
                    inter = (M[a] & M[b]).sum()
                    if inter > 0.8 * (M[a] | M[b]).sum():
                        dup.add(a)
        for j in range(len(pr)):
            g = LG.get(pr[j])
            if g is None or j in dup or M[j].sum() < 400:
                continue
            m = M[j]; me = cv2.erode(m.astype(np.uint8), ker).astype(bool) & mt & vm
            ys, xs = np.nonzero(me)
            if len(ys) < 60:
                continue
            P = clean(backproject(ys, xs, Z[ys, xs], T[ci], K))
            if len(P) < 60:
                continue
            P = P[vox_idx(P, 0.01)]
            if len(P) > 3000:
                P = P[rng.choice(len(P), 3000, replace=False)]
            yy, xx = np.nonzero(m); border = bool(yy.min() <= 3 or xx.min() <= 3 or yy.max() >= H - 4 or xx.max() >= W - 4)
            lo, hi = np.percentile(P, 5, 0), np.percentile(P, 95, 0)
            inst.append(dict(ci=ci, kf=int(i), j=j, label=pr[j], g=g, score=float(sc[j]), px=int(m.sum()), border=border, P=P,
                             keys=vkeys(P), diag=float(np.linalg.norm(hi - lo))))
        if ci % 100 == 0:
            print(f"inst {ci}/{len(kf)} n {len(inst)} {time.time() - t0:.0f}s", flush=True)
    print(f"instances {len(inst)} {time.time() - t0:.0f}s", flush=True)
    # grouping
    objs = []
    for q in sorted(range(len(inst)), key=lambda q: -len(inst[q]["P"])):
        I = inst[q]; best = None; bov = 0.4
        for o in objs:
            if o["g"] != I["g"] or I["kf"] in o["kfs"]:
                continue
            if not (0.5 <= I["diag"] / max(o["diag"], 1e-3) <= 2.0):
                continue
            ov = len(I["keys"] & o["keys"]) / max(1, len(I["keys"]))
            if ov >= bov:
                best, bov = o, ov
        if best is None:
            objs.append(dict(g=I["g"], members=[q], kfs={I["kf"]}, keys=set(I["keys"]), diag=I["diag"]))
        else:
            best["members"].append(q); best["kfs"].add(I["kf"]); best["keys"] |= I["keys"]
    print(f"objects raw {len(objs)}", flush=True)
    # containers (group masks)
    for o in objs:
        o["drop"] = None
    for a, A in enumerate(objs):
        inside = [b for b, B in enumerate(objs) if b != a and B["g"] == A["g"] and len(B["keys"]) < len(A["keys"]) and len(B["keys"] & A["keys"]) >= 0.7 * len(B["keys"])]
        if len(inside) >= 2:
            A["drop"] = f"group mask (contains {len(inside)} objects)"
    up = np.array(json.loads((OUT / "surfaces.json").read_text())["up"])
    rows = []; (OUT / "objects").mkdir(exist_ok=True); boxes = []
    for o in objs:
        mem = [inst[q] for q in o["members"]]; P = np.concatenate([m["P"] for m in mem]); P = P[vox_idx(P, 0.01)]
        # gravity-aligned box: up + PCA of horizontal spread
        h = P @ up; Q = P - np.outer(h, up); c = Q.mean(0); _, _, vt = np.linalg.svd(Q - c, full_matrices=False)
        a1 = vt[0] - (vt[0] @ up) * up; a1 /= np.linalg.norm(a1); a2 = np.cross(up, a1)
        size = [float(np.percentile(P @ ax, 97) - np.percentile(P @ ax, 3)) for ax in (a1, a2, up)]
        nv = len(o["kfs"]); in_scope = min(o["kfs"]) <= KF_MAX; nob = sum(1 for m in mem if not m["border"])
        drop = o["drop"]
        if drop is None and nv < 2:
            drop = "1 view"
        if drop is None and max(size) < 0.08:
            drop = "tiny (< 8 cm)"
        if drop is None and nob == 0:
            drop = "edge-cut in every view"
        huge = o["g"] in ("shelf", "cabinet") and max(size) > HUGE
        rows.append(dict(g=o["g"], labels=sorted({m["label"] for m in mem}), n_views=nv, n_views_unclipped=nob, kf_min=min(o["kfs"]), kf_max=max(o["kfs"]),
                         in_scope=bool(in_scope), size_m=[round(s, 3) for s in size], centroid=np.round(P.mean(0), 3).tolist(), n_points=int(len(P)),
                         drop=drop, huge=bool(huge), _P=P, _mem=o["members"]))
    keep = [r for r in rows if r["in_scope"]]
    keep.sort(key=lambda r: (r["drop"] is not None, -r["n_views"] * r["n_points"]))
    out = []
    for oid, r in enumerate(keep):
        r["id"] = oid; P = r.pop("_P"); memq = r.pop("_mem")
        if r["drop"] is None:
            np.save(OUT / "objects" / f"obj_{oid:03d}_pts.npy", P.astype(np.float32))
            # best view
            Ps = P[rng.choice(len(P), min(2000, len(P)), replace=False)]; bests = []
            for q in memq:
                I = inst[q]
                if I["border"]:
                    continue
                ci = I["ci"]; Mi, _, _ = load_masks(SAM_FURN, I["kf"], W); m = cv2.dilate(Mi[I["j"]].astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
                z, x, y = project_f(Ps, T[ci], K); ok = (z > 0.1) & (x >= 0) & (x < W - 0.5) & (y >= 0) & (y < H - 0.5)
                xi = np.round(x[ok]).astype(int).clip(0, W - 1); yi = np.round(y[ok]).astype(int).clip(0, H - 1)
                Zf, mtf = ffs_load(I["kf"]); hid = mtf[yi, xi] & (Zf[yi, xi] < z[ok] - 0.05)
                vis = ~hid; comp = float((m[yi, xi] & vis).sum() / max(1, vis.sum()))
                bests.append((I["px"] * comp, I["kf"], I["j"], I["px"], comp, I["label"], I["score"]))
            bests.sort(reverse=True); b = bests[0]
            r.update(best_kf=b[1], best_j=b[2], best_px=b[3], best_completeness=round(b[4], 3), best_label=b[5], best_score=round(b[6], 3))
            ss = sorted(r["size_m"])
            r["sam3d"] = bool(not r["huge"] and (r["g"] in ("box", "cabinet", "chair", "monitor") or ss[1] >= 0.15))
            if not r["sam3d"]:
                r["sam3d_skip"] = "huge" if r["huge"] else "measured points are only a thin edge (2nd size < 15 cm)"
            if r["sam3d"]:
                boxes.append(dict(n=oid, kf=b[1], j=b[2], label=b[5], score=b[6]))
        out.append(r)
    res = dict(made=time.strftime("%F %T"), script=__file__, inputs=[str(SAM_FURN), str(FFS), str(DUMP / "cams.npz")], n_instances=len(inst),
               n_objects_all=len(rows), n_in_scope=len(keep), n_kept=sum(1 for r in keep if r["drop"] is None),
               n_sent_to_sam3d=len(boxes), dropped={d: sum(1 for r in keep if r["drop"] == d) for d in sorted({str(r["drop"]) for r in keep})},
               huge_not_sent=[r["id"] for r in keep if r["drop"] is None and r["huge"]],
               not_sent=[(r["id"], r["g"], r.get("sam3d_skip")) for r in keep if r["drop"] is None and not r.get("sam3d")], scope=f"objects with >= 1 view in kf <= {KF_MAX}",
               objects=out, runtime_s=round(time.time() - t0, 1))
    jdump(res, OUT / "objects.json"); jdump(boxes, OUT / "s3d_boxes.json")
    print("DONE", {k: v for k, v in res.items() if k not in ("objects",)}, flush=True)


if __name__ == "__main__":
    main()
