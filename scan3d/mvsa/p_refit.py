#!/usr/bin/env python3
"""mvsa plane_v1 step 1b (CPU): room1 surfaces re-fitted with pooled MVSA depth ('anchored refit') + snap-plane table per SAM segment.
Why: the verbatim re-run of r1_segs/r1_shell on MVSA (plane_v1/room1) gives many more own-plane segments but per-segment MVSA wall planes
scatter 4.7 deg (median) from the room1 surface vs 1.9 deg for FFS (p_segscatter.py), so the 3 deg / 3 cm grouping fragments walls
(25 -> 130 surfaces). Pooling MVSA points of many keyframes averages the per-frame warp, so:
  pts     : per SAM segment (r1_segs.seg_masks, 3-px eroded, vm): cross-view-checked MVSA px (depth_all_chk F == 1, every 2nd px) and BA2 sparse px.
  refit   : every room1 surface (room1_20261204 surfaces.json, 25) -> pooled MVSA points of its member segments (seg_assign >= 0; <= 1500
            per segment so frames weigh equally), start = room1 plane, 3x (inliers |d| < 3 cm -> LSQ); kept only if the change is < 5 deg and
            < 8 cm at the member centroid (else room1 plane kept, logged).
  new     : segments with no room1 surface whose MVSA own plane (plane_v1/room1 segs.npz) is within 5 deg of a same-group surface, median |d|
            of its MVSA points < 5 cm and >= 50 % of its points inside the surface extent (2 cm mask dilated 30 cm) -> joined (nearest |d|).
  snap plane per segment: 'global' = its (refit) surface plane if the segment's MVSA points have median |d| < max(5 cm, 2.5 % depth);
            else 'own' = the segment's own per-frame MVSA plane (plane_v1/room1 segs.npz own, RANSAC 2 cm), else none.
  check   : BA2 sparse px of member segments, |d| to room1 plane vs refit plane (independent of both FFS and MVSA dense depth).
Out: plane_v1/planes.npz (seg kf, j, cls, surf, kind 0 none / 1 global / 2 own, n, o), plane_v1/planes.json (table, counts).
  python p_refit.py
"""
import json, sys, time
from pathlib import Path
import cv2
import numpy as np

HERE = Path(__file__).resolve().parent; S = HERE.parent; sys.path.insert(0, str(S / "room1"))
import r1_common as RC
from r1_segs import seg_masks

OUT = S / "runs/mvsa_20261205/plane_v1"; CHK = S / "runs/mvsa_20261205/depth_all_chk"; R1 = RC.OUT


def ang(a, b):
    return float(np.degrees(np.arccos(np.clip(abs(a @ b), 0, 1))))


def main():
    t0 = time.time(); kf, T, K, W, H, vm = RC.cams(); rng = np.random.default_rng(0)
    A = np.load(R1 / "segs.npz"); B = np.load(OUT / "room1/segs.npz"); sa = np.load(R1 / "seg_assign.npz")["surf_of"].copy()
    SJ = json.loads((R1 / "surfaces.json").read_text()); SN = np.load(R1 / "surfaces.npz"); NS = len(SJ["surfaces"])
    segidx = {(int(k), int(j)): n for n, (k, j) in enumerate(zip(A["kf"], A["j"]))}; nseg = len(A["kf"])
    Pm = [None] * nseg; Pb = [None] * nseg; zmed = np.zeros(nseg); k7 = np.ones((7, 7), np.uint8); sub = np.zeros((H, W), bool); sub[::2, ::2] = True
    for ci, i in enumerate(kf):
        cls, inst, icls, sc = RC.planar_label(i, H, W); c = np.load(CHK / f"{i:05d}.npz"); Z = c["Z"].astype(np.float64); ok = (c["F"] == 1) & np.isfinite(Z)
        Zs = RC.sparse_load(i, H, W)
        for j, cc, m in seg_masks(i, H, W, cls, inst, icls):
            q = segidx[(int(i), int(j))]; me = cv2.erode(m.astype(np.uint8), k7).astype(bool) & vm
            ys, xs = np.nonzero(me & ok & sub)
            if len(ys) > 1500:
                s = rng.choice(len(ys), 1500, replace=False); ys, xs = ys[s], xs[s]
            Pm[q] = RC.backproject(ys, xs, Z[ys, xs], T[ci], K); zmed[q] = float(np.median(Z[ys, xs])) if len(ys) else 0
            ys, xs = np.nonzero(me & np.isfinite(Zs)); Pb[q] = RC.backproject(ys, xs, Zs[ys, xs], T[ci], K)
    print(f"points {time.time() - t0:.0f}s", flush=True)
    grp = np.array([RC.GROUP[int(c)] for c in A["cls"]])
    # extent masks (dilated 30 cm) for the 'new' test
    def in_ext(k, X):
        fr = SN[f"s{k}_frame"]; t1, t2, p0 = fr; u0, v0 = SN[f"s{k}_uv0"]; m = cv2.dilate(SN[f"s{k}_mask"].astype(np.uint8), np.ones((31, 31), np.uint8)).astype(bool)
        P = X - p0; iu = ((P @ t1 - u0) / 0.02).astype(int); iv = ((P @ t2 - v0) / 0.02).astype(int)
        okk = (iu >= 0) & (iv >= 0) & (iu < m.shape[1]) & (iv < m.shape[0]); r = np.zeros(len(X), bool); r[okk] = m[iv[okk], iu[okk]]; return r
    surf_n = np.zeros((NS, 3)); surf_o = np.zeros(NS); rows = []
    for s in SJ["surfaces"]:
        k = s["id"]; n0 = np.array(s["n"], float); o0 = float(s["o"]); mem = np.nonzero(sa == k)[0]
        P = np.concatenate([Pm[q] for q in mem if Pm[q] is not None and len(Pm[q])] or [np.zeros((0, 3))])
        Q = np.concatenate([Pb[q] for q in mem if Pb[q] is not None and len(Pb[q])] or [np.zeros((0, 3))])
        n, o = n0.copy(), o0
        for _ in range(3):
            inl = np.abs(P @ n + o) < 0.03
            if inl.sum() < 50:
                break
            n2, o2 = RC.lsq_plane(P[inl])
            if n2 @ n < 0:
                n2, o2 = -n2, -o2
            n, o = n2, float(o2)
        cen = P.mean(0) if len(P) else np.zeros(3); da = ang(n, n0); doff = abs((cen @ n + o) - (cen @ n0 + o0)) if len(P) else 0
        kept = len(P) >= 50 and da < 5 and doff < 0.08
        if not kept:
            n, o = n0, o0
        surf_n[k] = n; surf_o[k] = o
        def rms3(nn, oo):
            if len(P) == 0:
                return None, None
            d = P @ nn + oo; i3 = np.abs(d) < 0.03
            return round(float(np.sqrt(np.mean(d[i3] ** 2)) * 100), 2) if i3.any() else None, round(float(i3.mean()), 3)
        r0, s0 = rms3(n0, o0); r1, s1 = rms3(n, o)
        rows.append(dict(id=k, type=s["type"], n_seg=int(len(mem)), n_mvsa_pts=int(len(P)), refit_used=bool(kept), d_angle_deg=round(da, 2), d_off_cm=round(doff * 100, 2),
                         ffs_rms_cm_ffs=s["rms_cm"], mvsa_rms3_cm_room1plane=r0, mvsa_inl3_room1plane=s0, mvsa_rms3_cm_refit=r1, mvsa_inl3_refit=s1,
                         ba2_n=int(len(Q)), ba2_med_cm_room1plane=round(float(np.median(np.abs(Q @ n0 + o0)) * 100), 2) if len(Q) else None,
                         ba2_med_cm_refit=round(float(np.median(np.abs(Q @ n + o)) * 100), 2) if len(Q) else None))
    # new members
    surf = sa.copy(); newj = 0
    for q in np.nonzero((sa < 0) & B["own"].astype(bool))[0]:
        if Pm[q] is None or len(Pm[q]) < 50:
            continue
        nb = B["n"][q].astype(np.float64); best = None
        for k in range(NS):
            if RC.GROUP.get({"floor": 1, "wall": 2, "door": 2, "ceiling": 3}[SJ["surfaces"][k]["type"]]) != grp[q] or ang(nb, surf_n[k]) > 5:
                continue
            md = float(np.median(np.abs(Pm[q] @ surf_n[k] + surf_o[k])))
            if md < 0.05 and in_ext(k, Pm[q]).mean() >= 0.5 and (best is None or md < best[0]):
                best = (md, k)
        if best:
            surf[q] = best[1]; newj += 1
    # snap plane per segment
    kind = np.zeros(nseg, np.uint8); SNn = np.zeros((nseg, 3)); SNo = np.zeros(nseg)
    for q in range(nseg):
        if surf[q] >= 0 and Pm[q] is not None and len(Pm[q]) >= 20:
            md = float(np.median(np.abs(Pm[q] @ surf_n[surf[q]] + surf_o[surf[q]])))
            if md < max(0.05, 0.025 * zmed[q]):
                kind[q] = 1; SNn[q] = surf_n[surf[q]]; SNo[q] = surf_o[surf[q]]; continue
        if B["own"][q]:
            kind[q] = 2; SNn[q] = B["n"][q]; SNo[q] = B["o"][q]
    wall = grp == "wall"; apx = A["area_px"].astype(np.int64)
    sup = dict(before_own_plane_wall_segs=int((A["own"].astype(bool) & wall).sum()), after_own_plane_wall_segs=int((B["own"].astype(bool) & wall).sum()),
               wall_segs=int(wall.sum()), before_assigned_wall_px_share=round(float(apx[wall & (sa >= 0)].sum() / apx[wall].sum()), 4),
               after_assigned_wall_px_share=round(float(apx[wall & (surf >= 0)].sum() / apx[wall].sum()), 4), new_members=newj,
               snap_kind_wall_px_share={nm: round(float(apx[wall & (kind == c)].sum() / apx[wall].sum()), 4) for c, nm in ((1, "global"), (2, "own"), (0, "none"))},
               snap_kind_all_px_share={nm: round(float(apx[kind == c].sum() / apx.sum()), 4) for c, nm in ((1, "global"), (2, "own"), (0, "none"))},
               walls_surfaces_with_mvsa_support=int(sum(1 for r in rows if r["type"] in ("wall", "door") and r["n_mvsa_pts"] >= 200)),
               walls_surfaces_total=int(sum(1 for r in rows if r["type"] in ("wall", "door"))),
               walls_surfaces_with_ffs_ownpts=int(sum(1 for s in SJ["surfaces"] if s["type"] in ("wall", "door") and s["n_seg_own"] > 0)))
    np.savez_compressed(OUT / "planes.npz", kf=A["kf"], j=A["j"], cls=A["cls"], surf=surf, kind=kind, n=SNn, o=SNo, surf_n=surf_n, surf_o=surf_o)
    RC.jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, support=sup, surfaces=rows, runtime_s=round(time.time() - t0, 1),
                  inputs=dict(chk=str(CHK), room1=str(R1), verbatim=str(OUT / "room1"))), OUT / "planes.json")
    for r in rows:
        print(r)
    print("SUP", json.dumps(sup), flush=True)


if __name__ == "__main__":
    main()
