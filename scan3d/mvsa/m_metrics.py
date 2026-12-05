#!/usr/bin/env python3
"""mvsa_20261205 metrics (CPU). Same test keyframes for every method (m_run_mvsa.test_set: 26 evenly spread + kf 625 1618 819 3299).
Methods: FFS (ffsonly_ba3 F == 1), MOGE (c05b3r fused_moge3br_vitg, F 1|2 = FFS + cleaned MoGe-3 fill), MVSA (m_run_mvsa output Z),
         DA3 (m_run_da3 output, if present).  Valid = finite, Z > 0.05, Z <= 8 m, inside the 7x7-eroded undistortion mask vm.
(a) BA2 sparse (w5/sparse) relative depth error |D - Zb| / Zb pooled over px: subsets all / FFS-empty (~FFS valid) / SAM wall (cls wall,
    room1 planar_label) / wall & FFS-empty.  'own' = each method on its own valid px; 'common' = px valid for MOGE, MVSA (and DA3).
(b) coverage = valid px / vm px (mean over frames), also inside SAM wall masks (pooled px sum / sum, frames without wall add nothing); 'checked' coverage = valid AND agreeing (< 3 %) with
    >= 2 of the 4 neighbour views (kf-order +-1, +-2) under (c) — same rule for every method.
(c) cross-view: every 2nd px (x, y) of the target, back-projected with its depth + BA2 pose, projected into neighbour j (+-1, +-2)
    (nearest px, z > 0.1), rel = |z_proj - D_j| / D_j where D_j valid; pooled median / p90; also restricted to target FFS-empty px.
    MVSA/FFS/MOGE neighbours = that method's own map of the neighbour; DA3 neighbours = the same DA3 window (ZN) (caveat: joint window).
(d) flatness (common = px valid for every non-FFS method): room1 segments (r1_segs.seg_masks, 3-px eroded, vm) with an assigned room1 surface (seg_assign + surfaces.json n, o):
    |n.P + o| (cm) of back-projected valid px; RMS / median / share < 2 cm per class (wall incl. door, floor, ceiling), own and FFS-empty px.
    Caveat: the room1 planes were fitted from FFS + BA2 points (favours FFS-consistent depth).
(e) flying px: (e1) c05p rule — FFS depth-edge band (FFS 3x3 max/min > 1.05, 7x7 dilated, 9x9 front/back ratio > 1.05); a method px in
    the band is flying if > 3 % from both the FFS front (9x9 min) and back (9x9 max).  (e2) self rule — the method's own edge px (3x3 max/min
    > 1.05 of its valid depth) that are > 3 % from both its own 9x9 min and 9x9 max (= mixed / interpolated depths), share of own edge px.
  python m_metrics.py OUT_DIR(=runs/mvsa_20261205) MVSA_DIR [DA3_DIR] [NAME=DIR ...]   (NAME=DIR: extra MVSA-like method, own neighbours)
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "room1"))
from m_common import *  # noqa
from m_run_mvsa import test_set
import r1_common as RC
from r1_segs import seg_masks

ZMAX = 8.0; TOLC = 0.03; NB = (-2, -1, 1, 2)


def valid(Z, vm):
    return np.isfinite(Z) & (Z > 0.05) & (Z <= ZMAX) & vm


def st(a):
    a = np.concatenate(a) if isinstance(a, list) and len(a) else np.asarray(a)
    if a is None or len(a) == 0:
        return dict(n=0)
    return dict(median=round(float(np.median(a)), 5), p90=round(float(np.percentile(a, 90)), 5), n=int(len(a)))


def ratio3(D, v, k=3):
    mx = cv2.dilate(np.where(v, D, 0).astype(np.float32), np.ones((k, k), np.uint8))
    mn = cv2.erode(np.where(v, D, 1e9).astype(np.float32), np.ones((k, k), np.uint8))
    return mx, mn


def main():
    outd = Path(sys.argv[1]); mvd = Path(sys.argv[2]); dad = Path(sys.argv[3]) if len(sys.argv) > 3 and "=" not in sys.argv[3] and Path(sys.argv[3]).exists() else None
    EX = {a.split("=", 1)[0]: Path(a.split("=", 1)[1]) for a in sys.argv[3:] if "=" in a}   # extra MVSA-like methods NAME=DIR (Z, NaN invalid)
    t0 = time.time(); kf, T, K, W, H, vm = cams(); pos = {int(i): n for n, i in enumerate(kf)}
    tests = test_set(kf); M = ["FFS", "MOGE", "MVSA"] + (["DA3"] if dad else []) + list(EX)
    seg = np.load(RC.OUT / "segs.npz"); sa = np.load(RC.OUT / "seg_assign.npz")["surf_of"]
    surf = {s["id"]: s for s in json.loads((RC.OUT / "surfaces.json").read_text())["surfaces"]}
    segidx = {(int(k), int(j)): n for n, (k, j) in enumerate(zip(seg["kf"], seg["j"]))}
    GN = {1: "floor", 2: "wall", 3: "ceiling", 4: "wall"}

    def load(m, i, nb_of=None):
        if m == "FFS":
            Z, _ = ffs(i)
        elif m == "MOGE":
            Z, v = mogef(i); Z = np.where(v, Z, np.nan)
        elif m == "MVSA":
            Z = np.load(mvd / f"{i:05d}.npz")["Z"].astype(np.float64)
        elif m in EX:
            Z = np.load(EX[m] / f"{i:05d}.npz")["Z"].astype(np.float64)
        else:
            if nb_of is None:
                Z = np.load(dad / f"{i:05d}.npz")["Z"].astype(np.float64)
            else:
                f = np.load(dad / f"{nb_of:05d}.npz"); ids = [int(x) for x in f["ids"]]
                Z = f["ZN"][ids.index(i)].astype(np.float64) if i in ids else np.full((H, W), np.nan)  # window shifted at the sequence ends
        if m == "FFS":
            Z = np.where(_, Z, np.nan)
        return Z
    A = {m: {k: [] for k in ["all", "ffs_empty", "wall", "wall_ffs_empty"]} for m in M}
    Ac = {m: {k: [] for k in ["all", "ffs_empty", "wall", "wall_ffs_empty"]} for m in M}
    COV = {m: dict(cov=[], cov_wall=[], checked=[], checked_wall=[], checked_ffs_empty=[]) for m in M}
    CV = {m: dict(all=[], ffs_empty=[], common=[]) for m in M}
    FL = {m: {c: dict(all=[], ffs_empty=[], common=[], common_ffs_empty=[]) for c in ["wall", "floor", "ceiling"]} for m in M}; FW = {m: [] for m in M}
    FLY = {m: dict(e1=[0, 0], e2=[0, 0]) for m in M}; per = []
    sub = np.zeros((H, W), bool); sub[::2, ::2] = True; k9 = np.ones((9, 9), np.uint8); k7 = np.ones((7, 7), np.uint8)
    for i in tests:
        ci = pos[i]; Zf, mt = ffs(i); mt &= vm; Zb = sparse(i, H, W); okb = np.isfinite(Zb) & vm
        cls, inst, icls, sc = RC.planar_label(i, H, W); wall = (cls == 2)
        D = {m: load(m, i) for m in M}; V = {m: valid(D[m], vm) for m in M}
        common = np.ones((H, W), bool)
        for m in M:
            if m != "FFS":
                common &= V[m]
        row = dict(kf=i, ffs_cov=round(float(mt.sum() / vm.sum()), 4), wall_share=round(float((wall & vm).sum() / vm.sum()), 4), n_ba=int(okb.sum()))
        subsets = dict(all=okb, ffs_empty=okb & ~mt, wall=okb & wall, wall_ffs_empty=okb & wall & ~mt)
        for m in M:
            e = np.abs(D[m] - Zb) / Zb
            for k, s in subsets.items():
                A[m][k].append(e[s & V[m]]); Ac[m][k].append(e[s & common])
            row[f"ba_{m}"] = round(float(np.median(e[okb & V[m]])), 4) if (okb & V[m]).any() else None
            row[f"ba_fe_{m}"] = round(float(np.median(e[okb & V[m] & ~mt])), 4) if (okb & V[m] & ~mt).any() else None
            COV[m]["cov"].append(V[m].sum() / vm.sum()); COV[m]["cov_wall"].append(((V[m] & wall).sum(), (wall & vm).sum()))
            row[f"cov_{m}"] = round(float(V[m].sum() / vm.sum()), 4)
        # (c) cross-view
        for m in M:
            agree = np.zeros((H, W), np.uint8); ys, xs = np.nonzero(V[m] & sub)
            P = backproject(ys, xs, D[m][ys, xs], T[ci], K); fe = ~mt[ys, xs]; cm = common[ys, xs]; rels = []
            for d in NB:
                cj = ci + d
                if not (0 <= cj < len(kf)):
                    continue
                j = int(kf[cj]); Dj = load(m, j, nb_of=i if m == "DA3" else None); Vj = valid(Dj, vm)
                Pb = (P - T[cj][:3, 3]) @ T[cj][:3, :3]; z = Pb[:, 2]; zs = np.where(z > 0.1, z, 1)
                u = np.round(Pb[:, 0] / zs * K[0, 0] + K[0, 2]).astype(int); v = np.round(Pb[:, 1] / zs * K[1, 1] + K[1, 2]).astype(int)
                ok = (z > 0.1) & (u >= 0) & (u < W) & (v >= 0) & (v < H); ok[ok] = Vj[v[ok], u[ok]]
                r = np.abs(z[ok] - Dj[v[ok], u[ok]]) / Dj[v[ok], u[ok]]
                CV[m]["all"].append(r); CV[m]["ffs_empty"].append(r[fe[ok]]); CV[m]["common"].append(r[cm[ok]])
                g = np.zeros(len(ys), bool); g[np.nonzero(ok)[0][r < TOLC]] = True; agree[ys[g], xs[g]] += 1; rels.append(r)
            chk = (agree >= 2); den = (vm & sub).sum()
            COV[m]["checked"].append(chk.sum() / den); COV[m]["checked_wall"].append(((chk & wall).sum(), (wall & vm & sub).sum()))
            COV[m]["checked_ffs_empty"].append(((chk & ~mt).sum(), (~mt & vm & sub).sum()))
            row[f"cv_{m}"] = round(float(np.median(np.concatenate(rels))), 4) if rels and sum(len(x) for x in rels) else None
        # (d) flatness
        segs = seg_masks(i, H, W, cls, inst, icls)
        for j, c, msk in segs:
            n_ = segidx.get((i, int(j)))
            if n_ is None or sa[n_] < 0 or sa[n_] not in surf:
                continue
            s = surf[int(sa[n_])]; nn = np.array(s["n"], float); oo = float(s["o"])
            me = cv2.erode(msk.astype(np.uint8), k7).astype(bool) & vm
            for m in M:
                ys, xs = np.nonzero(me & V[m])
                if len(ys) == 0:
                    continue
                dd = np.abs(backproject(ys, xs, D[m][ys, xs], T[ci], K) @ nn + oo) * 100
                FL[m][GN[c]]["all"].append(dd); FL[m][GN[c]]["ffs_empty"].append(dd[~mt[ys, xs]])
                cc = common[ys, xs]; FL[m][GN[c]]["common"].append(dd[cc]); FL[m][GN[c]]["common_ffs_empty"].append(dd[cc & ~mt[ys, xs]])
                if GN[c] == "wall":
                    FW[m].append(dd)
        for m in M:
            row[f"wallflat_med_cm_{m}"] = round(float(np.median(np.concatenate(FW[m]))), 3) if FW[m] else None
        FW = {m: [] for m in M}
        # (e) flying
        mx3, mn3 = ratio3(np.where(mt, Zf, 0), mt); edge = mt & (mx3 / np.maximum(mn3, 1e-6) > 1.05)
        band = cv2.dilate(edge.astype(np.uint8), k7).astype(bool)
        front = cv2.erode(np.where(mt, Zf, 1e9).astype(np.float32), k9); back = cv2.dilate(np.where(mt, Zf, 0).astype(np.float32), k9)
        okfb = band & (front < 1e8) & (back / np.maximum(front, 1e-6) > 1.05)
        for m in M:
            Pm = D[m]; cnt = okfb & V[m]
            off = (np.abs(Pm - front) / front > 0.03) & (np.abs(Pm - back) / np.maximum(back, 1e-6) > 0.03)
            FLY[m]["e1"][0] += int((off & cnt).sum()); FLY[m]["e1"][1] += int(cnt.sum())
            a3, b3 = ratio3(Pm, V[m]); e2 = V[m] & (a3 / np.maximum(b3, 1e-6) > 1.05)
            a9 = cv2.dilate(np.where(V[m], Pm, 0).astype(np.float32), k9); b9 = cv2.erode(np.where(V[m], Pm, 1e9).astype(np.float32), k9)
            mixed = e2 & (np.abs(Pm - b9) / b9 > 0.03) & (np.abs(Pm - a9) / np.maximum(a9, 1e-6) > 0.03)
            FLY[m]["e2"][0] += int(mixed.sum()); FLY[m]["e2"][1] += int(e2.sum())
        per.append(row); print(json.dumps(row), flush=True)

    def flst(a):
        a = np.concatenate(a) if a else np.zeros(0)
        return dict(n=int(len(a))) if len(a) == 0 else dict(rms_cm=round(float(np.sqrt(np.mean(a ** 2))), 3), median_cm=round(float(np.median(a)), 3),
                                                             within_2cm=round(float((a < 2).mean()), 4), n=int(len(a)))
    res = {}
    for m in M:
        res[m] = dict(ba_own={k: st(v) for k, v in A[m].items()}, ba_common={k: st(v) for k, v in Ac[m].items()},
                      coverage={k: round(float(np.mean(v)) if not isinstance(v[0], tuple) else float(sum(a for a, _ in v) / max(sum(b for _, b in v), 1)), 4) for k, v in COV[m].items()},
                      crossview={k: st(v) for k, v in CV[m].items()},
                      flatness={c: {k: flst(v) for k, v in d.items()} for c, d in FL[m].items()},
                      flying_e1=round(FLY[m]["e1"][0] / max(FLY[m]["e1"][1], 1), 4), flying_e1_n=FLY[m]["e1"][1],
                      flying_e2=round(FLY[m]["e2"][0] / max(FLY[m]["e2"][1], 1), 4), flying_e2_n=FLY[m]["e2"][1])
    J = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, tests=tests, methods=M,
             inputs=dict(ffs=str(FFS), moge=str(MOGEF), mvsa=str(mvd), da3=str(dad), extra={k: str(v) for k, v in EX.items()}, sparse=str(SPARSE), dump=str(DUMP), room1=str(RC.OUT)),
             mvsa_meta=json.loads((mvd / "meta.json").read_text()) if (mvd / "meta.json").exists() else None,
             da3_meta=json.loads((dad / "meta.json").read_text()) if dad and (dad / "meta.json").exists() else None,
             results=res, runtime_s=round(time.time() - t0, 1))
    jdump(J, outd / "metrics.json"); jdump(per, outd / "metrics_per_frame.json")
    for m in M:
        r = res[m]
        print(m, "BA all", r["ba_own"]["all"], "fe", r["ba_own"]["ffs_empty"], "wall_fe", r["ba_own"]["wall_ffs_empty"], "cov", r["coverage"],
              "cv", r["crossview"]["all"], "fly", r["flying_e1"], r["flying_e2"], flush=True)


if __name__ == "__main__":
    main()
