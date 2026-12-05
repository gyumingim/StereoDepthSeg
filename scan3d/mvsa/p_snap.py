#!/usr/bin/env python3
"""mvsa plane_v1 steps 2-3 (CPU): MVSA depth + plane snapping + SAM-instance edge cleanup, every dump_ba keyframe.
Input per keyframe: MVSA depth_all_chk (Z = raw MVSA valid, F = cross-view checked: >= 2 of 4 neighbours within 3 %), SAM 3.1 planar
instances (c05pl/sam_masks via r1_common.planar_label), furniture instances (c05pl/sam_furn, thr .4), person (room1 sam_extra),
snap planes per SAM segment (plane_v1/planes.npz, p_refit.py: 'global' refit room1 surface or the segment's own per-frame MVSA plane).
 (2) snap : inside every planar SAM segment that has a snap plane (r1_segs.seg_masks = SAM instance minus furniture/person union dilated
            15x15 (7 px) minus windows, >= 1500 px), plane depth zp = ray x plane; if |Z - zp| < thr = max(5 cm, 2.5 % zp) -> Z = zp ('snapped'),
            else Z kept ('far': something real in front / behind, logged).
 (3) edges: label map = planar instance (raw SAM, 1 + j) overwritten by furniture (1000 + j, highest score) and person (2000 + j);
            boundary = 4-neighbour label change where both sides are labelled, or an object label next to unlabelled px; band = boundary
            dilated by a 11x11 ellipse (5 px). For a band px of label l: own estimate E = plane depth if l is a planar instance whose segment
            has a snap plane, else robust local fill = mean of l's interior px (label l, outside the band, valid after (2)) in a 31x31 window,
            one 5 % trim pass, >= 10 px. Other estimate O = same fill from interior px of every other label.
            If E exists: |Z - E| / E <= 3 % -> keep, else Z = E ('reassigned'). If no E: keep if O missing or |Z - O| / O <= 3 %, else drop ('mixed').
 (4) drop : px outside planar instances (label 0 or object) that were not changed above and fail the cross-view check (F == 0); px outside
            the 7x7-eroded undistortion mask vm (border mask fix of the MVSA report).
Out OUT/<kf>.npz: Z float32 (NaN invalid), F uint8 (1 = valid), C uint8 code (0 no depth, 1 raw kept, 2 snapped, 3 planar far kept,
    4 edge kept, 5 edge reassigned, 6 dropped mixed, 7 dropped cross-view, 8 dropped vm border, 9 edge kept (no own estimate)); meta.json.
  python p_snap.py OUT_DIR [KF,KF,..]
"""
import json, sys, time
from pathlib import Path
import cv2
import numpy as np

HERE = Path(__file__).resolve().parent; S = HERE.parent; sys.path.insert(0, str(S / "room1"))
import r1_common as RC
from r1_segs import seg_masks

PV = S / "runs/mvsa_20261205/plane_v1"; CHK = S / "runs/mvsa_20261205/depth_all_chk"
TOL = 0.03; BAND_K = 11; WIN = 31
import os   # ablation switches: P_NOEDGE=1 skips (3), P_NOXV=1 skips the cross-view drop of (4)
NOEDGE = os.environ.get("P_NOEDGE") == "1"; NOXV = os.environ.get("P_NOXV") == "1"
# P_STRICT=1 (v2, after the v1 mesh lost floor area): (a) planar px far BEHIND their plane (Z > zp + thr: 'seeing through' a floor / wall,
# e.g. floor reflections) are dropped (code 10); (b) the cross-view drop applies to every px that still carries its raw MVSA depth
# (codes 1, 3, 4, 9) whatever its label, not only outside planar instances.
STRICT = os.environ.get("P_STRICT") == "1"
CODES = ["none", "raw", "snapped", "planar_far", "edge_kept", "edge_reassigned", "drop_mixed", "drop_xview", "drop_vm", "edge_kept_noE", "drop_behind_plane"]


def plane_depth(n, o, Tc, K, H, W):
    ys, xs = np.mgrid[0:H, 0:W]; d = np.stack([(xs - K[0, 2]) / K[0, 0], (ys - K[1, 2]) / K[1, 1], np.ones((H, W))], -1) @ Tc[:3, :3].T
    den = d @ n; z = -(Tc[:3, 3] @ n + o) / np.where(np.abs(den) > 1e-9, den, 1e-9)
    return np.where((z > 0.05) & (z < 8.0), z, np.nan)


def fill(Z, I):
    Zi = np.where(I, Z, 0).astype(np.float32); c = cv2.boxFilter(I.astype(np.float32), -1, (WIN, WIN), normalize=False)
    s = cv2.boxFilter(Zi, -1, (WIN, WIN), normalize=False); m = s / np.maximum(c, 1)
    I2 = I & (np.abs(Z - m) / np.maximum(m, 1e-6) <= 0.05)
    c2 = cv2.boxFilter(I2.astype(np.float32), -1, (WIN, WIN), normalize=False); s2 = cv2.boxFilter(np.where(I2, Z, 0).astype(np.float32), -1, (WIN, WIN), normalize=False)
    return np.where(c2 >= 10, s2 / np.maximum(c2, 1), np.nan), s2, c2


def one(i, ci, T, K, W, H, vm, PL):
    c = np.load(CHK / f"{i:05d}.npz"); Z = c["Z"].astype(np.float64); V = np.isfinite(Z) & (Z > 0.05); chk = c["F"] == 1
    C = np.where(V, 1, 0).astype(np.uint8); Zo = Z.copy()
    cls, inst, icls, sc = RC.planar_label(i, H, W)
    # (2) snapping
    zp_of = {}
    for j, cc, m in seg_masks(i, H, W, cls, inst, icls):
        p = PL.get((int(i), int(j)))
        if p is None:
            continue
        zp = plane_depth(p[0], p[1], T[ci], K, H, W); zp_of[int(j)] = zp
        sel = m & V & np.isfinite(zp); thr = np.maximum(0.05, 0.025 * zp)
        close = sel & (np.abs(Z - zp) < thr); far = sel & ~close
        Zo[close] = zp[close]; C[close] = 2; C[far] = 3
        if STRICT:
            beh = far & (Z > zp + thr); Zo[beh] = np.nan; C[beh] = 10
    # (3) edges
    L = np.where(inst >= 0, inst.astype(np.int32) + 1, 0)
    for d, base in ((RC.SAM_FURN, 1000), (RC.SAM_EXTRA, 2000)):
        if not (Path(d) / f"{i:05d}.npz").exists():
            continue
        M, pr, s = RC.load_masks(d, i, W)
        if base == 2000:
            keep = [q for q, nm in enumerate(pr) if nm == "person"]
        else:
            keep = list(range(len(pr)))
        for q in sorted(keep, key=lambda q: s[q]):
            L[M[q]] = base + q
    b = np.zeros((H, W), bool)
    for a1, a2 in ((L[:, 1:], L[:, :-1]), (L[1:, :], L[:-1, :])):
        diff = (a1 != a2) & (((a1 > 0) & (a2 > 0)) | (a1 >= 1000) | (a2 >= 1000))
        if a1.shape[1] != W:
            b[:, 1:] |= diff; b[:, :-1] |= diff
        else:
            b[1:, :] |= diff; b[:-1, :] |= diff
    band = cv2.dilate(b.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (BAND_K, BAND_K))).astype(bool)
    Vo = np.isfinite(Zo) & (Zo > 0.05); interior = Vo & ~band & (L > 0)
    Sall = np.zeros((H, W), np.float32); Call = np.zeros((H, W), np.float32); per = {}
    labs = [] if NOEDGE else [int(l) for l in np.unique(L[band]) if l > 0]
    for l in np.unique(L[interior]):
        l = int(l)   # every interior label contributes to the other-side estimate of its neighbours
        f, s2, c2 = fill(Zo, interior & (L == l)); per[l] = (f, s2, c2); Sall += s2; Call += c2
    Zb = Zo.copy(); bandv = band & Vo & (L > 0)
    for l in labs:
        sel = bandv & (L == l)
        if not sel.any():
            continue
        E = None
        if 1 <= l < 1000 and (l - 1) in zp_of:
            E = zp_of[l - 1]
        elif l in per:
            E = per[l][0]
        if l in per:
            So = Sall - per[l][1]; Co = Call - per[l][2]
        else:
            So, Co = Sall, Call
        O = np.where(Co >= 10, So / np.maximum(Co, 1), np.nan)
        z = Zo[sel]; e = E[sel] if E is not None else np.full(len(z), np.nan); oo = O[sel]
        hasE = np.isfinite(e); okE = hasE & (np.abs(z - e) / np.where(hasE, e, 1) <= TOL)
        reas = hasE & ~okE
        okO = ~np.isfinite(oo) | (np.abs(z - oo) / np.where(np.isfinite(oo), oo, 1) <= TOL)
        mixed = ~hasE & ~okO
        zn = z.copy(); zn[reas] = e[reas]; zn[mixed] = np.nan
        cc = np.full(len(z), 9, np.uint8); cc[okE] = 4; cc[reas] = 5; cc[mixed] = 6
        Zb[sel] = zn; C[sel] = np.where(np.isin(C[sel], [2, 3]) & (cc == 4), C[sel], cc)
    # (4) cross-view drop outside planar instances (unchanged raw px only) + vm border
    if STRICT:
        xv = np.isin(C, [1, 3, 4, 9]) & np.isfinite(Zb) & ~chk & (not NOXV)
    else:
        xv = (C == 1) & ~((L >= 1) & (L < 1000)) & ~chk & (not NOXV)
    Zb[xv] = np.nan; C[xv] = 7
    bd = ~vm & np.isfinite(Zb); Zb[bd] = np.nan; C[bd] = 8
    F = (np.isfinite(Zb) & (Zb > 0.05)).astype(np.uint8)
    return Zb.astype(np.float32), F, C


def main():
    outd = Path(sys.argv[1]); outd.mkdir(parents=True, exist_ok=True); kf, T, K, W, H, vm = RC.cams(); t0 = time.time()
    P = np.load(PV / "planes.npz"); PL = {(int(k), int(j)): (P["n"][q].astype(np.float64), float(P["o"][q])) for q, (k, j) in enumerate(zip(P["kf"], P["j"])) if P["kind"][q] > 0}
    ids = [int(x) for x in sys.argv[2].split(",")] if len(sys.argv) > 2 else [int(x) for x in kf]
    pos = {int(i): n for n, i in enumerate(kf)}; tot = np.zeros(len(CODES), np.int64)
    for n, i in enumerate(ids):
        Z, F, C = one(i, pos[i], T, K, W, H, vm, PL)
        np.savez_compressed(outd / f"{i:05d}.npz", Z=Z, F=F, C=C); tot += np.bincount(C.ravel(), minlength=len(CODES))
        if n % 25 == 0:
            print(f"{n}/{len(ids)} kf {i} {dict(zip(CODES, np.round(tot / tot[1:].sum(), 4)))} {time.time() - t0:.0f}s", flush=True)
    val = tot[1:].sum()
    J = dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, ablation=dict(noedge=NOEDGE, noxv=NOXV, strict=STRICT), n=len(ids), ids=ids, code_px=dict(zip(CODES, tot.tolist())),
             share_of_raw_valid=dict(zip(CODES, np.round(tot / max(val, 1), 5).tolist())),
             snapped_share_of_planar_tested=round(float(tot[2] / max(tot[2] + tot[3], 1)), 4),
             inputs=dict(chk=str(CHK), planes=str(PV / "planes.npz"), sam_planar=str(RC.SAM_PLANAR), sam_furn=str(RC.SAM_FURN), sam_extra=str(RC.SAM_EXTRA)),
             runtime_s=round(time.time() - t0, 1))
    RC.jdump(J, outd / "meta.json"); print("DONE", json.dumps(J["share_of_raw_valid"]), J["snapped_share_of_planar_tested"], flush=True)


if __name__ == "__main__":
    main()
