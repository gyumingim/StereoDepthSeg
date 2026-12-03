#!/usr/bin/env python3
"""realism_20261129 c05pl (2026-12-03, GATE runs/realism_20261129/c05pl/GATE.md, written before this ran): multi-view plane fill (A안).
Steps (CPU only):
  lift   : per keyframe (dump_ba cams.npz kf), SAM 3.1 planar masks (c05pl/sam_masks, score >= 0.5) -> per-pixel class (highest score wins:
           floor / wall / ceiling / door) + instance; FFS F == 1 (ffsonly_ba3/fused) inside the 5-px-eroded instance mask (every 2nd px in x and y)
           and BA2 sparse px (w5/sparse, finite) inside the mask, back-projected (z-depth, Kr pinhole, T cam->world = r_fuse_moge_b.backproject).
  fit    : floor = RANSAC dominant plane (2nd only if >= 20 % of floor pts and >= 3 kf); ceiling = same, normal within 10 deg of floor normal;
           walls (+door) = sequential RANSAC with normal exactly perpendicular to the floor normal, LSQ refit (vertical), Manhattan snap to the
           dominant wall direction if within 5 deg; tol 3 cm; keep plane only with >= 3 keyframes and >= 1500 voxel (3 cm) points.
           Extent = inlier p1..p99 in plane coords + 0.3 m.
  assign : per keyframe pixel in the 3-px-eroded planar mask: candidates = planes of its class group (floor / ceiling / wall+door) hit within extent,
           0.1 < z <= 6 m. Planes supported by the instance's own points (>= 30 pts within 5 cm) preferred (nearest hit); else nearest hit only
           if not behind the 31x31 local max of in-mask FFS depth by > max(5 cm, 5 %); else skipped.
  variants: full (all kf data), nl (no data from ruler_v3/hold_frames.txt kf), chk (nl minus every FFS / BA point in hidden 0.5 m voxels,
           hidden = hash(voxel, seed 0) % 5 == 0, i.e. 20 %).
  check  : GATE depth check (a) BA px FFS-empty in hidden voxels, (b) FFS px in hidden voxels; plane (chk planes) vs MoGe-3 vitg aligned by
           r_fuse_moge_b.robust_fit on the view's FFS outside hidden voxels (views where the fuse would not fill are skipped for both).
  fuse   : P1 = c05b3r fused (fused_moge3brnl3 / fused_moge3br_vitg) with F == 2 px inside planar masks replaced by plane depth (nl / full planes);
           replaced px failing the r_fuse_moge_b cross-view free-space rule (or untestable) revert to the c05b3r value. F, S unchanged.
  python r_c05pl_planes.py all     (writes c05pl/planes_*.json, c05pl/depth_check.json, inputs/depth_plane_c05pl[nl], inputs/fused_pl[nl])
"""
import json, os, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent; S = HERE.parent
V2 = S / "runs/gsmap_20261125_121801_v2"; R = S / "runs/realism_20261129"; PL = R / "c05pl"
FFS = V2 / "ffsonly_ba3/fused"; DUMP = V2 / "ba_partners2/run/dump_ba"; SPARSE = V2 / "w5/sparse"; SAM = PL / "sam_masks"
MOGE = R / "inputs/depth_moge3_vitg"; HOLD = R / "ruler_v3/hold_frames.txt"
C05B3R = {"nl": R / "inputs/fused_moge3brnl3", "full": R / "inputs/fused_moge3br_vitg"}
OUTF = {"nl": R / "inputs/fused_plnl", "full": R / "inputs/fused_pl"}
OUTD = {"nl": R / "inputs/depth_plane_c05plnl", "full": R / "inputs/depth_plane_c05pl"}
CLS = {"floor": 1, "wall": 2, "ceiling": 3, "door": 4}; GROUP = {1: "floor", 2: "wall", 3: "ceiling", 4: "wall"}
TOL = 0.03; VOX = 0.03; HID_VOX = 0.5; OFFS = (-12, -6, 6, 12); TOL_A, TOL_R = 0.03, 0.03
sys.path.insert(0, str(HERE))
from r_fuse_moge_b import robust_fit, backproject, project  # noqa: E402  (module import has no side effects with env unset)


def cams():
    c = np.load(DUMP / "cams.npz")
    W, H = [int(v) for v in c["size"]]
    mx, my = cv2.initUndistortRectifyMap(c["K"], c["dist"], None, c["Kr"], (W, H), cv2.CV_32FC1)
    vm = cv2.erode(((mx >= 0) & (mx <= W - 1) & (my >= 0) & (my <= H - 1)).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
    return c["kf"].astype(int), c["T"].astype(np.float64), c["Kr"].astype(np.float64), W, H, vm


def labels(i, H, W):
    """per-px class (0 none) and instance id (-1 none), highest score wins; returns cls, inst, n_inst, inst_cls"""
    f = np.load(SAM / f"{i:05d}.npz"); n = int(f["shape"][0])
    cls = np.zeros((H, W), np.uint8); inst = np.full((H, W), -1, np.int16); best = np.zeros((H, W), np.float32); icls = []
    if n:
        M = np.unpackbits(f["masks"], axis=-1)[..., :W].astype(bool)
        for j in range(n):
            c = CLS[str(f["prompt"][j])]; icls.append(c); u = M[j] & (f["score"][j] > best)
            cls[u] = c; inst[u] = j; best[u] = f["score"][j]
    return cls, inst, n, icls


def inst_masks(inst, n, er):
    k = np.ones((2 * er + 1, 2 * er + 1), np.uint8)
    return [cv2.erode((inst == j).astype(np.uint8), k).astype(bool) for j in range(n)]


def hidden_of(P):
    k = np.floor(P / HID_VOX).astype(np.int64)
    h = (k[:, 0] * 73856093) ^ (k[:, 1] * 19349663) ^ (k[:, 2] * 83492791)
    h = (h ^ (h >> 13)) * 0x9E3779B1 & 0xFFFFFFFF   # seed 0: no extra salt
    return (h % 5) == 0


def ffs_load(i):
    f = np.load(FFS / f"{i:05d}.npz"); Z = f["Z"].astype(np.float64)
    return Z, (f["F"] == 1) & np.isfinite(Z) & (Z > 0.05)


def sparse_load(i, H, W):
    p = SPARSE / f"{i:05d}.npz"
    if not p.exists():
        return np.full((H, W), np.nan)
    Z = np.load(p)["Z"].astype(np.float64); Z[~(Z > 0)] = np.nan; return Z


# ----------------------------------------------------------------- lift
def lift():
    kf, T, K, W, H, vm = cams(); pts = []; t0 = time.time(); ninst = 0
    for ci, i in enumerate(kf):
        cls, inst, n, icls = labels(i, H, W)
        if n == 0:
            continue
        ms = inst_masks(inst, n, 5); Z, mt = ffs_load(i); Zs = sparse_load(i, H, W)
        sub = np.zeros((H, W), bool); sub[::2, ::2] = True
        for j in range(n):
            for src, sel in ((0, ms[j] & mt & sub), (1, ms[j] & np.isfinite(Zs))):
                ys, xs = np.nonzero(sel)
                if not len(ys):
                    continue
                z = (Z if src == 0 else Zs)[ys, xs]; P = backproject(ys, xs, z, T[ci], K)
                pts.append(np.column_stack([P, np.full(len(ys), icls[j]), np.full(len(ys), ci), np.full(len(ys), ninst + j), np.full(len(ys), src)]))
        ninst += n
        if ci % 100 == 0:
            print(f"lift {ci}/{len(kf)} {time.time() - t0:.0f}s", flush=True)
    A = np.concatenate(pts).astype(np.float64)
    return dict(P=A[:, :3].astype(np.float32), cls=A[:, 3].astype(np.uint8), ci=A[:, 4].astype(np.int32), inst=A[:, 5].astype(np.int32),
                src=A[:, 6].astype(np.uint8)), time.time() - t0


# ----------------------------------------------------------------- fit
def vox_down(P, v=VOX):
    k = np.floor(P / v).astype(np.int64); _, idx = np.unique(k, axis=0, return_index=True); return idx


def lsq_plane(P):
    c = P.mean(0); _, _, vt = np.linalg.svd(P - c, full_matrices=False); n = vt[2]; return n, -float(n @ c)


def ransac(P, rng, it=1500, tol=TOL, up=None, max_ang=None, vertical=False, nsub=60000):
    Ps = P[rng.choice(len(P), min(nsub, len(P)), replace=False)] if len(P) > nsub else P
    best, bn, bo = -1, None, None
    for _ in range(it):
        if vertical:
            a, b = Ps[rng.choice(len(Ps), 2, replace=False)]; n = np.cross(b - a, up); nn = np.linalg.norm(n)
            if nn < 1e-6:
                continue
            n = n / nn
        else:
            a, b, c = Ps[rng.choice(len(Ps), 3, replace=False)]; n = np.cross(b - a, c - a); nn = np.linalg.norm(n)
            if nn < 1e-9:
                continue
            n = n / nn
            if up is not None and np.degrees(np.arccos(min(1, abs(n @ up)))) > max_ang:
                continue
        o = -float(n @ a); s = int((np.abs(Ps @ n + o) < tol).sum())
        if s > best:
            best, bn, bo = s, n, o
    return bn, bo


def refine(P, n, o, up=None, vertical=False, tol=TOL):
    for _ in range(3):
        inl = np.abs(P @ n + o) < tol
        if inl.sum() < 10:
            break
        if vertical:   # 2D line fit in the horizontal plane -> normal exactly perpendicular to up
            h1 = np.cross(up, [1.0, 0, 0] if abs(up[0]) < 0.9 else [0, 1.0, 0]); h1 /= np.linalg.norm(h1); h2 = np.cross(up, h1)
            Q = np.stack([P[inl] @ h1, P[inl] @ h2], 1); c2 = Q.mean(0); w, V = np.linalg.eigh(np.cov((Q - c2).T))
            m = V[0, 0] * h1 + V[1, 0] * h2; n = m / np.linalg.norm(m); o = -float(n @ P[inl].mean(0))
        else:
            n, o = lsq_plane(P[inl])
    return n, o


def extent(P, n, up):
    t1 = np.cross(up, n) if abs(n @ up) < 0.9 else np.cross(n, [1.0, 0, 0] if abs(n[0]) < 0.9 else [0, 1.0, 0])
    t1 /= np.linalg.norm(t1); t2 = np.cross(n, t1)
    u, v = P @ t1, P @ t2
    return dict(t1=t1.tolist(), t2=t2.tolist(), u=[float(np.percentile(u, 1)) - 0.3, float(np.percentile(u, 99)) + 0.3],
                v=[float(np.percentile(v, 1)) - 0.3, float(np.percentile(v, 99)) + 0.3])


def plane_rec(kind, n, o, P, ci, src, up):
    d = P @ n + o; inl = np.abs(d) < TOL
    return dict(kind=kind, n=n.tolist(), o=float(o), n_inl=int(inl.sum()), n_inl_vox=int(len(vox_down(P[inl]))) if inl.any() else 0,
                n_kf=int(len(np.unique(ci[inl]))), n_ba=int((src[inl] == 1).sum()), rms_cm=float(np.sqrt(np.mean(d[inl] ** 2)) * 100) if inl.any() else None,
                ext=extent(P[inl], n, up) if inl.sum() > 20 else None), inl


def fit(D, keep, cam_c, tag):
    rng = np.random.default_rng(0); P = D["P"][keep].astype(np.float64); cl = D["cls"][keep]; ci = D["ci"][keep]; src = D["src"][keep]
    planes = []; log = {}
    # floor
    fm = cl == 1; Pf = P[fm]; idx = vox_down(Pf); n, o = ransac(Pf[idx], rng); n, o = refine(Pf, n, o)
    if np.median(cam_c @ n + o) < 0:
        n, o = -n, -o
    up = n.copy(); r, inl = plane_rec("floor", n, o, Pf, ci[fm], src[fm], up); planes.append(r)
    rest = ~(np.abs(Pf @ n + o) < 0.05)
    if rest.sum() > 0.2 * len(Pf):
        idx = vox_down(Pf[rest]); n2, o2 = ransac(Pf[rest][idx], rng, up=up, max_ang=10)
        if n2 is not None:
            n2, o2 = refine(Pf[rest], n2, o2)
            if n2 @ up < 0:
                n2, o2 = -n2, -o2
            r2, inl2 = plane_rec("floor", n2, o2, Pf[rest], ci[fm][rest], src[fm][rest], up)
            log["floor2_candidate"] = dict(n_inl=r2["n_inl"], n_kf=r2["n_kf"], share=r2["n_inl"] / len(Pf))
            if r2["n_inl"] >= 0.2 * len(Pf) and r2["n_kf"] >= 3:
                planes.append(r2)
    # ceiling (normal oriented like up: ceiling points have n.X + o = 0, cameras below -> negative side)
    cm = cl == 3
    if cm.sum() > 500:
        Pc = P[cm]; idx = vox_down(Pc); n, o = ransac(Pc[idx], rng, up=up, max_ang=10)
        if n is not None:
            n, o = refine(Pc, n, o)
            if n @ up < 0:
                n, o = -n, -o
            r, inl = plane_rec("ceiling", n, o, Pc, ci[cm], src[cm], up)
            if r["n_kf"] >= 3 and r["n_inl_vox"] >= 300:
                planes.append(r)
            rest = ~(np.abs(Pc @ n + o) < 0.05)
            if rest.sum() > 0.2 * len(Pc):
                idx = vox_down(Pc[rest]); n2, o2 = ransac(Pc[rest][idx], rng, up=up, max_ang=10)
                if n2 is not None:
                    n2, o2 = refine(Pc[rest], n2, o2)
                    if n2 @ up < 0:
                        n2, o2 = -n2, -o2
                    r2, _ = plane_rec("ceiling", n2, o2, Pc[rest], ci[cm][rest], src[cm][rest], up)
                    log["ceiling2_candidate"] = dict(n_inl=r2["n_inl"], n_kf=r2["n_kf"], share=r2["n_inl"] / len(Pc))
                    if r2["n_inl"] >= 0.2 * len(Pc) and r2["n_kf"] >= 3:
                        planes.append(r2)
    # walls
    wm = (cl == 2) | (cl == 4); Pw = P[wm]; ciw = ci[wm]; srw = src[wm]; alive = np.ones(len(Pw), bool); dom = None; walls = []; rej = []
    for k in range(40):
        Pa = Pw[alive]
        if len(Pa) < 2000:
            break
        idx = vox_down(Pa); n, o = ransac(Pa[idx], rng, up=up, vertical=True, it=2000)
        if n is None:
            break
        n, o = refine(Pa, n, o, up=up, vertical=True)
        snapped = False
        if dom is None:
            dom = n.copy()
        else:
            for ax in (dom, np.cross(up, dom)):
                for s in (1, -1):
                    if np.degrees(np.arccos(np.clip(n @ (s * ax), -1, 1))) < 5:
                        n2 = s * ax / np.linalg.norm(ax); inl = np.abs(Pa @ n + o) < TOL
                        o = -float(np.median(Pa[inl] @ n2)); n = n2; snapped = True
        if np.median(cam_c @ n + o) < 0:   # orient toward cameras
            n, o = -n, -o
        r, inl_a = plane_rec("wall", n, o, Pa, ciw[alive], srw[alive], up); r["snapped"] = snapped
        ia = np.nonzero(alive)[0]; alive[ia[np.abs(Pa @ n + o) < 0.05]] = False
        if r["n_kf"] >= 3 and r["n_inl_vox"] >= 1500:
            walls.append(r)
        else:
            rej.append(dict(n_inl_vox=r["n_inl_vox"], n_kf=r["n_kf"]))
            if r["n_inl_vox"] < 300:
                break
    planes += walls
    log.update(n_pts=int(len(P)), n_floor_pts=int(fm.sum()), n_ceiling_pts=int(cm.sum()), n_wall_pts=int(wm.sum()), wall_left_unexplained=int(alive.sum()),
               rejected_walls=rej[:20])
    # sanity: room height, floor normal
    fl = [p for p in planes if p["kind"] == "floor"]; ce = [p for p in planes if p["kind"] == "ceiling"]
    if fl and ce:
        log["floor_ceiling_dist_m"] = float(abs(ce[0]["o"] - fl[0]["o"] * (np.array(ce[0]["n"]) @ np.array(fl[0]["n"]))))
        log["floor_ceiling_angle_deg"] = float(np.degrees(np.arccos(np.clip(np.array(ce[0]["n"]) @ np.array(fl[0]["n"]), -1, 1))))
    log["cams_height_above_floor_m"] = [float(np.percentile(cam_c @ np.array(fl[0]["n"]) + fl[0]["o"], q)) for q in (5, 50, 95)]
    for j, p in enumerate(planes):
        p["id"] = j
    print(tag, "planes", [(p["kind"], p["n_inl_vox"], p["n_kf"], round(p["rms_cm"], 2)) for p in planes], json.dumps({k: v for k, v in log.items() if k != "rejected_walls"}), flush=True)
    return dict(planes=planes, up=up.tolist(), log=log)


# ----------------------------------------------------------------- assign
class Assigner:
    def __init__(s, PLN, D, keep):
        s.pl = PLN["planes"]; s.N = np.array([p["n"] for p in s.pl]); s.O = np.array([p["o"] for p in s.pl])
        s.kind = [p["kind"] for p in s.pl]
        P = D["P"][keep].astype(np.float64); inst = D["inst"][keep]
        s.sup = {}   # global instance id -> set of supported plane ids
        order = np.argsort(inst); inst_s = inst[order]; P_s = P[order]; b = np.r_[0, np.nonzero(np.diff(inst_s))[0] + 1, len(inst_s)]
        for a, e in zip(b[:-1], b[1:]):
            d = np.abs(P_s[a:e] @ s.N.T + s.O); s.sup[int(inst_s[a])] = {j for j in range(len(s.pl)) if (d[:, j] < 0.05).sum() >= 30}

    def depth(s, ci, T, K, cls, inst, inst0, Zffs, mffs):
        """plane z-depth map (NaN = not assigned) for px of the 3-px-eroded planar masks; returns Zp, pid, stats"""
        H, W = cls.shape; Zp = np.full((H, W), np.nan); pid = np.full((H, W), -1, np.int16); s.last_src = np.zeros((H, W), np.uint8)
        n_inst = int(inst.max()) + 1 if (inst >= 0).any() else 0
        ms = inst_masks(inst, n_inst, 3); st = dict(px=0, supported=0, fallback=0, skipped=0)
        C = T[:3, 3]; Rm = T[:3, :3]
        for g in ("floor", "wall", "ceiling"):
            pids = [j for j, k in enumerate(s.kind) if k == g]
            gm = np.zeros((H, W), bool)
            for j in range(n_inst):
                if ms[j].any() and GROUP[int(cls[ms[j]][0])] == g:
                    gm |= ms[j]
            if not gm.any():
                continue
            ys, xs = np.nonzero(gm); st["px"] += len(ys)
            if not pids:
                st["skipped"] += len(ys); continue
            dw = np.stack([(xs - K[0, 2]) / K[0, 0], (ys - K[1, 2]) / K[1, 1], np.ones(len(xs))], 1) @ Rm.T
            Nn = s.N[pids]; Oo = s.O[pids]; den = dw @ Nn.T; z = -(C @ Nn.T + Oo)[None] / np.where(np.abs(den) < 1e-9, 1e-9, den)
            ok = (z > 0.1) & (z <= 6.0)
            for q, j in enumerate(pids):
                e = s.pl[j]["ext"]
                if e is None:
                    ok[:, q] = False; continue
                X = C[None] + z[:, q:q + 1] * dw; u = X @ np.array(e["t1"]); v = X @ np.array(e["t2"])
                ok[:, q] &= (u >= e["u"][0]) & (u <= e["u"][1]) & (v >= e["v"][0]) & (v <= e["v"][1])
            ins = inst[ys, xs]; supm = np.zeros_like(ok)
            for jj in np.unique(ins):
                ss = s.sup.get(int(inst0 + jj), set()); r = ins == jj
                for q, j in enumerate(pids):
                    if j in ss:
                        supm[r, q] = True
            zs = np.where(ok & supm, z, np.inf); za = np.where(ok, z, np.inf)
            has_s = np.isfinite(zs).any(1); qs = np.argmin(zs, 1); qa = np.argmin(za, 1)
            q = np.where(has_s, qs, qa); zz = z[np.arange(len(q)), q]; good = has_s | np.isfinite(za).any(1)
            # fallback neighbour rule: not behind 31x31 local max of in-mask FFS by > max(5 cm, 5 %)
            fz = np.where(gm & mffs, Zffs, 0).astype(np.float32); lm = cv2.dilate(fz, np.ones((31, 31), np.uint8))[ys, xs]
            fb = good & ~has_s; bad = fb & (lm > 0) & (zz > lm + np.maximum(0.05, 0.05 * lm)); good &= ~bad
            st["supported"] += int(has_s.sum()); st["fallback"] += int((fb & ~bad).sum()); st["skipped"] += int((~good).sum())
            Zp[ys[good], xs[good]] = zz[good]; pid[ys[good], xs[good]] = np.array(pids)[q[good]]
            s.last_src[ys[good], xs[good]] = np.where(has_s[good], 1, 2)   # 1 = own-support plane, 2 = ray fallback (report only)
        return Zp, pid, st


def inst_offsets(kf, H, W):
    off = []; t = 0
    for i in kf:
        off.append(t); t += int(np.load(SAM / f"{i:05d}.npz")["shape"][0])
    return off


# ----------------------------------------------------------------- check
def depth_check(D, PLN, keep, kf, T, K, W, H, vm, hold, i0):
    A = Assigner(PLN, D, keep); ea = {"plane": [], "moge": []}; ea2 = {"plane": [], "moge": []}; eb = {"plane": [], "moge": []}
    nv = dict(views=0, skipped_no_fit=0); t0 = time.time()
    for ci, i in enumerate(kf):
        if int(i) in hold:
            continue
        cls, inst, n, _ = labels(i, H, W)
        if n == 0:
            continue
        Z, mt = ffs_load(i); ys, xs = np.nonzero(mt); hidF = np.zeros((H, W), bool)
        hidF[ys, xs] = hidden_of(backproject(ys, xs, Z[ys, xs], T[ci], K))
        vis = mt & ~hidF; Zm = np.load(MOGE / f"{i:05d}.npz")["Z"].astype(np.float64)
        ff = vis & np.isfinite(Zm) & (Zm > 0.05)
        if ff.sum() < 2000:
            nv["skipped_no_fit"] += 1; continue
        a, b, _, m1 = robust_fit(Zm[ff], Z[ff])
        if not (a > 0.2 and m1 <= 0.25):
            nv["skipped_no_fit"] += 1; continue
        Zmo = a * Zm + b
        Zp, _, _ = A.depth(ci, T[ci], K, cls, inst, i0[ci], np.where(vis, Z, 0), vis)
        okp = np.isfinite(Zp) & np.isfinite(Zmo) & (Zmo > 0.1)
        sb = hidF & okp
        if sb.any():
            eb["plane"].append(np.abs(Zp[sb] - Z[sb]) / Z[sb]); eb["moge"].append(np.abs(Zmo[sb] - Z[sb]) / Z[sb])
        Zs = sparse_load(i, H, W); sm = np.isfinite(Zs) & ~mt & vm & okp
        if sm.any():
            ys, xs = np.nonzero(sm); hs = hidden_of(backproject(ys, xs, Zs[ys, xs], T[ci], K)); ys, xs = ys[hs], xs[hs]
            if len(ys):
                g = Zs[ys, xs]; ea["plane"].append(np.abs(Zp[ys, xs] - g) / g); ea["moge"].append(np.abs(Zmo[ys, xs] - g) / g)
                F2 = np.load(C05B3R["nl"] / f"{i:05d}.npz")["F"][ys, xs] == 2
                ea2["plane"].append((np.abs(Zp[ys, xs] - g) / g)[F2]); ea2["moge"].append((np.abs(Zmo[ys, xs] - g) / g)[F2])
        nv["views"] += 1
        if ci % 100 == 0:
            print(f"check {ci}/{len(kf)} {time.time() - t0:.0f}s", flush=True)

    def summ(E):
        o = {}
        for k, v in E.items():
            a = np.concatenate(v) if v else np.zeros(0)
            o[k] = dict(n=int(len(a)), median=float(np.median(a)) if len(a) else None, p90=float(np.percentile(a, 90)) if len(a) else None)
        return o
    res = dict(a_ba_ffs_empty=summ(ea), a_subset_c05b3r_F2=summ(ea2), b_hidden_ffs=summ(eb), views=nv)
    ok = lambda r: r["plane"]["n"] > 0 and r["plane"]["median"] <= r["moge"]["median"] and r["plane"]["p90"] <= r["moge"]["p90"]
    res["pass_a"] = bool(ok(res["a_ba_ffs_empty"])); res["pass_b"] = bool(ok(res["b_hidden_ffs"])); res["PASS"] = res["pass_a"] and res["pass_b"]
    return res


def planarity(D, PLN, keep, kf, T, K, W, H, i0, hold, step=5):
    A = Assigner(PLN, D, keep); own_b, own_p, to_g = [], [], []
    for ci, i in enumerate(kf):
        if ci % step or int(i) in hold:
            continue
        cls, inst, n, _ = labels(i, H, W)
        if n == 0:
            continue
        f = np.load(C05B3R["nl"] / f"{i:05d}.npz"); Zb = f["Z"].astype(np.float64); F = f["F"]; Z, mt = ffs_load(i)
        Zp, pid, _ = A.depth(ci, T[ci], K, cls, inst, i0[ci], Z, mt); ms = inst_masks(inst, n, 3)
        for j in range(n):
            sel = ms[j] & (F == 2) & np.isfinite(Zp)
            if sel.sum() < 200:
                continue
            ys, xs = np.nonzero(sel); Pb = backproject(ys, xs, Zb[ys, xs], T[ci], K); Pp = backproject(ys, xs, Zp[ys, xs], T[ci], K)
            for Pq, L in ((Pb, own_b), (Pp, own_p)):
                nn, oo = lsq_plane(Pq); L.append(float(np.sqrt(np.mean((Pq @ nn + oo) ** 2)) * 100))
            Ng = np.array(PLN["planes"][0]["n"]); pp = pid[ys, xs]
            dd = np.array([abs(Pb[k] @ np.array(PLN["planes"][pp[k]]["n"]) + PLN["planes"][pp[k]]["o"]) for k in range(0, len(pp), 7)])
            to_g.append(float(np.sqrt(np.mean(dd ** 2)) * 100))
    md = lambda L: dict(n_inst=len(L), median_cm=float(np.median(L)) if L else None, p90_cm=float(np.percentile(L, 90)) if L else None)
    return dict(c05b3r_fill_rms_to_own_plane=md(own_b), plane_fill_rms_to_own_plane=md(own_p), c05b3r_fill_rms_to_assigned_global_plane=md(to_g),
                note="per mask instance (3-px eroded) with >= 200 c05b3r F == 2 px that also have a plane depth; every 5th non-hold keyframe; nl planes")


# ----------------------------------------------------------------- fuse
def fuse(var, D, PLN, keep, kf, T, K, W, H, vm, hold, i0):
    A = Assigner(PLN, D, keep); OUTF[var].mkdir(parents=True, exist_ok=False); OUTD[var].mkdir(parents=True, exist_ok=False)
    excl = hold if var == "nl" else set(); t0 = time.time(); tot = dict(F2=0, F2_in_mask=0, plane_assigned_F2=0, replaced=0, revert_viol=0,
                                                                         revert_untestable=0, empty_in_mask=0, empty_fillable_P2=0, px=0, ffs=0)
    cache = {}

    def ffs_c(j):
        if j not in cache:
            if len(cache) > 40:
                cache.pop(next(iter(cache)))
            cache[j] = ffs_load(int(kf[j]))
        return cache[j]
    per = []; stA = dict(px=0, supported=0, fallback=0, skipped=0); dz = []
    for ci, i in enumerate(kf):
        f = np.load(C05B3R[var] / f"{i:05d}.npz"); Z = f["Z"].copy(); F = f["F"]; S_ = f["S"]
        cls, inst, n, _ = labels(i, H, W); Zf, mt = ffs_c(ci)
        if n:
            Zp, pid, st = A.depth(ci, T[ci], K, cls, inst, i0[ci], Zf, mt)
            for k in stA:
                stA[k] += st[k]
        else:
            Zp = np.full((H, W), np.nan)
        np.savez_compressed(OUTD[var] / f"{i:05d}.npz", Z=Zp.astype(np.float32))
        rep = (F == 2) & np.isfinite(Zp)
        row = dict(kf=int(i), F2=int((F == 2).sum()), plane_F2=int(rep.sum()), empty_fillable=int(((F == 0) & vm & np.isfinite(Zp)).sum()),
                   empty_in_mask=int(((F == 0) & vm & (cls > 0)).sum()))
        ys, xs = np.nonzero(rep)
        if len(ys):
            z = Zp[ys, xs]; Pw = backproject(ys, xs, z, T[ci], K); viol = np.zeros(len(ys), bool); testable = np.zeros(len(ys), bool)
            for off in OFFS:
                j = ci + off
                if not 0 <= j < len(kf) or int(kf[j]) in excl:
                    continue
                Zb, mb = ffs_c(j); zb, u, v, ok = project(Pw, T[j], K, W, H)
                g = ok & mb[v, u]; zr = Zb[v, u]; testable |= g; viol |= g & (zb < zr - np.maximum(TOL_A, TOL_R * zr))
            keepm = ~viol & testable; row.update(revert_viol=int(viol.sum()), revert_untestable=int((~testable).sum()), replaced=int(keepm.sum()))
            dz.append((z[keepm] - Z[ys[keepm], xs[keepm]]) / Z[ys[keepm], xs[keepm]])
            Z[ys[keepm], xs[keepm]] = z[keepm]
        else:
            row.update(revert_viol=0, revert_untestable=0, replaced=0)
        np.savez_compressed(OUTF[var] / f"{i:05d}.npz", Z=Z.astype(np.float32), F=F.astype(np.uint8), S=S_)
        per.append(row)
        if ci % 50 == 0:
            print(f"fuse {var} {ci}/{len(kf)} rep {row['replaced']}/{row['F2']} {time.time() - t0:.0f}s", flush=True)
    npx = W * H; sm = lambda k: int(sum(r[k] for r in per)); d = np.concatenate(dz) if dz else np.zeros(1)
    fm = json.loads((C05B3R[var] / "meta.json").read_text())
    meta = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, variant=var, inputs=dict(c05b3r=str(C05B3R[var]), ffs=str(FFS), sam=str(SAM),
                planes=str(PL / f"planes_{var}.json"), cams=str(DUMP / "cams.npz"), excluded_testers=len(excl)),
                n_kf=len(per), fill_share=float(np.mean([r["F2"] / npx for r in per])), fill_share_c05b3r=fm["fill_share"],
                ffs_share=fm.get("ffs_share"), F2_px=sm("F2"), plane_assigned_F2_px=sm("plane_F2"), replaced_px=sm("replaced"),
                replaced_share_of_F2=sm("replaced") / max(sm("F2"), 1), revert_violation_px=sm("revert_viol"), revert_untestable_px=sm("revert_untestable"),
                empty_in_mask_px=sm("empty_in_mask"), empty_fillable_P2_px=sm("empty_fillable"),
                replaced_rel_change_vs_moge=dict(median=float(np.median(d)), median_abs=float(np.median(np.abs(d))), p10=float(np.percentile(d, 10)), p90=float(np.percentile(d, 90))),
                assign_stats_px=stA, build_s=round(time.time() - t0, 1), per_view=per)
    (OUTF[var] / "meta.json").write_text(json.dumps(meta, indent=1))
    (OUTD[var] / "meta.json").write_text(json.dumps(dict(made=meta["made"], script=__file__, variant=var, planes=str(PL / f"planes_{var}.json"),
                                                        note="Z = plane z-depth (m) on 3-px-eroded SAM planar mask px with an assigned plane, NaN elsewhere",
                                                        assign_stats_px=stA), indent=1))
    print("FUSE", var, json.dumps({k: v for k, v in meta.items() if k not in ("per_view", "rules")}), flush=True)
    return meta


def main():
    t_all = time.time(); kf, T, K, W, H, vm = cams(); hold = {int(x) for x in HOLD.read_text().split()}
    tm = {}; D, tm["lift_s"] = lift(); i0 = inst_offsets(kf, H, W); cam_c = T[:, :3, 3]
    print("points", len(D["P"]), "ffs", int((D["src"] == 0).sum()), "ba", int((D["src"] == 1).sum()), flush=True)
    holdci = np.array([int(i) in hold for i in kf]); nl = ~holdci[D["ci"]]
    hid = hidden_of(D["P"].astype(np.float64)); keeps = dict(full=np.ones(len(D["P"]), bool), nl=nl, chk=nl & ~hid)
    PLNS = {}
    for v in ("chk", "nl", "full"):
        t0 = time.time(); PLNS[v] = fit(D, keeps[v], cam_c, v); tm[f"fit_{v}_s"] = round(time.time() - t0, 1)
        PLNS[v].update(made=time.strftime("%F %T"), variant=v, n_points_used=int(keeps[v].sum()), hidden_share_pts=float(hid[nl].mean()) if v == "chk" else None)
        (PL / f"planes_{v}.json").write_text(json.dumps(PLNS[v], indent=1))
    if "--fit-only" in sys.argv:
        print("FIT ONLY", json.dumps(tm)); return
    t0 = time.time(); chk = depth_check(D, PLNS["chk"], keeps["chk"], kf, T, K, W, H, vm, hold, i0); tm["check_s"] = round(time.time() - t0, 1)
    t0 = time.time(); chk["planarity"] = planarity(D, PLNS["nl"], keeps["nl"], kf, T, K, W, H, i0, hold); tm["planarity_s"] = round(time.time() - t0, 1)
    chk.update(made=time.strftime("%F %T"), gate=str(PL / "GATE.md"), rule="PASS = (a) and (b): plane median <= MoGe median and plane p90 <= MoGe p90")
    (PL / "depth_check.json").write_text(json.dumps(chk, indent=1)); print("CHECK", json.dumps(chk), flush=True)
    if not chk["PASS"] and "--force-fuse" not in sys.argv:
        print("DEPTH CHECK FAILED -> stop (no fuse, no training)", flush=True); (PL / "timing.json").write_text(json.dumps(tm, indent=1)); return
    for v in ("nl", "full"):
        t0 = time.time(); fuse(v, D, PLNS[v], keeps[v], kf, T, K, W, H, vm, hold, i0); tm[f"fuse_{v}_s"] = round(time.time() - t0, 1)
    tm["total_s"] = round(time.time() - t_all, 1); (PL / "timing.json").write_text(json.dumps(tm, indent=1)); print("ALLDONE", json.dumps(tm))


if __name__ == "__main__":
    main()
