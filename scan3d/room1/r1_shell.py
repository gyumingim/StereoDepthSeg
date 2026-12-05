#!/usr/bin/env python3
"""room1 phase A steps 2b-3 (2026-12-04): group SAM segments into physical surfaces, inherit planes, extents, corners, triangulation. CPU.
  up      : weighted median normal of own-plane floor segments (oriented toward the camera).
  classes : own planes must agree with their SAM class: floor/ceiling normal within 15 deg of +-up, wall/door within 15 deg of horizontal.
  group   : own-plane segments sorted by inlier count; join a surface of the same group (floor / ceiling / wall+door) if normal angle < 3 deg,
            |median signed distance of the segment's inliers to the surface plane| < 3 cm and their 20 cm voxels touch the surface's (1-voxel
            dilation). Surface plane = LSQ of the union (2 cm voxel dedupe, 2 trims at 3 cm). Then surfaces merged pairwise by the same test
            until stable. Surfaces seen in < 2 keyframes or with < 300 voxel points are dissolved (their segments go to 'inherit').
  inherit : segments with no own plane (or dissolved): rays of every 4th mask px hit each same-group surface plane (z 0.1..6 m, incidence < 80 deg);
            share inside the surface's support (10 cm cells of member points, +0.5 m dilation, holes filled) >= 0.5; if the segment has >= 20
            own points their median |d| must be < 5 cm; FFS disagreeing px (> max(5 cm, 3 %)) < 30 %. Nearest such surface wins.
  fallback: wall segments with no plane after inheritance: (1) BA2 sparse px in the mask -> vertical plane (>= 15 px, RANSAC 3 cm),
            (2) floor-contact line: mask bottom-boundary px (>= 15) whose next 1-4 px below are SAM floor -> rays x main floor plane -> 3D line
            RANSAC (3 cm, >= 15 inliers, >= 20 cm long) -> vertical plane through it, (3) same with the ceiling (top boundary x main ceiling); floor vs ceiling plane disagreement
            logged. Matched to an existing wall (5 deg, 5 cm, inside support) or grouped (5 deg, 5 cm, within 1 m, >= 2 keyframes) into new
            surfaces (plane from the union line / points). Else left unfilled and listed.
  extent  : support = ray hits (every 3rd px) of all member segments' mask px whose FFS (if any) agrees with the plane, on a 2 cm grid in the
            surface frame; cell kept if hit by >= 2 segments (>= 1 if the surface has < 3 segments); close 10 cm, fill holes, drop < 0.05 m2 bits.
  merge   : (2nd pass) coplanar surfaces (3 deg, 3 cm both ways) whose 20 cm voxels are within 1 m are merged.
  corners : walls: column fill down to the main floor, up to the ceiling if within 0.6 m of it; clip below floor / above ceiling.
            wall-wall (angle > 30 deg, both near the intersection line within 0.6 m): cells past the line removed if that part is < 15 % of
            the wall, cells between the wall and the line (<= 0.6 m) filled row by row. Floor/ceiling vs each wall: same with a 1.5 m band.
  mesh    : contour (approxPolyDP 1.5 cm) densified to 10 cm + interior points every 30 cm -> Delaunay, triangles with centroid inside.
Out: OUT/surfaces.npz + OUT/surfaces.json (table), OUT/seg_assign.npz.
  py.sh r1_shell.py
"""
import time
import cv2
import numpy as np
from scipy.spatial import cKDTree
from r1_common import *  # noqa
from r1_segs import seg_masks

ANG, OFF, VOXS = 3.0, 0.03, 0.20
import os as _os   # optional override (mvsa plane_v1 grouping test): R1_ANG deg, R1_OFF m
ANG = float(_os.environ.get("R1_ANG", ANG)); OFF = float(_os.environ.get("R1_OFF", OFF))
MERGE_GAP = 1.0     # m: surface-surface merge allows coplanar pieces up to 1 m apart
BAND_WALL, BAND_FLOOR = 0.6, 1.5   # m: corner fill bands (wall-wall, floor/ceiling-wall)
CELL = 0.02
GNAME = {"floor": 0, "wall": 1, "ceiling": 2}


def grp_of(c):
    return GROUP[int(c)]


def vox_keys(P, v=VOXS):
    return set(map(tuple, np.floor(P / v).astype(np.int64)))


def dil_keys(ks):
    out = set()
    for k in ks:
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    out.add((k[0] + dx, k[1] + dy, k[2] + dz))
    return out


class Surf:
    def __init__(self, g, seg, P, n, o):
        self.g = g; self.members = [seg]; self.Ps = [P]; self.n = np.array(n); self.o = float(o); self.keys = vox_keys(P); self.nadd = 0

    def allP(self):
        return np.concatenate(self.Ps)

    def refit(self, cam_c):
        P = self.allP(); P = P[vox_idx(P, 0.02)]; n, o = self.n, self.o
        for _ in range(2):
            d = P @ n + o; k = np.abs(d) < OFF
            if k.sum() < 10:
                break
            n2, o2 = lsq_plane(P[k])
            if n2 @ n < 0:
                n2, o2 = -n2, -o2
            n, o = n2, o2
        self.n, self.o = n, float(o)

    def add(self, seg, P, cam_c):
        self.members.append(seg); self.Ps.append(P); self.keys |= vox_keys(P); self.nadd += 1
        if len(self.members) < 20 or self.nadd % 10 == 0:
            self.refit(cam_c)


def ang(a, b):
    return np.degrees(np.arccos(np.clip(abs(float(np.dot(a, b))), 0, 1)))


def frame(n, up, g):
    if g == "wall":
        t1 = np.cross(up, n)
    else:
        ex = np.array([1.0, 0, 0]); t1 = ex - (ex @ n) * n
    t1 /= np.linalg.norm(t1); t2 = np.cross(n, t1)
    return t1, t2


def group(D, cam_c):
    own = D["own"].copy(); cls = D["cls"]; nrm = D["n"].astype(np.float64); P = D["P"]; ps = D["pseg"]
    starts = np.searchsorted(ps, np.arange(len(own) + 1))
    segP = lambda s: P[starts[s]:starts[s + 1]].astype(np.float64)
    fl = np.nonzero(own & (cls == 1))[0]
    w = D["n_inl"][fl].astype(np.float64); nn = nrm[fl]
    up = np.array([np.average(nn[:, k], weights=w) for k in range(3)]); up /= np.linalg.norm(up)
    # class check
    rej = 0
    for s in np.nonzero(own)[0]:
        a = np.degrees(np.arccos(np.clip(abs(nrm[s] @ up), 0, 1)))
        g = grp_of(cls[s])
        if (g in ("floor", "ceiling") and a > 15) or (g == "wall" and a < 75):
            own[s] = False; rej += 1
    order = np.nonzero(own)[0]; order = order[np.argsort(-D["n_inl"][order])]
    surfs = []
    for s in order:
        g = grp_of(cls[s]); Ps = segP(s); n = nrm[s]; ks = vox_keys(Ps); best = None; bd = 1e9
        for k, S_ in enumerate(surfs):
            if S_.g != g or ang(n, S_.n) > ANG:
                continue
            d = abs(float(np.median(Ps @ S_.n + S_.o)))
            if d > OFF or d >= bd:
                continue
            if not (ks & dil_keys(S_.keys) if len(ks) < len(S_.keys) else dil_keys(ks) & S_.keys):
                continue
            best, bd = k, d
        if best is None:
            surfs.append(Surf(g, int(s), Ps, n if n @ (cam_c.mean(0)) + D["o"][s] >= 0 or True else -n, D["o"][s]))
        else:
            surfs[best].add(int(s), Ps, cam_c)
    for S_ in surfs:
        S_.refit(cam_c)
    # merge pass
    changed = True; it = 0
    while changed and it < 20:
        changed = False; it += 1
        for a in range(len(surfs)):
            if surfs[a] is None:
                continue
            for b in range(a + 1, len(surfs)):
                A, B = surfs[a], surfs[b]
                if B is None or A.g != B.g or ang(A.n, B.n) > ANG:
                    continue
                PA, PB = A.allP(), B.allP()
                if abs(np.median(PB @ A.n + A.o)) > OFF or abs(np.median(PA @ B.n + B.o)) > OFF:
                    continue
                ka = np.array(list(A.keys), float); kb = np.array(list(B.keys), float)
                if cKDTree(ka).query(kb, k=1)[0].min() * VOXS > MERGE_GAP:   # voxel-centre gap (coplanar pieces of one wall split by furniture)
                    continue
                A.members += B.members; A.Ps += B.Ps; A.keys |= B.keys; A.refit(cam_c); surfs[b] = None; changed = True
    surfs = [S_ for S_ in surfs if S_ is not None]
    # orientation toward cameras + dissolve weak surfaces
    keep = []; dissolved = []
    for S_ in surfs:
        if np.median(cam_c @ S_.n + S_.o) < 0:
            S_.n, S_.o = -S_.n, -S_.o
        kfs = {int(D["kf"][m]) for m in S_.members}; nv = len(vox_idx(S_.allP(), 0.02))
        if len(kfs) < 2 or nv < 300:
            dissolved += S_.members
        else:
            keep.append(S_)
    return up, keep, dissolved, rej, it


def support_grid(S_, up):
    """10 cm occupancy of member points in the surface frame, dilated 0.5 m, holes filled -> (grid, u0, v0)."""
    t1, t2 = frame(S_.n, up, S_.g); p0 = -S_.o * S_.n; P = S_.allP() - p0
    u, v = P @ t1, P @ t2; u0, v0 = u.min() - 1.0, v.min() - 1.0
    iu = ((u - u0) / 0.1).astype(int); iv = ((v - v0) / 0.1).astype(int)
    g = np.zeros((iv.max() + 11, iu.max() + 11), np.uint8); g[iv, iu] = 1
    g = cv2.dilate(g, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11)))
    ff = g.copy(); m = np.zeros((g.shape[0] + 2, g.shape[1] + 2), np.uint8); cv2.floodFill(ff, m, (0, 0), 1); g = g | (1 - ff)
    return dict(t1=t1, t2=t2, p0=p0, u0=u0, v0=v0, g=g.astype(bool))


def in_grid(sg, X, cell=0.1):
    P = X - sg["p0"]; iu = ((P @ sg["t1"] - sg["u0"]) / cell).astype(int); iv = ((P @ sg["t2"] - sg["v0"]) / cell).astype(int)
    ok = (iu >= 0) & (iv >= 0) & (iu < sg["g"].shape[1]) & (iv < sg["g"].shape[0])
    r = np.zeros(len(X), bool); r[ok] = sg["g"][iv[ok], iu[ok]]; return r


def hit(C, d, n, o):
    den = d @ n; t = -(C @ n + o) / np.where(np.abs(den) > 1e-9, den, 1e-9)
    cosi = np.abs(den) / np.linalg.norm(d, axis=1)
    ok = (t > 0.1) & (t <= 6.0) & (cosi >= np.cos(np.radians(80)))
    return t, ok


def assign_and_support(D, surfs, dissolved, up):
    kf, T, K, W, H, vm = cams(); own = D["own"]
    seg_of = {}  # (ci, j) -> seg index
    for s in range(len(D["kf"])):
        seg_of[(int(D["ci"][s]), int(D["j"][s]))] = s
    surf_of = np.full(len(D["kf"]), -1, np.int32); how = np.zeros(len(D["kf"]), np.uint8)  # 1 own, 2 inherited
    for k, S_ in enumerate(surfs):
        for m in S_.members:
            surf_of[m] = k; how[m] = 1
    diss = set(dissolved)
    sgs = [support_grid(S_, up) for S_ in surfs]
    frames = []
    for S_ in surfs:
        t1, t2 = frame(S_.n, up, S_.g); frames.append((t1, t2, -S_.o * S_.n))
    hits = [[] for _ in surfs]   # per surface list of (seg, u, v) arrays
    P = D["P"]; ps = D["pseg"]; starts = np.searchsorted(ps, np.arange(len(own) + 1))
    t0 = time.time(); ninh = 0; nfail = 0
    for ci, i in enumerate(kf):
        cls, inst, icls, sc = planar_label(i, H, W); Z, mt = ffs_load(i); C = T[ci][:3, 3]
        for j, c, m in seg_masks(i, H, W, cls, inst, icls):
            s = seg_of.get((ci, int(j)))
            if s is None:
                continue
            g = grp_of(c); m = m & vm
            if surf_of[s] < 0:   # inherit
                ys, xs = np.nonzero(m[::4, ::4]); ys, xs = ys * 4, xs * 4
                if len(ys) < 20:
                    continue
                dr = rays(ys, xs, T[ci], K); Ps = P[starts[s]:starts[s + 1]].astype(np.float64); best = None; bz = 1e9
                for k, S_ in enumerate(surfs):
                    if S_.g != g:
                        continue
                    t, ok = hit(C, dr, S_.n, S_.o)
                    if ok.mean() < 0.5:
                        continue
                    X = C + t[:, None] * dr; ins = ok & in_grid(sgs[k], X)
                    if ins.mean() < 0.5:
                        continue
                    if len(Ps) >= 20 and np.median(np.abs(Ps @ S_.n + S_.o)) > 0.05:
                        continue
                    f = mt[ys, xs] & ok
                    if f.sum() >= 10:
                        bad = np.abs(Z[ys, xs][f] - t[f]) > np.maximum(0.05, 0.03 * t[f])
                        if bad.mean() > 0.3:
                            continue
                    zm = float(np.median(t[ins]))
                    if zm < bz:
                        best, bz = k, zm
                if best is None:
                    nfail += 1; continue
                surf_of[s] = best; how[s] = 2; ninh += 1
            k = surf_of[s]; S_ = surfs[k]
            ys, xs = np.nonzero(m[::3, ::3]); ys, xs = ys * 3, xs * 3
            dr = rays(ys, xs, T[ci], K); t, ok = hit(C, dr, S_.n, S_.o)
            f = mt[ys, xs]; bad = f & (np.abs(Z[ys, xs] - t) > np.maximum(0.05, 0.03 * t)); ok &= ~bad
            X = C + t[ok, None] * dr[ok]; t1, t2, p0 = frames[k]; Q = X - p0
            hits[k].append((np.full(ok.sum(), s, np.int32), (Q @ t1).astype(np.float32), (Q @ t2).astype(np.float32)))
        if ci % 50 == 0:
            print(f"assign {ci}/{len(kf)} inherited {ninh} fail {nfail} {time.time() - t0:.0f}s", flush=True)
    return surf_of, how, hits, frames, sgs, dict(inherited=ninh, inherit_fail=nfail, runtime_s=round(time.time() - t0, 1))


def line_ransac(P, rng, it=300, tol=0.03):
    """3D line through points (contact points lie on a plane): returns (c, d, inlier mask) or None."""
    if len(P) < 20:
        return None
    best, bd, bc = -1, None, None
    for _ in range(it):
        a, b = P[rng.choice(len(P), 2, replace=False)]; d = b - a; L = np.linalg.norm(d)
        if L < 0.05:
            continue
        d /= L; r = P - a; dist = np.linalg.norm(r - np.outer(r @ d, d), axis=1); sc = int((dist < tol).sum())
        if sc > best:
            best, bd, bc = sc, d, a
    if bd is None:
        return None
    for _ in range(2):
        r = P - bc; inl = np.linalg.norm(r - np.outer(r @ bd, bd), axis=1) < tol
        if inl.sum() < 3:
            return None
        c = P[inl].mean(0); _, _, vt = np.linalg.svd(P[inl] - c, full_matrices=False); bd, bc = vt[0], c
    r = P - bc; inl = np.linalg.norm(r - np.outer(r @ bd, bd), axis=1) < tol
    return bc, bd, inl


def vplane_from_line(c, d, up):
    n = np.cross(d, up); n /= np.linalg.norm(n); return n, -float(n @ c)


def vplane_ransac(P, up, rng, it=300, tol=0.03):
    """vertical plane (normal perpendicular to up) through 3D points (BA sparse)."""
    if len(P) < 15:
        return None
    best, bn, bo = -1, None, None
    for _ in range(it):
        a, b = P[rng.choice(len(P), 2, replace=False)]; n = np.cross(b - a, up); nn = np.linalg.norm(n)
        if nn < 0.05:
            continue
        n /= nn; o = -float(n @ a); sc = int((np.abs(P @ n + o) < tol).sum())
        if sc > best:
            best, bn, bo = sc, n, o
    if bn is None:
        return None
    inl = np.abs(P @ bn + bo) < tol
    if inl.sum() < 15 or inl.mean() < 0.6:
        return None
    Q = P[inl]; h1 = np.cross(up, bn); h1 /= np.linalg.norm(h1); c = Q.mean(0)
    return bn, -float(bn @ c), inl


def fallback_pass(D, surfs, surf_of, how, hits, frames, sgs, up, Fi, Ci):
    """wall segments still without a plane (no own points, inheritance failed): (1) BA2 sparse px in the mask -> vertical plane,
    (2) floor-contact line (mask bottom boundary px touching the SAM floor mask, rays x main floor plane) -> vertical plane,
    (3) ceiling-contact line (top boundary px touching the ceiling mask x main ceiling plane). Per segment, then matched to an existing wall
    surface (angle < 5 deg, |median d| of its defining points < 5 cm, inside its support) or grouped into new surfaces (>= 2 keyframes).
    how codes: 3 = BA-sparse, 4 = floor-contact, 5 = ceiling-contact."""
    kf, T, K, W, H, vm = cams(); rng = np.random.default_rng(1)
    seg_of = {(int(D["ci"][q]), int(D["j"][q])): q for q in range(len(D["kf"]))}
    fail = [q for q in range(len(D["kf"])) if surf_of[q] < 0 and grp_of(D["cls"][q]) == "wall"]
    fail_ci = sorted({int(D["ci"][q]) for q in fail}); cand = {}; chk = []
    cstat = {"floor": [0, 0, 0, 0], "ceiling": [0, 0, 0, 0]}   # segs tried, >= 15 contact px, line rejected, line ok
    nF = surfs[Fi].n if Fi is not None else None
    for ci in fail_ci:
        i = kf[ci]; cls, inst, icls, sc = planar_label(i, H, W); Zs = sparse_load(i, H, W); C = T[ci][:3, 3]
        for j, c, m in seg_masks(i, H, W, cls, inst, icls):
            q = seg_of.get((ci, int(j)))
            if q is None or surf_of[q] >= 0 or grp_of(c) != "wall":
                continue
            m = m & vm; rec = dict(kf=int(i), ci=ci)
            ys, xs = np.nonzero(m & np.isfinite(Zs))
            if len(ys) >= 15:
                Pb = backproject(ys, xs, Zs[ys, xs], T[ci], K); r = vplane_ransac(Pb, up, rng)
                if r is not None:
                    rec["sparse"] = (r[0], r[1], Pb[r[2]])
            for key, lab, Si, sgn in (("floor", 1, Fi, 1), ("ceiling", 3, Ci, -1)):
                if Si is None:
                    continue
                nb = np.zeros_like(m)
                for k in range(1, 5):   # px whose neighbour k px below (floor) / above (ceiling) is that class and not this wall
                    if sgn > 0:
                        nb[:-k] |= (cls[k:] == lab) & ~m[k:]
                    else:
                        nb[k:] |= (cls[:-k] == lab) & ~m[:-k]
                ys, xs = np.nonzero(m & nb)
                cstat[key][0] += 1; cstat[key][1] += int(len(ys) >= 15)
                if len(ys) < 15:
                    continue
                dr = rays(ys, xs, T[ci], K); t, ok = hit(C, dr, surfs[Si].n, surfs[Si].o)
                if ok.sum() < 15:
                    continue
                X = C + t[ok, None] * dr[ok]; lr = line_ransac(X, rng)
                if lr is None or lr[2].sum() < 15 or np.ptp(X[lr[2]] @ lr[1]) < 0.2:
                    cstat[key][2] += 1; continue
                cstat[key][3] += 1
                n, o = vplane_from_line(lr[0], lr[1], up); rec[key] = (n, o, X[lr[2]])
            if "floor" in rec and "ceiling" in rec:   # check: both contact lines should give the same wall plane
                nf, of, Xf = rec["floor"]; nc, oc, Xc = rec["ceiling"]
                chk.append(dict(seg=int(q), kf=int(i), angle_deg=round(ang(nf, nc), 2), offset_cm=round(float(np.median(np.abs(Xc @ nf + of))) * 100, 1)))
            for key, code in (("sparse", 3), ("floor", 4), ("ceiling", 5)):
                if key in rec:
                    n, o, X = rec[key]
                    if C @ n + o < 0:
                        n, o = -n, -o
                    cand[q] = dict(code=code, n=n, o=o, X=X, ci=ci, kf=int(i)); break
    # match to existing wall surfaces, else group
    newg = []; nmatch = 0
    for q in sorted(cand, key=lambda q: -len(cand[q]["X"])):
        cq = cand[q]; best = None; bd = 0.05
        for k, S_ in enumerate(surfs):
            if S_.g != "wall" or ang(cq["n"], S_.n) > 5:
                continue
            d = abs(float(np.median(cq["X"] @ S_.n + S_.o)))
            if d < bd and in_grid(sgs[k], cq["X"]).mean() >= 0.5 if k < len(sgs) else False:
                best, bd = k, d
        if best is not None:
            surf_of[q] = best; how[q] = cq["code"]; nmatch += 1; continue
        gb = None
        for g in newg:
            if ang(cq["n"], g["n"]) > 5 or abs(float(np.median(cq["X"] @ g["n"] + g["o"]))) > 0.05:
                continue
            if cKDTree(g["X"]).query(cq["X"], k=1)[0].min() > 1.0:
                continue
            gb = g; break
        if gb is None:
            newg.append(dict(n=cq["n"], o=cq["o"], X=cq["X"], segs=[q], kfs={cq["kf"]}, codes=[cq["code"]]))
        else:
            gb["X"] = np.concatenate([gb["X"], cq["X"]]); gb["segs"].append(q); gb["kfs"].add(cq["kf"]); gb["codes"].append(cq["code"])
    added = []; single = []
    for g in newg:
        if len(g["kfs"]) < 2:
            single += g["segs"]; continue
        code = max(set(g["codes"]), key=g["codes"].count)
        X = g["X"]
        if code in (4, 5):
            lr = line_ransac(X, rng, 500); n, o = vplane_from_line(lr[0], lr[1], up) if lr is not None else (g["n"], g["o"])
        else:
            r = vplane_ransac(X, up, rng, 500); n, o = (r[0], r[1]) if r is not None else (g["n"], g["o"])
        cams_c = np.array([T[int(D["ci"][q])][:3, 3] for q in g["segs"]])
        if np.median(cams_c @ n + o) < 0:
            n, o = -n, -o
        S_ = Surf("wall", g["segs"][0], X, n, o); S_.members = []; S_.fallback = list(g["segs"]); S_.source = {3: "BA-sparse", 4: "floor-contact", 5: "ceiling-contact"}[code]
        k = len(surfs); surfs.append(S_); added.append(k)
        t1, t2 = frame(n, up, "wall"); frames.append((t1, t2, -o * n)); hits.append([])
        for q, cd in zip(g["segs"], g["codes"]):
            surf_of[q] = k; how[q] = cd
    # support hits for every fallback-assigned segment
    tgt = {q for q in cand if surf_of[q] >= 0}
    for ci in sorted({int(D["ci"][q]) for q in tgt}):
        i = kf[ci]; cls, inst, icls, sc = planar_label(i, H, W); Z, mt = ffs_load(i); C = T[ci][:3, 3]
        for j, c, m in seg_masks(i, H, W, cls, inst, icls):
            q = seg_of.get((ci, int(j)))
            if q not in tgt:
                continue
            k = surf_of[q]; S_ = surfs[k]; m = m & vm
            ys, xs = np.nonzero(m[::3, ::3]); ys, xs = ys * 3, xs * 3
            dr = rays(ys, xs, T[ci], K); t, ok = hit(C, dr, S_.n, S_.o)
            bad = mt[ys, xs] & (np.abs(Z[ys, xs] - t) > np.maximum(0.05, 0.03 * t)); ok &= ~bad
            X = C + t[ok, None] * dr[ok]; t1, t2, p0 = frames[k]; Qp = X - p0
            hits[k].append((np.full(ok.sum(), q, np.int32), (Qp @ t1).astype(np.float32), (Qp @ t2).astype(np.float32)))
    return dict(contact_stats_tried_ge15px_linerej_lineok=cstat, failed_wall_segs=len(fail), with_candidate=len(cand), matched_existing=nmatch, new_surfaces=added, single_kf_unused=len(single),
                cand_by_source={nm: sum(1 for c in cand.values() if c["code"] == cd) for cd, nm in ((3, "BA-sparse"), (4, "floor-contact"), (5, "ceiling-contact"))},
                floor_vs_ceiling_check=dict(n=len(chk), median_offset_cm=float(np.median([c["offset_cm"] for c in chk])) if chk else None,
                                            median_angle_deg=float(np.median([c["angle_deg"] for c in chk])) if chk else None, per_seg=chk[:50]))


def fill_holes(m):
    m = m.astype(np.uint8); ff = np.pad(m, 1).copy(); mk = np.zeros((ff.shape[0] + 2, ff.shape[1] + 2), np.uint8)
    cv2.floodFill(ff, mk, (0, 0), 1); return (m | (1 - ff[1:-1, 1:-1])).astype(bool)


def extent_masks(surfs, hits, frames, up):
    out = []
    for k, S_ in enumerate(surfs):
        segs = np.concatenate([h[0] for h in hits[k]]) if hits[k] else np.zeros(0, np.int32)
        u = np.concatenate([h[1] for h in hits[k]]).astype(np.float64) if hits[k] else np.zeros(0)
        v = np.concatenate([h[2] for h in hits[k]]).astype(np.float64) if hits[k] else np.zeros(0)
        t1, t2, p0 = frames[k]; Pm = S_.allP() - p0
        u = np.concatenate([u, Pm @ t1]); v = np.concatenate([v, Pm @ t2]); segs = np.concatenate([segs, np.full(len(Pm), -1, np.int32)])
        lo_u, hi_u = np.percentile(u, 0.2) - 0.8, np.percentile(u, 99.8) + 0.8
        lo_v, hi_v = np.percentile(v, 0.2) - 0.8, np.percentile(v, 99.8) + 0.8
        sel = (u >= lo_u) & (u <= hi_u) & (v >= lo_v) & (v <= hi_v); u, v, segs = u[sel], v[sel], segs[sel]
        nu = int((hi_u - lo_u) / CELL) + 1; nv = int((hi_v - lo_v) / CELL) + 1
        iu = ((u - lo_u) / CELL).astype(np.int64); iv = ((v - lo_v) / CELL).astype(np.int64)
        key = (iv * nu + iu) * (len(surfs) * 0 + 1)
        pair = np.unique(np.stack([key, segs.astype(np.int64)], 1), axis=0)
        cnt = np.bincount(pair[:, 0], minlength=nu * nv).reshape(nv, nu)
        nseg = len(S_.members) + sum(1 for _ in [])
        thr = 2 if len(set(segs.tolist())) >= 4 else 1
        m = cnt >= thr
        m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))).astype(bool)
        m = fill_holes(m)
        nl, lab, st, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8), 8)
        if nl > 2:
            areas = st[1:, cv2.CC_STAT_AREA] * CELL * CELL; big = np.argmax(areas) + 1
            m = np.isin(lab, [big] + [q + 1 for q in range(nl - 1) if areas[q] >= 0.05])
        out.append(dict(mask=m, u0=lo_u, v0=lo_v, raw_cells=int((cnt >= thr).sum())))
    return out


def cell_points(e, fr):
    t1, t2, p0 = fr; nv, nu = e["mask"].shape
    U = e["u0"] + (np.arange(nu) + 0.5) * CELL; V = e["v0"] + (np.arange(nv) + 0.5) * CELL
    UU, VV = np.meshgrid(U, V)
    return p0 + UU[..., None] * t1 + VV[..., None] * t2   # (nv, nu, 3)


def band_fill(m, dist, key, band=0.5):
    """fill cells with 0 <= dist <= max(dist of filled cells in band) per key bin."""
    inb = (dist >= 0) & (dist <= band)
    ks = key[inb & m]
    if not len(ks):
        return m, 0
    mx = {}
    for kk, dd in zip(ks, dist[inb & m]):
        if dd > mx.get(kk, -1):
            mx[kk] = dd
    kmax = np.full(dist.shape, -1.0)
    flat_k = key[inb]; vals = np.array([mx.get(kk, -1.0) for kk in flat_k]); kmax[inb] = vals
    add = inb & (dist <= kmax) & ~m
    return m | add, int(add.sum())


def corners(surfs, ext, frames, up, cam_c):
    log = []
    fl = [k for k, S_ in enumerate(surfs) if S_.g == "floor"]; ce = [k for k, S_ in enumerate(surfs) if S_.g == "ceiling"]
    area = lambda k: ext[k]["mask"].sum()
    F = max(fl, key=area) if fl else None; Cc = max(ce, key=area) if ce else None
    pts = {k: cell_points(ext[k], frames[k]) for k in range(len(surfs))}
    walls = [k for k, S_ in enumerate(surfs) if S_.g == "wall"]
    # wall vertical fill to floor / ceiling
    for k in walls:
        if F is None:
            break
        m = ext[k]["mask"]; Pc = pts[k]; h = Pc @ surfs[F].n + surfs[F].o
        dc = (Pc @ surfs[Cc].n + surfs[Cc].o) if Cc is not None else None
        cols = np.nonzero(m.any(0))[0]; add = 0; m2 = m.copy()
        for c in cols:
            htop = h[m[:, c], c].max()
            if dc is not None and (dc[m[:, c], c].min() < 0.6):
                colfill = (h[:, c] >= 0) & (dc[:, c] >= 0)
            else:
                colfill = (h[:, c] >= 0) & (h[:, c] <= htop)
            m2[:, c] |= colfill
        m2 &= (h >= -0.0)
        if dc is not None:
            m2 &= (dc >= -0.0)
        add = int(m2.sum()) - int(m.sum()); ext[k]["mask"] = m2; log.append(dict(op="wall_vfill", s=k, add_cells=add))
    # pairwise: A clipped/extended against plane B
    def pair(a, b, along, band):
        A, B = surfs[a], surfs[b]; m = ext[a]["mask"]
        if not m.any() or not ext[b]["mask"].any():
            return
        dB = pts[a] @ B.n + B.o; dA_b = pts[b] @ A.n + A.o
        nearA = m & (np.abs(dB) < band); nearB = ext[b]["mask"] & (np.abs(dA_b) < band)
        if nearA.sum() < 5 or nearB.sum() < 5:
            return
        pa = pts[a][nearA]; pb = pts[b][nearB]
        pa = pa[:: max(1, len(pa) // 3000)]; pb = pb[:: max(1, len(pb) // 3000)]
        dmin, _ = cKDTree(pb).query(pa, k=1)
        if dmin.min() > band:
            return
        s = 1.0 if np.sum(dB[m] > 0) >= np.sum(dB[m] < 0) else -1.0; sd = s * dB
        la = pts[a] @ along; lb = pts[b][ext[b]["mask"]] @ along
        span = (la >= lb.min() - 0.3) & (la <= lb.max() + 0.3)    # only where B exists along the intersection line
        sd = np.where(span, sd, -9.0)
        past = m & (sd < -0.02) & span
        did = {}
        if past.sum() < 0.15 * m.sum():
            m = m & ~past; did["clip_cells"] = int(past.sum())
        else:
            did["clip_skipped_cells"] = int(past.sum())
        key = np.round((pts[a] @ along) / CELL).astype(np.int64)
        m, add = band_fill(m, sd, key, band); did["fill_cells"] = add
        ext[a]["mask"] = m; log.append(dict(op="pair", a=a, b=b, **did))
    for a in walls:
        for b in walls:
            if a != b and ang(surfs[a].n, surfs[b].n) > 30:
                L = np.cross(surfs[a].n, surfs[b].n); L /= np.linalg.norm(L); pair(a, b, L, BAND_WALL)
    for a in [x for x in (F, Cc) if x is not None]:
        for b in walls:
            L = np.cross(surfs[a].n, surfs[b].n); L /= np.linalg.norm(L); pair(a, b, L, BAND_FLOOR)
    return F, Cc, log


def triangulate(m, e, fr):
    m8 = m.astype(np.uint8); cs, _ = cv2.findContours(m8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    V2 = []; Fs = []; nv0 = 0
    for c in cs:
        if cv2.contourArea(c) < 4:
            continue
        ap = cv2.approxPolyDP(c, 0.75, True)[:, 0, :].astype(np.float64)
        bd = []
        for q in range(len(ap)):
            p1, p2 = ap[q], ap[(q + 1) % len(ap)]; L = np.linalg.norm(p2 - p1); nseg = max(1, int(np.ceil(L / 5)))
            for t in range(nseg):
                bd.append(p1 + (p2 - p1) * t / nseg)
        bd = np.array(bd)
        cm = np.zeros_like(m8); cv2.drawContours(cm, [c], -1, 1, -1)
        er = cv2.erode(cm, np.ones((5, 5), np.uint8)); yy, xx = np.mgrid[0:m.shape[0]:15, 0:m.shape[1]:15]
        inner = np.stack([xx.ravel(), yy.ravel()], 1); inner = inner[er[inner[:, 1], inner[:, 0]] > 0].astype(np.float64)
        Pt = np.concatenate([bd, inner]) + 0.0
        x0, y0 = Pt.min(0) - 2; x1, y1 = Pt.max(0) + 2
        sub = cv2.Subdiv2D((int(np.floor(x0)), int(np.floor(y0)), int(np.ceil(x1 - x0)) + 2, int(np.ceil(y1 - y0)) + 2))
        idx = {}
        for q, p in enumerate(Pt):
            sub.insert((float(p[0]), float(p[1])))
        tl = sub.getTriangleList().reshape(-1, 3, 2)
        tree = cKDTree(Pt)
        for tri in tl:
            if (tri[:, 0] < x0).any() or (tri[:, 0] > x1).any() or (tri[:, 1] < y0).any() or (tri[:, 1] > y1).any():
                continue
            cx, cy = tri.mean(0); ix, iy = int(np.clip(cx, 0, m.shape[1] - 1)), int(np.clip(cy, 0, m.shape[0] - 1))
            if not cm[iy, ix]:
                continue
            _, ii = tree.query(tri, k=1)
            if len(set(ii.tolist())) < 3:
                continue
            Fs.append(ii + nv0)
        V2.append(Pt); nv0 += len(Pt)
    if not V2:
        return np.zeros((0, 2)), np.zeros((0, 3), int)
    return np.concatenate(V2), np.array(Fs, np.int64).reshape(-1, 3)


def main():
    t0 = time.time(); D = dict(np.load(OUT / "segs.npz"))
    kf, T, K, W, H, vm = cams(); cam_c = T[:, :3, 3]
    up, surfs, dissolved, rej, it = group(D, cam_c)
    t_group = time.time() - t0; print(f"group: {len(surfs)} surfaces, dissolved segs {len(dissolved)}, class-rejected {rej}, merge it {it}, {t_group:.0f}s", flush=True)
    surf_of, how, hits, frames, sgs, ainfo = assign_and_support(D, surfs, dissolved, up)
    npt = lambda k: len(surfs[k].allP())
    Fi = max([k for k, S_ in enumerate(surfs) if S_.g == "floor"], key=npt, default=None)
    Ci = max([k for k, S_ in enumerate(surfs) if S_.g == "ceiling"], key=npt, default=None)
    finfo = fallback_pass(D, surfs, surf_of, how, hits, frames, sgs, up, Fi, Ci); print("fallback", {k: v for k, v in finfo.items() if k != "floor_vs_ceiling_check"}, finfo["floor_vs_ceiling_check"]["median_offset_cm"], flush=True)
    for k, S_ in enumerate(surfs):   # members after inheritance (own points of inherited segs are not used for the plane)
        S_.inherited = [int(s) for s in np.nonzero((surf_of == k) & (how == 2))[0]]
        S_.fb = [int(s) for s in np.nonzero((surf_of == k) & (how >= 3))[0]]
        if not hasattr(S_, "source"):
            S_.source = "own points"
    wallseg = np.array([grp_of(c) == "wall" for c in D["cls"]]); apx = D["area_px"].astype(np.int64)
    src_px = {nm: int(apx[wallseg & (surf_of >= 0) & (how == cd)].sum()) for cd, nm in ((1, "own points"), (2, "inherited"), (3, "BA-sparse"), (4, "floor-contact"), (5, "ceiling-contact"))}
    src_px["none"] = int(apx[wallseg & (surf_of < 0)].sum()); tot = sum(src_px.values())
    wall_px_by_source = {k: dict(px=v, share=round(v / max(1, tot), 4)) for k, v in src_px.items()}
    unfilled = [dict(seg=int(q), kf=int(D["kf"][q]), area_px=int(apx[q])) for q in np.nonzero(wallseg & (surf_of < 0))[0]]
    ext = extent_masks(surfs, hits, frames, up)
    F, Cc, clog = corners(surfs, ext, frames, up, cam_c)
    rows = []; Vall = []; save = {}
    for k, S_ in enumerate(surfs):
        P = S_.allP(); d = P @ S_.n + S_.o; inl = np.abs(d) < OFF
        e = ext[k]; m = e["mask"]; V2, Fc = triangulate(m, e, frames[k])
        t1, t2, p0 = frames[k]
        U = e["u0"] + V2[:, 0] * CELL; Vv = e["v0"] + V2[:, 1] * CELL
        X = p0 + U[:, None] * t1 + Vv[:, None] * t2
        allm = S_.members + S_.inherited + S_.fb
        kfs = sorted({int(D["kf"][s]) for s in allm})
        doors = sum(1 for s in allm if D["cls"][s] == 4)
        typ = S_.g if not (S_.g == "wall" and doors > 0.5 * len(allm)) else "door"
        a_up = float(np.degrees(np.arccos(np.clip(abs(S_.n @ up), 0, 1))))
        rows.append(dict(id=k, type=typ, n=np.round(S_.n, 4).tolist(), o=round(S_.o, 4), n_kf=len(kfs), n_seg_own=len(S_.members), n_seg_inherited=len(S_.inherited), n_seg_fallback=len(S_.fb), source=S_.source,
                         fallback_sources=sorted({ {3: 'BA-sparse', 4: 'floor-contact', 5: 'ceiling-contact'}[int(how[q])] for q in S_.fb}),
                         n_points=int(len(P)), n_points_vox2cm=int(len(vox_idx(P, 0.02))), inlier_share_3cm=round(float(inl.mean()), 3),
                         rms_cm=round(float(np.sqrt(np.mean(d[inl] ** 2)) * 100), 2), mad_cm=round(float(np.median(np.abs(d)) * 100), 2),
                         area_m2=round(float(m.sum() * CELL * CELL), 2), raw_support_m2=round(e["raw_cells"] * CELL * CELL, 2),
                         angle_to_up_deg=round(a_up, 2), door_segs=doors, tris=int(len(Fc))))
        save[f"s{k}_mask"] = m; save[f"s{k}_frame"] = np.array([t1, t2, p0]); save[f"s{k}_uv0"] = np.array([e["u0"], e["v0"]])
        save[f"s{k}_V"] = X; save[f"s{k}_V2"] = V2; save[f"s{k}_F"] = Fc; save[f"s{k}_n"] = np.r_[S_.n, S_.o]
    np.savez_compressed(OUT / "surfaces.npz", up=up, cell=CELL, n=len(surfs), **save)
    np.savez_compressed(OUT / "seg_assign.npz", surf_of=surf_of, how=how)
    info = dict(made=time.strftime("%F %T"), script=__file__, inputs=[str(OUT / "segs.npz")], up=up.tolist(), n_surfaces=len(surfs),
                n_seg=len(D["kf"]), n_seg_own_input=int(D["own"].sum()), class_rejected=rej, dissolved_segs=len(dissolved), merge_iters=it,
                assign=ainfo, fallback=finfo, wall_px_by_source=wall_px_by_source, unfilled_wall_segs=unfilled, main_floor=F, main_ceiling=Cc, corner_log=clog,
                params=dict(angle_deg=ANG, offset_m=OFF, vox_touch_m=VOXS, merge_gap_m=MERGE_GAP, band_wall_m=BAND_WALL, band_floor_m=BAND_FLOOR, cell_m=CELL), surfaces=rows, runtime_s=round(time.time() - t0, 1),
                totals=dict(by_type={t: sum(1 for r in rows if r["type"] == t) for t in ("floor", "wall", "door", "ceiling")},
                            area_m2=round(sum(r["area_m2"] for r in rows), 2)))
    jdump(info, OUT / "surfaces.json")
    for r in rows:
        print(r, flush=True)
    print("DONE", info["totals"], info["runtime_s"], flush=True)


if __name__ == "__main__":
    main()
