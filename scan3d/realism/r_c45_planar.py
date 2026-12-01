#!/usr/bin/env python3
"""realism_20261129 c45 - planar mesh (gate: runs/realism_20261129/c45/GATE.md, written before this script). CPU only.

Subcommands
  synth                  synthetic test (noisy 5 x 4 x 2.5 m box room, sigma 1 cm, 10 % of wall triangles deleted as 5-40 cm holes,
                         40 cm sphere on the floor, 0.9 x 2.0 m door with a next room behind it (floor + far wall 3 m behind the
                         door wall; ground truth for the depth maps only, not in the mesh); 48 synthetic keyframe depth maps
                         that see through the door) -> c45/synth.json with the four pass numbers.
  planes IN_MESH OUT_DIR plane step 1-4 on IN_MESH (ba2 world; free-space test with ffsonly_ba2/fused FFS depth of the EVEN-index
                         keyframes of cams() = set A) -> OUT_DIR/planar.ply + planes.json + planes_aux.npz
  poses                  12 NEW close-up poses (c17 procedure, anchors offset by half a step) cast against M0 -> c45/poses.npz/json
  measure                P1 P2 P3 P4 P5 -> c45/result.json
  duel                   CU renders of M0 / M1 + 12 random left/right pairs + 2 controls -> c45/duel/pair_XX.png, c45/duel_key.json

Plane step (gate numbers fixed; worker choices marked W):
  1 planes: iterative RANSAC (open3d segment_plane, W: 2 cm threshold, 2000 iterations, seeded) on the not-yet-used vertices. The
    plane's candidate set = vertices within 3 cm whose normal is within 25 deg of the (signed) plane normal; split into connected 2 cm
    grid regions (W: 5x5 closing before labelling); each region is refitted (SVD, 2 rounds, membership re-evaluated on the refit
    plane inside the region dilated by 1 cell). Kept if inlier area (1/3 of adjacent face area per vertex) >= 0.25 m2 and inlier RMS
    distance <= 1.5 cm. Inliers are removed from the pool (each vertex belongs to at most one plane).
    W: vertex normal = PCA normal of the vertices within 5 cm (open3d estimate_normals, max 64 nn), sign of the area-weighted mesh
    vertex normal averaged over 10 mesh rings (connectivity only) (PCA = tessellation-independent; the signed, ring-smoothed sign
    keeps the underside of an object that touches a floor from matching the floor even when its own pole region is crumpled).
    W: plane normal sign = majority of the inlier mesh normals, then checked against the keyframes that see the patch centre
    (FFS depth agrees within max(5 cm, 5 %)); if those cameras are on the other side the plane normal is flipped.
  2 snap: exactly the step-1 inliers (distance <= 3 cm AND normal within 25 deg AND inside the patch region) are projected onto the
    plane; nothing else moves.
  3 fill: per plane, 2 cm cells in plane coordinates. Outline = W: raster alpha shape = morphological closing of the inlier-vertex
    occupancy with a disk of radius 25 cm (fills concavities / holes narrower than ~50 cm, never grows the outer outline).
    Hole cell = inside the outline and at least one of its 2 x 2 sub-samples (1 cm) not covered by the snapped mesh (ray along -n from
    4 cm in front, hit within +-4 cm of the plane). Free-space test on the cell centre with set A (seen through = valid FFS depth
    (F == 1) farther than the cell by > max(5 cm, 5 %)); a cell seen through by >= 3 set-A keyframes stays open.
    W (conservative: only fills less): the stay-open set grows to every hole cell within 8 cells (16 cm,
    Chebyshev) of a seen-through cell (8 = the smallest value that passed the synthetic door test; 3 and 5 left threshold corner cells), so the rim cells of a
    real opening (whose centre ray grazes the jamb / threshold) stay open with it.
    W: fill = welded 2 cm grid quads (two triangles per cell) on the plane, set back 1 mm behind it (so the existing triangles stay
    in front where they exist; no z-fight), winding = plane normal (facing the cameras).
  4 simplify: W: NOT applied (optional in the gate; decimation would change the plane / object junction and the triangle density
    the baker works on).  Plane faces whose winding disagrees with the camera-facing plane normal are flipped (winding consistency).
"""
import hashlib, json, os, sys, time
from pathlib import Path

for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "8")
os.environ["CUDA_VISIBLE_DEVICES"] = ""
import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
SC3 = HERE.parent
sys.path.insert(0, str(SC3 / "appear")); sys.path.insert(0, str(HERE))
R = SC3 / "runs/realism_20261129"; C45 = R / "c45"; RV = R / "ruler_v2"
V2 = SC3 / "runs/gsmap_20261125_121801_v2"; B2 = V2 / "ffsonly_ba2/b"; FUSED = V2 / "ffsonly_ba2/fused"
OLD_GLB = B2 / "tex_121801_ffsonly2.glb"; M0_GEOM = B2 / "e3c.ply"
M0_GLB = C45 / "m0/tex_m0.glb"; M1_DIR = C45 / "m1"; M1_PLY = M1_DIR / "planar.ply"; M1_GLB = M1_DIR / "tex_m1.glb"
SEED = 20261201
# gate numbers (fixed)
AREA_MIN, RMS_MAX, SNAP_D, SNAP_ANG, CELL = 0.25, 0.015, 0.03, 25.0, 0.02
SEE_N, SEE_ABS, SEE_REL = 3, 0.05, 0.05
# worker choices
RANSAC_D, RANSAC_IT, NORMAL_R, ALPHA_R, SET_BACK, COVER_BAND, MAX_PLANE_IT, MAX_FAILS = 0.02, 2000, 0.05, 0.25, 0.001, 0.04, 250, 40
SIGN_RINGS, REJ_GROW = 10, 8
NOHIT = 4294967295


def now():
    return time.strftime("%F %T")


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 24), b""):
            h.update(b)
    return h.hexdigest()


def wjson(p, d):
    Path(p).parent.mkdir(parents=True, exist_ok=True); Path(p).write_text(json.dumps(d, indent=1))


# ------------------------------------------------------------------ geometry helpers
def face_normals(V, F):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); a = np.linalg.norm(fn, axis=1)
    return fn / np.maximum(a, 1e-15)[:, None], 0.5 * a


def vert_normals_area(V, F):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); a = 0.5 * np.linalg.norm(fn, axis=1)
    vn = np.zeros_like(V); va = np.zeros(len(V))
    for k in range(3):
        for c in range(3):
            vn[:, c] += np.bincount(F[:, k], weights=fn[:, c], minlength=len(V))
        va += np.bincount(F[:, k], weights=a / 3, minlength=len(V))
    return vn / np.maximum(np.linalg.norm(vn, axis=1), 1e-15)[:, None], va


def smooth_normals(V, F, vn, iters=SIGN_RINGS):
    """mesh vertex normals averaged over the mesh graph (iters rings, connectivity only: separate objects never mix)."""
    import scipy.sparse as sp
    e = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); n = len(V)
    A = sp.coo_matrix((np.ones(2 * len(e)), (np.r_[e[:, 0], e[:, 1]], np.r_[e[:, 1], e[:, 0]])), shape=(n, n)).tocsr()
    A.data[:] = 1.0; A = A + sp.identity(n, format="csr"); s = vn.copy()
    for _ in range(iters):
        s = A @ s; s /= np.maximum(np.linalg.norm(s, axis=1), 1e-15)[:, None]
    return s


def pca_normals(V, vn):
    import open3d as o3d
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(V))
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=NORMAL_R, max_nn=64))
    n = np.asarray(pc.normals).copy(); s = np.sign((n * vn).sum(1)); s[s == 0] = 1
    return n * s[:, None]


def basis(n):
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(n, a); u /= np.linalg.norm(u); return u, np.cross(n, u)   # u x v = n


def scene(V, F):
    import open3d as o3d
    sc = o3d.t.geometry.RaycastingScene(nthreads=8)
    sc.add_triangles(o3d.core.Tensor(np.ascontiguousarray(V, np.float32)), o3d.core.Tensor(np.ascontiguousarray(F, np.uint32))); return sc


def cast(sc, O, D):
    import open3d as o3d
    O = np.broadcast_to(O, D.shape)
    r = sc.cast_rays(o3d.core.Tensor(np.ascontiguousarray(np.concatenate([O, D], 1), np.float32)), nthreads=8)
    return r["t_hit"].numpy(), r["primitive_ids"].numpy().astype(np.int64), r["primitive_uvs"].numpy()


# ------------------------------------------------------------------ cameras for the free-space test
class Cams:
    """list of keyframes (T cam->world, K, W, H, depth Z (z-depth), valid mask)."""
    def __init__(self, items):
        self.items = items

    def seen_through(self, X):
        cnt = np.zeros(len(X), np.int32)
        for T, K, W, H, Z, ok in self.items:
            Xc = (X - T[:3, 3]) @ T[:3, :3]; z = Xc[:, 2]; fr = z > 0.05; zs = np.where(fr, z, 1.0)
            u = np.round(K[0, 0] * Xc[:, 0] / zs + K[0, 2] - 0.5).astype(np.int64); v = np.round(K[1, 1] * Xc[:, 1] / zs + K[1, 2] - 0.5).astype(np.int64)
            ins = fr & (u >= 0) & (u < W) & (v >= 0) & (v < H); ii = np.flatnonzero(ins)
            d = Z[v[ii], u[ii]]; vd = ok[v[ii], u[ii]]
            st = vd & (d > z[ii] + np.maximum(SEE_ABS, SEE_REL * z[ii]))
            cnt[ii[st]] += 1
        return cnt

    def facing_sign(self, X, n):
        """+1/-1 votes of the keyframes whose depth agrees with point X: side of the plane (normal n) the camera is on."""
        pos = neg = 0
        for T, K, W, H, Z, ok in self.items:
            Xc = (X - T[:3, 3]) @ T[:3, :3]; z = Xc[2]
            if z <= 0.05:
                continue
            u = int(round(K[0, 0] * Xc[0] / z + K[0, 2] - 0.5)); v = int(round(K[1, 1] * Xc[1] / z + K[1, 2] - 0.5))
            if not (0 <= u < W and 0 <= v < H) or not ok[v, u] or abs(Z[v, u] - z) > max(SEE_ABS, SEE_REL * z):
                continue
            if (T[:3, 3] - X) @ n >= 0:
                pos += 1
            else:
                neg += 1
        return pos, neg


def real_cams(parity):
    """keyframes of cams() with index % 2 == parity (0 = set A, 1 = set B); FFS-only fused depth, valid = F == 1."""
    from common import cams
    kf, T, K, (W, H), _ = cams(); items = []
    for c in range(parity, len(kf), 2):
        d = np.load(FUSED / f"{int(kf[c]):05d}.npz"); Z = d["Z"].astype(np.float32); ok = (d["F"] == 1) & np.isfinite(Z) & (Z > 0)
        items.append((T[c], K, W, H, np.where(ok, Z, 0).astype(np.float32), ok))
    return Cams(items), [int(kf[c]) for c in range(parity, len(kf), 2)]


# ------------------------------------------------------------------ plane step
def detect_planes(V, N, VA, log):
    import open3d as o3d
    cosA = np.cos(np.deg2rad(SNAP_ANG)); rng = np.random.default_rng(SEED)
    avail = np.ones(len(V), bool); planes = []; fails = 0; n_it = 0
    for it in range(MAX_PLANE_IT):
        idx = np.flatnonzero(avail); n_it = it + 1
        if len(idx) < 100 or VA[idx].sum() < AREA_MIN:
            break
        sub = idx if len(idx) <= 300000 else np.sort(rng.choice(idx, 300000, replace=False))
        o3d.utility.random.seed(SEED + it)
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(V[sub]))
        pl, _ = pc.segment_plane(RANSAC_D, 3, RANSAC_IT)
        n = np.array(pl[:3], np.float64); d = float(pl[3]); s = np.linalg.norm(n); n /= s; d /= s
        dist = V[idx] @ n + d; near = np.abs(dist) <= SNAP_D
        if near.sum() == 0:
            fails += 1; continue
        if (VA[idx[near], None] * N[idx[near]]).sum(0) @ n < 0:
            n, d = -n, -d
        cand = near & (N[idx] @ n >= cosA); kept = []
        if cand.sum() >= 10:
            kept = split_fit(V, N, VA, avail, idx[cand], n, d, cosA)
        for p in kept:
            p["id"] = len(planes); p["ransac_it"] = it; planes.append(p); avail[p["inl"]] = False
        avail[idx[cand]] = False
        if not kept:
            avail[idx[near]] = False; fails += 1
        else:
            fails = 0
        if fails >= MAX_FAILS:
            break
    log(f"planes: {len(planes)} kept after {n_it} RANSAC iterations")
    return planes


def grid_of(P2, pad):
    mn = P2.min(0) - pad; ij = np.floor((P2 - mn) / CELL).astype(np.int64); sz = ij.max(0) + 1 + int(np.ceil(pad / CELL))
    return mn, ij, (int(sz[1]), int(sz[0]))   # (rows = v, cols = u)


def split_fit(V, N, VA, avail, ids, n, d, cosA):
    u, v = basis(n); o = -d * n
    P2 = (V[ids] - o) @ np.stack([u, v], 1); mn, ij, (gh, gw) = grid_of(P2, 4 * CELL)
    occ = np.zeros((gh, gw), np.uint8); occ[ij[:, 1], ij[:, 0]] = 1
    occ = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    nc, lab = cv2.connectedComponents(occ, connectivity=8); plab = lab[ij[:, 1], ij[:, 0]]
    area_c = np.bincount(plab, weights=VA[ids], minlength=nc); out = []
    av = np.flatnonzero(avail)
    Q2 = (V[av] - o) @ np.stack([u, v], 1); qij = np.floor((Q2 - mn) / CELL).astype(np.int64)
    qin = (qij[:, 0] >= 0) & (qij[:, 0] < gw) & (qij[:, 1] >= 0) & (qij[:, 1] < gh)
    taken = np.zeros(len(V), bool)
    for c in np.argsort(-area_c):
        if c == 0 or area_c[c] < AREA_MIN:
            continue
        reg = cv2.dilate((lab == c).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        inreg = np.zeros(len(av), bool); inreg[qin] = reg[qij[qin, 1], qij[qin, 0]]
        pool = av[inreg & ~taken[av]]
        sel = ids[plab == c]; nn, dd = n, d
        for _ in range(2):
            X = V[sel]; w = VA[sel] + 1e-12; c0 = (X * w[:, None]).sum(0) / w.sum()
            _, _, Vt = np.linalg.svd((X - c0) * np.sqrt(w)[:, None], full_matrices=False); n2 = Vt[2]
            if n2 @ nn < 0:
                n2 = -n2
            nn, dd = n2, float(-n2 @ c0)
            dp = V[pool] @ nn + dd; sel = pool[(np.abs(dp) <= SNAP_D) & (N[pool] @ nn >= cosA)]
            if len(sel) < 10:
                break
        if len(sel) < 10:
            continue
        dist = V[sel] @ nn + dd; area = float(VA[sel].sum()); rms = float(np.sqrt(np.mean(dist ** 2)))
        if area >= AREA_MIN and rms <= RMS_MAX:
            out.append(dict(n=nn, d=dd, inl=sel, area=area, rms=rms)); taken[sel] = True
    return out


def outline(V, p):
    """raster alpha shape of the plane's inliers in its own 2 cm grid (closing with a disk of radius ALPHA_R)."""
    n, d = p["n"], p["d"]; u, v = basis(n); o = -d * n
    P2 = (V[p["inl"]] - o) @ np.stack([u, v], 1); pad = ALPHA_R + 3 * CELL
    mn, ij, (gh, gw) = grid_of(P2, pad); occ = np.zeros((gh, gw), np.uint8); occ[ij[:, 1], ij[:, 0]] = 1
    r = int(round(ALPHA_R / CELL)); ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    cl = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, ker).astype(bool)
    return dict(u=u, v=v, o=o, mn=mn, mask=cl, occ=occ.astype(bool))


def nonplanar_components(F, owner_v, nV0, top=5):
    """connected components (shared vertices) of faces whose vertices are all original non-inlier vertices."""
    import scipy.sparse as sp
    from scipy.sparse.csgraph import connected_components
    m = np.all(F < nV0, 1); m[m] = np.all(owner_v[F[m]] < 0, 1); Fn = F[m]
    if len(Fn) == 0:
        return [], np.zeros(0, np.int64)
    e = np.concatenate([Fn[:, [0, 1]], Fn[:, [1, 2]]]); G = sp.coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(nV0, nV0))
    _, lab = connected_components(G, directed=False); used = np.unique(Fn)
    cnt = np.bincount(lab[used], minlength=lab.max() + 1); order = np.argsort(-cnt)[:top]
    return [int(cnt[k]) for k in order], used


def plane_step(V0, F0, VC, camsA, log):
    t0 = time.time(); V = V0.copy(); F = F0.copy(); nV0 = len(V)
    vn, VA = vert_normals_area(V, F); N = pca_normals(V, smooth_normals(V, F, vn)); log(f"normals {time.time() - t0:.1f}s")
    planes = detect_planes(V, N, VA, log); log(f"detect {time.time() - t0:.1f}s")
    owner = np.full(nV0, -1, np.int64)
    for p in planes:
        owner[p["inl"]] = p["id"]
    comps_before, _ = nonplanar_components(F0, owner, nV0)
    # camera-facing sign check
    n_flip_planes = 0
    for p in planes:
        smp = np.random.default_rng(SEED + p["id"]).choice(p["inl"], min(20, len(p["inl"])), replace=False); pos = neg = 0
        for vi in smp:   # 20 random inlier vertices; votes of the set-A keyframes whose depth agrees there
            a_, b_ = camsA.facing_sign(V[vi], p["n"]); pos += a_; neg += b_
        p["cam_votes"] = [pos, neg]
        if neg > pos:
            p["n"], p["d"] = -p["n"], -p["d"]; p["flipped_by_cams"] = True; n_flip_planes += 1
        else:
            p["flipped_by_cams"] = False
    # 2 snap
    for p in planes:
        i = p["inl"]; dist = V[i] @ p["n"] + p["d"]; V[i] -= dist[:, None] * p["n"]; p["n_snapped"] = int(len(i)); p["max_shift"] = float(np.abs(dist).max())
    shift = np.linalg.norm(V - V0, axis=1); moved = shift > 0
    # winding of plane faces
    fpl = np.full(len(F), -1, np.int64); same = (owner[F[:, 0]] >= 0) & (owner[F[:, 0]] == owner[F[:, 1]]) & (owner[F[:, 0]] == owner[F[:, 2]])
    fpl[same] = owner[F[same, 0]]; fn, _ = face_normals(V, F); n_flip_f = 0
    PN = np.array([p["n"] for p in planes]) if planes else np.zeros((0, 3))
    if planes:
        bad = same & ((fn * PN[np.maximum(fpl, 0)]).sum(1) < 0); F[bad] = F[bad][:, [0, 2, 1]]; n_flip_f = int(bad.sum())
    log(f"snap {time.time() - t0:.1f}s moved {int(moved.sum())}")
    # 3 fill
    sc = scene(V, F); newV, newF, cells, rej_cells = [], [], [], []
    nvo = nV0
    for p in planes:
        ol = outline(V, p); p["outline_m2"] = float(ol["mask"].sum() * CELL * CELL)
        rr, cc = np.nonzero(ol["mask"])
        if len(rr) == 0:
            p.update(filled_m2=0.0, n_filled=0, n_hole_cells=0, n_rejected_free_space=0); continue
        cu = ol["mn"][0] + (cc + 0.5) * CELL; cv_ = ol["mn"][1] + (rr + 0.5) * CELL
        cen = ol["o"] + cu[:, None] * ol["u"] + cv_[:, None] * ol["v"]
        offs = [(-0.25, -0.25), (0.25, -0.25), (-0.25, 0.25), (0.25, 0.25)]; unc = np.zeros(len(cen), bool)
        for a_, b_ in offs:
            X = cen + (a_ * CELL) * ol["u"] + (b_ * CELL) * ol["v"]
            t, _, _ = cast(sc, X + COVER_BAND * p["n"], np.broadcast_to(-p["n"], X.shape).copy())
            unc |= ~(np.isfinite(t) & (t <= 2 * COVER_BAND))
        hole = np.flatnonzero(unc)
        st = camsA.seen_through(cen[hole]); rej0 = hole[st >= SEE_N]
        # W (conservative, fills less): an opening is a region - hole cells within REJ_GROW cells of a seen-through cell stay open (
        # cells (cells at the edge of a real opening, where the ray to the centre grazes the jamb, stay open too)
        gh_, gw_ = ol["mask"].shape; hm = np.zeros((gh_, gw_), np.uint8); hm[rr[hole], cc[hole]] = 1
        rm = np.zeros((gh_, gw_), np.uint8); rm[rr[rej0], cc[rej0]] = 1; om = ol["mask"].astype(np.uint8)
        for _ in range(REJ_GROW):
            rm = cv2.dilate(rm, np.ones((3, 3), np.uint8))
        isrej = rm[rr[hole], cc[hole]].astype(bool); rej = hole[isrej]; fill = hole[~isrej]
        p.update(n_hole_cells=int(len(hole)), n_rejected_free_space=int(len(rej0)), n_rejected_grown=int(len(rej) - len(rej0)),
                 n_filled=int(len(fill)), filled_m2=float(len(fill) * CELL * CELL))
        rej_cells.append(np.concatenate([cen[rej], np.full((len(rej), 1), p["id"])], 1))
        cells.append(np.concatenate([cen[fill], np.full((len(fill), 1), p["id"])], 1))
        if len(fill) == 0:
            continue
        ci, ri = cc[fill], rr[fill]
        corners = np.concatenate([np.stack([ci + a, ri + b], 1) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))])
        uc, inv = np.unique(corners, axis=0, return_inverse=True); inv = inv.ravel().reshape(4, -1).T
        Pc = ol["o"] + (ol["mn"][0] + uc[:, 0] * CELL)[:, None] * ol["u"] + (ol["mn"][1] + uc[:, 1] * CELL)[:, None] * ol["v"] - SET_BACK * p["n"]
        q = inv + nvo
        newV.append(Pc); newF.append(np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])); nvo += len(Pc)
        p["fill_vertex_range"] = [int(nvo - len(Pc)), int(nvo)]
    log(f"fill {time.time() - t0:.1f}s")
    Vout = np.concatenate([V] + newV) if newV else V; Fout = np.concatenate([F] + newF) if newF else F
    fpl_out = np.concatenate([fpl] + [np.full(len(f), -1) for f in newF]) if newF else fpl
    k = len(F)
    for p in planes:
        if "fill_vertex_range" in p:
            a, b = p["fill_vertex_range"]; mfill = (Fout[k:, 0] >= a) & (Fout[k:, 0] < b); fpl_out[k:][mfill] = p["id"]
    VCout = None
    if VC is not None:
        VCout = np.concatenate([VC] + [np.repeat(VC[p["inl"]].mean(0)[None], p["fill_vertex_range"][1] - p["fill_vertex_range"][0], 0)
                                       for p in planes if "fill_vertex_range" in p]) if newV else VC
    owner_out = np.concatenate([owner, np.full(len(Vout) - nV0, -2)])
    comps_after, used_after = nonplanar_components(Fout, owner_out, nV0)
    nonin_moved = int((moved & (owner < 0)).sum())
    cells = np.concatenate(cells) if cells else np.zeros((0, 4)); rej_cells = np.concatenate(rej_cells) if rej_cells else np.zeros((0, 4))
    info = dict(n_planes=len(planes), vertices_in=int(nV0), triangles_before=int(len(F0)), triangles_after=int(len(Fout)),
                vertices_moved=int(moved.sum()), max_shift_m=float(shift.max()) if len(shift) else 0.0, vertices_moved_not_inliers=nonin_moved,
                nonplanar_untouched_max_shift_m=float(shift[used_after].max()) if len(used_after) else 0.0,
                n_inliers=int((owner >= 0).sum()), planar_faces=int((fpl >= 0).sum()), plane_faces_winding_flipped=n_flip_f,
                planes_flipped_by_cams=n_flip_planes, fill_cells=int(len(cells)), filled_m2=float(len(cells) * CELL * CELL),
                cells_rejected_free_space=int(len(rej_cells)), top5_nonplanar_components_before=comps_before,
                top5_nonplanar_components_after=comps_after, components_identical=bool(comps_before == comps_after),
                runtime_s=round(time.time() - t0, 1))
    pj = [dict(id=p["id"], normal=[round(float(x), 6) for x in p["n"]], offset=round(float(p["d"]), 5), area_m2=round(p["area"], 4),
               rms_m=round(p["rms"], 5), n_snapped=p["n_snapped"], max_shift_m=round(p["max_shift"], 5), outline_m2=round(p.get("outline_m2", 0), 4),
               n_hole_cells=p.get("n_hole_cells", 0), filled_m2=round(p.get("filled_m2", 0.0), 4), n_filled_cells=p.get("n_filled", 0),
               cells_rejected_free_space=p.get("n_rejected_free_space", 0), cells_rejected_grown=p.get("n_rejected_grown", 0), cam_votes=p["cam_votes"], flipped_by_cams=p["flipped_by_cams"])
          for p in planes]
    aux = dict(owner=owner, face_plane=fpl_out, cells=cells, rej_cells=rej_cells, plane_n=PN, plane_d=np.array([p["d"] for p in planes]))
    return Vout, Fout, VCout, info, pj, aux


# ------------------------------------------------------------------ synthetic test
def synth_scene():
    rng = np.random.default_rng(SEED); h = 0.02; Lx, Ly, Lz = 5.0, 4.0, 2.5; door = (2.0, 2.9, 0.0, 2.0)
    ex, ey, ez = np.eye(3)
    surf = [("floor", np.zeros(3), ex, ey, Lx, Ly), ("ceiling", np.array([0, 0, Lz]), ey, ex, Ly, Lx),
            ("x0", np.zeros(3), ey, ez, Ly, Lz), ("x5", np.array([Lx, 0, 0]), ez, ey, Lz, Ly),
            ("y0", np.zeros(3), ez, ex, Lz, Lx), ("y4", np.array([0, Ly, 0]), ex, ez, Lx, Lz)]
    Vs, Fs, tag, off = [], [], [], 0
    for k, (nm, o, a, b, la, lb) in enumerate(surf):
        na, nb = int(round(la / h)), int(round(lb / h)); i, j = np.meshgrid(np.arange(na + 1), np.arange(nb + 1), indexing="ij")
        P = o + (i * la / na)[..., None] * a + (j * lb / nb)[..., None] * b; vid = (i * (nb + 1) + j)
        v00, v10, v11, v01 = vid[:-1, :-1].ravel(), vid[1:, :-1].ravel(), vid[1:, 1:].ravel(), vid[:-1, 1:].ravel()
        Fk = np.concatenate([np.stack([v00, v10, v11], 1), np.stack([v00, v11, v01], 1)]) + off
        Vs.append(P.reshape(-1, 3)); Fs.append(Fk); tag.append(np.full(len(Fk), k)); off += len(P.reshape(-1, 3))
    V = np.concatenate(Vs); F = np.concatenate(Fs); tag = np.concatenate(tag)
    cen = V[F].mean(1)
    indoor = (tag == 5) & (cen[:, 0] > door[0]) & (cen[:, 0] < door[1]) & (cen[:, 2] < door[3])
    F, tag, cen = F[~indoor], tag[~indoor], cen[~indoor]
    wall = np.isin(tag, [2, 3, 4, 5]); nwall = int(wall.sum()); dele = np.zeros(len(F), bool); holes = []
    wall_dims = {2: (1, 2, Ly, Lz), 3: (1, 2, Ly, Lz), 4: (0, 2, Lx, Lz), 5: (0, 2, Lx, Lz)}; wa = np.array([Ly * Lz, Ly * Lz, Lx * Lz, Lx * Lz])
    while dele.sum() < 0.10 * nwall:
        k = int(rng.choice([2, 3, 4, 5], p=wa / wa.sum())); ia, ib, la, lb = wall_dims[k]; dia = rng.uniform(0.05, 0.40); r = dia / 2
        ca, cb = rng.uniform(0.15 + r, la - 0.15 - r), rng.uniform(0.15 + r, lb - 0.15 - r)
        if k == 5 and ca > door[0] - r - 0.1 and ca < door[1] + r + 0.1 and cb < door[3] + r + 0.1:
            continue
        m = (tag == k) & ((cen[:, ia] - ca) ** 2 + (cen[:, ib] - cb) ** 2 <= r * r) & ~dele
        dele |= m; holes.append(dict(wall=int(k), centre=[float(ca), float(cb)], dia=float(dia), n_tri=int(m.sum())))
    nin = {2: ex, 3: -ex, 4: ey, 5: -ey}
    hole_pts = cen[dele]; hole_n = np.array([nin[int(t)] for t in tag[dele]]); hole_area = 0.5 * np.linalg.norm(np.cross(V[F[dele, 1]] - V[F[dele, 0]], V[F[dele, 2]] - V[F[dele, 0]]), axis=1)
    Fr = F[~dele]
    import open3d as o3d
    sph = o3d.geometry.TriangleMesh.create_sphere(radius=0.2, resolution=40); sph.translate([1.5, 1.5, 0.2])
    Vsph = np.asarray(sph.vertices).copy(); Fsph = np.asarray(sph.triangles).astype(np.int64)
    used = np.unique(Fr); remap = np.full(len(V), -1); remap[used] = np.arange(len(used))
    Vroom = V[used]; Froom = remap[Fr]
    Vc = np.concatenate([Vroom, Vsph]); Fc = np.concatenate([Froom, Fsph + len(Vroom)]); sph_ids = np.arange(len(Vroom), len(Vc))
    Vn = Vc + rng.normal(0, 0.01, Vc.shape)
    # ground-truth scene for depth: full room (no holes) with the door + sphere + far wall 3 m behind the door wall
    Vf = np.array([[-3, Ly + 3, -1], [8, Ly + 3, -1], [8, Ly + 3, 4], [-3, Ly + 3, 4],                 # far wall
                   [-3, Ly + 0.001, 0], [8, Ly + 0.001, 0], [8, Ly + 3, 0], [-3, Ly + 3, 0]], float)   # next-room floor behind the door
    Ff = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7]])
    Vg = np.concatenate([V, Vsph, Vf]); Fg = np.concatenate([F, Fsph + len(V), Ff + len(V) + len(Vsph)])
    sc = scene(Vg, Fg); W, H, f = 640, 480, 420.0; K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1]])
    uf, vf = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5); dc = np.stack([(uf - K[0, 2]) / f, (vf - K[1, 2]) / f, np.ones_like(uf)], -1).reshape(-1, 3)
    nr = np.linalg.norm(dc, axis=1); items = []
    up = ez
    for c in range(48):
        pos = np.array([rng.uniform(0.8, 4.2), rng.uniform(0.8, 3.2), rng.uniform(1.0, 1.8)])
        yw = np.deg2rad(c * 360 / 48 + rng.uniform(-5, 5)); pt = np.deg2rad(rng.uniform(-20, 10))
        fwd = np.array([np.cos(yw) * np.cos(pt), np.sin(yw) * np.cos(pt), np.sin(pt)]); x = np.cross(fwd, up); x /= np.linalg.norm(x); y = np.cross(fwd, x)
        T = np.eye(4); T[:3, :3] = np.stack([x, y, fwd], 1); T[:3, 3] = pos
        t, _, _ = cast(sc, pos, (dc @ T[:3, :3].T) / nr[:, None]); z = (t / nr).reshape(H, W) + rng.normal(0, 0.005, (H, W))
        ok = np.isfinite(z); items.append((T, K, W, H, np.where(ok, z, 0).astype(np.float32), ok))
    gt_planes = dict(floor=(ez, 0.0), ceiling=(-ez, Lz), x0=(ex, 0.0), x5=(-ex, Lx), y0=(ey, 0.0), y4=(-ey, Ly))
    return dict(V=Vn, F=Fc, sph_ids=sph_ids, hole_pts=hole_pts, hole_n=hole_n, hole_area=hole_area, holes=holes, nwall=nwall,
                n_deleted=int(dele.sum()), items=items, gt_planes=gt_planes, door=door, Ly=Ly)


def cmd_synth():
    t0 = time.time(); C45.mkdir(parents=True, exist_ok=True); logs = []
    log = lambda s: (logs.append(f"{now()} {s}"), print(s, flush=True))  # noqa: E731
    S = synth_scene(); log(f"scene built: {len(S['V'])} v {len(S['F'])} f, {S['n_deleted']}/{S['nwall']} wall tris deleted ({len(S['holes'])} holes)")
    allc = S["items"]; camsA = Cams(allc[0::2]); camsB = Cams(allc[1::2])
    Vo, Fo, _, info, pj, aux = plane_step(S["V"], S["F"], None, camsA, log)
    found = {}
    for nm, (ng, dg) in S["gt_planes"].items():
        found[nm] = [p["id"] for p in pj if np.dot(p["normal"], ng) > np.cos(np.deg2rad(5)) and abs(p["offset"] - dg) < 0.03]   # n.x + d = 0, inward n
    n_found = sum(1 for v in found.values() if v)
    sph_moved = int((np.linalg.norm(Vo[S["sph_ids"]] - S["V"][S["sph_ids"]], axis=1) > 0).sum())

    def coverage(V_, F_):
        sc = scene(V_, F_); t, _, _ = cast(sc, S["hole_pts"] + 0.3 * S["hole_n"], -S["hole_n"])
        cov = np.isfinite(t) & (np.abs(t - 0.3) <= 0.03); return float((S["hole_area"] * cov).sum() / S["hole_area"].sum())
    cov0 = coverage(S["V"], S["F"]); cov1 = coverage(Vo, Fo)
    d0, d1, z0, z1 = S["door"]; cl = aux["cells"]
    ondoor = np.isin(cl[:, 3], found["y4"])   # cells of the door wall's plane (floor cells at the threshold are floor, reported apart)
    thr = (~ondoor) & (np.abs(cl[:, 1] - S["Ly"]) < 0.05) & (cl[:, 0] > d0) & (cl[:, 0] < d1) & (cl[:, 2] < z1)
    in_door = int((ondoor & (cl[:, 0] > d0) & (cl[:, 0] < d1) & (cl[:, 2] > z0) & (cl[:, 2] < z1)).sum())
    ov_door = int((ondoor & (cl[:, 0] + CELL / 2 > d0) & (cl[:, 0] - CELL / 2 < d1) & (cl[:, 2] - CELL / 2 < z1) & (cl[:, 2] + CELL / 2 > z0)).sum())
    rj = aux["rej_cells"]; rej_door = int(((np.abs(rj[:, 1] - S["Ly"]) < 0.05) & (rj[:, 0] > d0) & (rj[:, 0] < d1) & (rj[:, 2] < z1)).sum())
    stB = camsB.seen_through(cl[:, :3]) if len(cl) else np.zeros(0)
    res = dict(made=now(), script=str(Path(__file__).resolve()), script_sha256=sha(__file__), gate="runs/realism_20261129/c45/GATE.md",
               rules=__doc__, scene=dict(room_m=[5, 4, 2.5], grid_m=0.02, noise_sigma_m=0.01, holes=len(S["holes"]),
                                         wall_tris_deleted=S["n_deleted"], wall_tris=S["nwall"], deleted_share=S["n_deleted"] / S["nwall"],
                                         sphere_diameter_m=0.4, door_m=[0.9, 2.0], far_wall_behind_door_m=3.0, keyframes=48, set_A="even", depth_noise_m=0.005),
               pass_numbers=dict(planes_found_of_6=n_found, sphere_vertices_moved=sph_moved, wall_hole_area_filled_share=round(cov1, 4),
                                 filled_cells_inside_door=in_door),
               pass_lines=dict(planes_found=n_found >= 5, sphere_moved_zero=sph_moved == 0, hole_fill_ge_80pct=cov1 >= 0.80, door_cells_zero=in_door == 0),
               extra=dict(wall_hole_area_covered_before=round(cov0, 4), filled_cells_overlapping_door=ov_door,
                          other_plane_cells_within_5cm_of_door_rect=int(thr.sum()), rejected_cells_in_door=rej_door,
                          matched_planes=found, filled_cells_seen_through_by_ge3_setB=int((stB >= SEE_N).sum()), n_filled_cells=int(len(cl))),
               plane_info=info, planes=pj, log=logs, runtime_s=round(time.time() - t0, 1))
    res["pass_by_numbers"] = bool(all(res["pass_lines"].values()))
    wjson(C45 / "synth.json", res); print(json.dumps(dict(pass_numbers=res["pass_numbers"], pass_lines=res["pass_lines"], extra=res["extra"]), indent=1))


# ------------------------------------------------------------------ real plane step
def cmd_planes(inp, outd):
    import open3d as o3d
    outd = Path(outd); outd.mkdir(parents=True, exist_ok=True)
    assert not (outd / "planar.ply").exists(), "refuse to overwrite planar.ply"
    logs = []; log = lambda s: (logs.append(f"{now()} {s}"), print(s, flush=True))  # noqa: E731
    m = o3d.io.read_triangle_mesh(str(inp)); V = np.asarray(m.vertices, np.float64); F = np.asarray(m.triangles, np.int64)
    VC = np.asarray(m.vertex_colors).copy() if m.has_vertex_colors() else None
    camsA, kfA = real_cams(0); log(f"mesh {len(V)} v {len(F)} f; set A {len(kfA)} keyframes")
    Vo, Fo, VCo, info, pj, aux = plane_step(V, F, VC, camsA, log)
    mo = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(Vo), o3d.utility.Vector3iVector(Fo.astype(np.int32)))
    if VCo is not None:
        mo.vertex_colors = o3d.utility.Vector3dVector(VCo)
    o3d.io.write_triangle_mesh(str(outd / "planar.ply"), mo)
    np.savez_compressed(outd / "planes_aux.npz", **aux)
    res = dict(made=now(), script=str(Path(__file__).resolve()), script_sha256=sha(__file__), input=str(inp), input_sha256=sha(inp),
               free_space_set="A = even-index keyframes of cams() (ba_partners2 dump), FFS fused F == 1", set_A_frames=kfA, rules=__doc__,
               worker_choices=dict(ransac_threshold_m=RANSAC_D, ransac_iterations=RANSAC_IT, normal_pca_radius_m=NORMAL_R, alpha_radius_m=ALPHA_R,
                                   fill_set_back_m=SET_BACK, cover_band_m=COVER_BAND, simplify="not applied"),
               global_=info, planes=pj, log=logs, output=str(outd / "planar.ply"), output_sha256=sha(outd / "planar.ply"))
    wjson(outd / "planes.json", res); print(json.dumps(info, indent=1))


# ------------------------------------------------------------------ close-up poses (c17 procedure, offset anchors)
DOWN = np.array([0.0, 1.0, 0.0])


def cmd_poses():
    from common import cams, load_glb
    from r_c17_closeup import yaw, cast1
    out = C45 / "poses.npz"; assert not out.exists(), "poses.npz exists - refuse to overwrite"
    assert not M1_GLB.exists(), "M1 already baked - poses must be made before any M1 render"
    kf, T, _, _, _ = cams(); sp = np.load(RV / "side_poses.npz"); K = sp["K"].astype(np.float64); W, H = [int(v) for v in sp["size"]]
    Vm, Fm, _, _ = load_glb(OLD_GLB); sc = scene(Vm, Fm)
    rng = np.random.default_rng(SEED); order = np.argsort(kf); n = len(kf); step = (n - 1) / 11
    anchors = np.round(np.arange(12) * (n - 1) / 12 + (n - 1) / 24).astype(int)   # 12 evenly spaced, between the c17 anchors
    c17_anchors = np.linspace(0, n - 1, 12).round().astype(int)
    P, meta, used = [], [], set()
    for a in anchors:
        done = False
        for stp in range(0, 20):
            j = int(order[min(a + stp, n - 1)])
            if j in used:
                continue
            R0 = T[j][:3, :3]; o = T[j][:3, 3]
            for yd in (0, 60, -60):
                dv = yaw(R0, np.deg2rad(yd))[:, 2]; dv /= np.linalg.norm(dv); t, nn = cast1(sc, o, dv)
                if not (np.isfinite(t) and t <= 2.0):
                    continue
                hit = o + t * dv; nn /= np.linalg.norm(nn)
                if nn @ (-dv) < 0:
                    nn = -nn
                d = float(rng.uniform(0.30, 0.60)); d0 = d
                tf, _ = cast1(sc, hit + 0.01 * nn, nn); blocked = bool(np.isfinite(tf) and tf + 0.01 < d)
                if blocked:
                    d = max(0.30, 0.8 * (tf + 0.01))
                z = -nn; x = np.cross(DOWN, z); vert = bool(np.linalg.norm(x) < 0.3)
                if vert:
                    x = R0[:, 0] - (R0[:, 0] @ z) * z
                x /= np.linalg.norm(x); y = np.cross(z, x)
                Tn = np.eye(4); Tn[:3, :3] = np.stack([x, y, z], 1); Tn[:3, 3] = hit + d * nn
                P.append(Tn); used.add(j)
                meta.append(dict(anchor_path_idx=int(a), fallback_steps=stp, kf_c=j, kf_frame=int(kf[j]), yaw_deg=yd, t_hit_m=t, hit=hit.tolist(),
                                 normal=nn.tolist(), d_draw_m=d0, d_m=d, normal_ray_blocked=blocked, free_len_m=tf if np.isfinite(tf) else None,
                                 near_vertical_view=vert))
                done = True; break
            if done:
                break
        if not done:
            meta.append(dict(anchor_path_idx=int(a), skipped=True))
    P = np.stack(P)
    np.savez(out, T=P, K=K, size=np.array([W, H]), made=now())
    wjson(C45 / "poses.json", dict(made=now(), script=str(Path(__file__).resolve()), script_sha256=sha(__file__), mesh=str(OLD_GLB), mesh_sha256=sha(OLD_GLB),
                                   rule="c17 procedure (r_c17_closeup.make_poses) with anchors round((k + 0.5) * (n - 1) / 12), k = 0..11 "
                                        "(c17: linspace(0, n - 1, 12)); cast against M0 geometry (tex_121801_ffsonly2.glb); seed 20261201",
                                   anchors=anchors.tolist(), c17_anchors=c17_anchors.tolist(), c17_step=step, n=len(P), poses=meta))
    print("poses", len(P), [m_.get("kf_frame") for m_ in meta])


# ------------------------------------------------------------------ rendering / measures
def ray_dirs(K, W, H):
    uf, vf = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    d = np.stack([(uf - K[0, 2]) / K[0, 0], (vf - K[1, 2]) / K[1, 1], np.ones_like(uf)], -1).reshape(-1, 3); return d, np.linalg.norm(d, axis=1)


class Arm:
    def __init__(self, glb):
        from common import load_glb
        self.V, self.F, self.UV, self.tex = load_glb(glb); self.sc = scene(self.V, self.F); self.FN, _ = face_normals(self.V, self.F); self.glb = str(glb)

    def cast(self, T, d, nr):
        dw = d @ T[:3, :3].T / nr[:, None]; t, pid, uvb = cast(self.sc, T[:3, 3], dw)
        hit = pid != NOHIT; back = np.zeros(len(pid), bool); back[hit] = (self.FN[pid[hit]] * dw[hit]).sum(1) > 0
        return pid, hit, back, uvb, dw

    def render(self, T, K, W, H, d=None, nr=None):
        from common import tex_lookup
        if d is None:
            d, nr = ray_dirs(K, W, H)
        pid, hit, back, uvb, dw = self.cast(T, d, nr); img = np.zeros((H * W, 3))
        img[hit] = tex_lookup(self.tex, self.UV, self.F, pid[hit], uvb[hit])
        return np.clip(img, 0, 255).astype(np.uint8).reshape(H, W, 3), pid, hit, back


def face_labels_glb(arm, ply_dir):
    """plane id per glb face (match by face centroid to planar.ply faces; baker-added faces -> -1)."""
    import open3d as o3d
    from scipy.spatial import cKDTree
    m = o3d.io.read_triangle_mesh(str(ply_dir / "planar.ply")); V = np.asarray(m.vertices); F = np.asarray(m.triangles)
    fp = np.load(ply_dir / "planes_aux.npz")["face_plane"]
    d, i = cKDTree(V[F].mean(1)).query(arm.V[arm.F].mean(1), distance_upper_bound=1e-4)
    lab = np.full(len(arm.F), -1, np.int64); ok = np.isfinite(d); lab[ok] = fp[i[ok]]; return lab, int(ok.sum())


def cmd_measure():
    import torch
    import lpips
    from common import REC_IMG, cams, partner_frames, vmask
    torch.set_num_threads(8); t0 = time.time()
    kf, _, _, (W, H), c0 = cams(); vm = vmask(c0, W, H).ravel()
    sp = np.load(RV / "side_poses.npz"); KS = sp["K"].astype(np.float64); PS = sp["T"][sp["open"]]
    cu = np.load(C45 / "poses.npz"); KC = cu["K"].astype(np.float64); PC = cu["T"]
    fr, TF = partner_frames(); fr = [f for f, k in fr if k == "partner"]
    held_in_bake = sorted(set(fr) & set(int(x) for x in kf))
    arms = dict(M0=Arm(M0_GLB), M1=Arm(M1_GLB)); lab1, n_matched = face_labels_glb(arms["M1"], M1_DIR)
    aux = np.load(M1_DIR / "planes_aux.npz"); PN = aux["plane_n"]
    dS, nS = ray_dirs(KS, W, H); dC, nC = ray_dirs(KC, W, H)
    out = {a: {} for a in arms}
    # P1 + P3 at S, P1 at CU
    for nm_set, PP, d_, n_ in (("S", PS, dS, nS), ("CU", PC, dC, nC)):
        acc = {a: dict(bad=0, back=0, nohit=0, n=0, per=[]) for a in arms}; ang = {a: [] for a in arms}
        for T in PP:
            r = {a: arms[a].cast(T, d_, n_) for a in arms}
            for a in arms:
                pid, hit, back, _, dw = r[a]; bad = (~hit | back) & vm
                acc[a]["bad"] += int(bad.sum()); acc[a]["back"] += int((back & vm).sum()); acc[a]["nohit"] += int((~hit & vm).sum()); acc[a]["n"] += int(vm.sum())
                acc[a]["per"].append(float(bad.sum() / vm.sum()))
            if nm_set == "S":
                pid1, hit1 = r["M1"][0], r["M1"][1]; pl = np.full(len(pid1), -1); pl[hit1] = lab1[pid1[hit1]]; pm = (pl >= 0) & vm
                for a in arms:
                    pid, hit = r[a][0], r[a][1]; mm = pm & hit
                    if mm.any():
                        c = np.abs((arms[a].FN[pid[mm]] * PN[pl[mm]]).sum(1)); ang[a].append(np.degrees(np.arccos(np.clip(c, 0, 1))))
        for a in arms:
            out[a][f"P1_{nm_set}"] = dict(bad_share=acc[a]["bad"] / acc[a]["n"], nohit_share=acc[a]["nohit"] / acc[a]["n"], backface_share=acc[a]["back"] / acc[a]["n"],
                                         mean_per_pose=float(np.mean(acc[a]["per"])), n_poses=len(PP))
            if nm_set == "S":
                x = np.concatenate(ang[a]) if ang[a] else np.zeros(0)
                out[a]["P3"] = dict(rms_angle_deg=float(np.sqrt(np.mean(x ** 2))) if len(x) else None, n_plane_pixels=int(len(x)), triangles=int(len(arms[a].F)))
        print(nm_set, {a: out[a][f"P1_{nm_set}"]["bad_share"] for a in arms}, time.time() - t0, flush=True)
    # P2 at H
    lp = lpips.LPIPS(net="alex", verbose=False); lps = lpips.LPIPS(net="alex", spatial=True, verbose=False)
    dH, nH = ray_dirs(KS, W, H); vm2 = vm.reshape(H, W); P2 = {a: dict(lpips=[], psnr=[], lpips_both=[], psnr_both=[]) for a in arms}
    tt = lambda im: torch.from_numpy(im.astype(np.float32) / 127.5 - 1).permute(2, 0, 1)[None]  # noqa: E731
    with torch.no_grad():
        for f in fr:
            g = cv2.cvtColor(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), cv2.COLOR_BGR2RGB); T = TF[f]
            rr = {a: arms[a].render(T, KS, W, H, dH, nH) for a in arms}
            both = (rr["M0"][2] & rr["M1"][2]).reshape(H, W) & vm2
            for a in arms:
                im = cv2.cvtColor(rr[a][0], cv2.COLOR_BGR2RGB); x = np.where(vm2[..., None], im, g)
                P2[a]["lpips"].append(float(lp(tt(x), tt(g))))
                P2[a]["psnr"].append(float(-10 * np.log10(((im[vm2].astype(np.float64) - g[vm2]) ** 2).mean() / 255 ** 2)))
                xb = np.where(both[..., None], im, g); smap = lps(tt(xb), tt(g))[0, 0].numpy()
                P2[a]["lpips_both"].append(float(smap[both].mean()) if both.any() else np.nan)
                P2[a]["psnr_both"].append(float(-10 * np.log10(((im[both].astype(np.float64) - g[both]) ** 2).mean() / 255 ** 2)) if both.any() else np.nan)
    for a in arms:
        out[a]["P2"] = {k: float(np.nanmean(v)) for k, v in P2[a].items()}; out[a]["P2"]["n_frames"] = len(fr)
    dl = np.array(P2["M1"]["lpips"]) - np.array(P2["M0"]["lpips"]); db = np.array(P2["M1"]["lpips_both"]) - np.array(P2["M0"]["lpips_both"])
    print("P2", {a: out[a]["P2"] for a in arms}, time.time() - t0, flush=True)
    # P4 (set B) on M1 filled cells
    cells = aux["cells"]; camsB, kfB = real_cams(1); st = camsB.seen_through(cells[:, :3]) if len(cells) else np.zeros(0)
    p4 = float((st >= SEE_N).mean()) if len(cells) else 0.0
    pj = json.loads((M1_DIR / "planes.json").read_text()); g = pj["global_"]
    p1rel = (out["M1"]["P1_S"]["bad_share"] - out["M0"]["P1_S"]["bad_share"]) / out["M0"]["P1_S"]["bad_share"]
    lines = dict(
        P1=dict(rule="P1 at S: M1 lower than M0 by >= 30 % relative", value=p1rel, pass_=bool(p1rel <= -0.30)),
        P2i=dict(rule="P2 (i) LPIPS whole image (no-hit = black): M1 < M0", value=out["M1"]["P2"]["lpips"] - out["M0"]["P2"]["lpips"],
                 pass_=bool(out["M1"]["P2"]["lpips"] < out["M0"]["P2"]["lpips"])),
        P2ii=dict(rule="P2 (ii) LPIPS on pixels hit by both: M1 - M0 <= 0.005", value=out["M1"]["P2"]["lpips_both"] - out["M0"]["P2"]["lpips_both"],
                  pass_=bool(out["M1"]["P2"]["lpips_both"] - out["M0"]["P2"]["lpips_both"] <= 0.005)),
        P4=dict(rule="P4 share of filled area seen through by >= 3 set-B keyframes <= 5 %", value=p4, pass_=bool(p4 <= 0.05)),
        P5=dict(rule="P5 veto: vertices moved that are not plane inliers = 0 and the 5 largest non-planar components identical",
                value=dict(vertices_moved_not_inliers=g["vertices_moved_not_inliers"], before=g["top5_nonplanar_components_before"],
                           after=g["top5_nonplanar_components_after"], nonplanar_max_shift_m=g["nonplanar_untouched_max_shift_m"]),
                pass_=bool(g["vertices_moved_not_inliers"] == 0 and g["components_identical"] and g["nonplanar_untouched_max_shift_m"] == 0)),
        P6=dict(rule="P6 blind duel >= 9/12 M1 (judge step, not this script)", value=None, pass_=None))
    for k in lines:
        lines[k]["pass"] = lines[k].pop("pass_")
    inputs = dict(M0_glb=str(M0_GLB), M1_glb=str(M1_GLB), M1_ply=str(M1_PLY), planes_aux=str(M1_DIR / "planes_aux.npz"), side_poses=str(RV / "side_poses.npz"),
                  cu_poses=str(C45 / "poses.npz"), fused=str(FUSED), photos=str(REC_IMG))
    res = dict(made=now(), script=str(Path(__file__).resolve()), script_sha256=sha(__file__), gate="runs/realism_20261129/c45/GATE.md",
               inputs={k: dict(path=v, sha256=sha(v) if Path(v).is_file() else None) for k, v in inputs.items()},
               definitions=dict(
                   valid="vmask (undistorted valid area, eroded 7x7) of cams(); renders 960x540 with the ruler K, pixel centres",
                   P1="pooled share of valid pixels with no hit or a back-face hit (ray . geometric face normal > 0); S = 200 open side poses, CU = c45/poses.npz",
                   P2="H = G1 partner frames (appear/common.partner_frames 'partner', ba2 poses), photos REC_IMG; (i) LPIPS(alex, CPU) on the full image: inside "
                      "the valid area the render (no hit = black), outside = photo (r_heldout rule); PSNR on valid pixels; (ii) both = valid pixels hit by M0 "
                      "and M1: render there, photo elsewhere, LPIPS(alex, spatial=True) map averaged over both, PSNR over both",
                   P3="S poses: plane pixels = valid pixels whose M1 hit face belongs to a plane (all 3 vertices inliers of that plane, or a fill face); "
                      "angle = arccos |face normal . plane normal| of the face each arm hits at those pixels; RMS in degrees; triangles = glb faces",
                   P4="M1 filled cells (2 cm, equal area): share whose centre is seen through by >= 3 set-B keyframes (odd index), same test as step 3b",
                   P5="from planes.json (plane step bookkeeping)"),
               held_out_check=dict(H_frames=len(fr), H_frames_in_bake_keyframes=held_in_bake, bake_keyframes="all 494 keyframes of ba_partners2/run/dump_ba (drop-views 0)"),
               arms=out, glb_faces_matched_to_planar=n_matched, P4_n_cells=int(len(cells)), P4_setB_frames=len(kfB),
               P2_paired=dict(lpips_diff_mean=float(dl.mean()), lpips_diff_se=float(dl.std(ddof=1) / np.sqrt(len(dl))),
                              lpips_both_diff_mean=float(np.nanmean(db)), lpips_both_diff_se=float(np.nanstd(db, ddof=1) / np.sqrt(np.isfinite(db).sum()))),
               margins="a mesh is deterministic: no seed SD, fixed margins as written in the gate", lines=lines,
               pass_by_numbers={k: v["pass"] for k, v in lines.items()}, runtime_s=round(time.time() - t0, 1))
    wjson(C45 / "result.json", res); print(json.dumps(dict(lines=lines), indent=1, default=str))


def label(im, s):
    im = im.copy(); cv2.rectangle(im, (0, 0), (70, 44), (0, 0, 0), -1); cv2.putText(im, s, (14, 36), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (255, 255, 255), 3)
    return im


def cmd_duel():
    cu = np.load(C45 / "poses.npz"); K = cu["K"].astype(np.float64); P = cu["T"]; W, H = [int(v) for v in cu["size"]]
    rd = C45 / "renders_cu"; rd.mkdir(exist_ok=True); ims = {}
    for a, g in (("M0", M0_GLB), ("M1", M1_GLB)):
        arm = Arm(g); ims[a] = []
        for i, T in enumerate(P):
            im = arm.render(T, K, W, H)[0]; ims[a].append(im); cv2.imwrite(str(rd / f"{a.lower()}_{i:02d}.png"), im)
        del arm
    rng = np.random.default_rng(SEED + 45); n = len(P); items = []
    for i in range(n):
        left = "M0" if rng.random() < 0.5 else "M1"; right = "M1" if left == "M0" else "M0"
        items.append(dict(kind="real", pose=i, left=left, right=right, L=ims[left][i], R=ims[right][i]))
    pi = int(rng.integers(n)); src = "M0" if rng.random() < 0.5 else "M1"; im = ims[src][pi]
    items.append(dict(kind="control_identical", pose=pi, left=src, right=src, L=im, R=im.copy(), expected="same"))
    pj = int(rng.integers(n)); src = "M0" if rng.random() < 0.5 else "M1"; im = ims[src][pj]; bl = cv2.GaussianBlur(im, (0, 0), 3.0); sl = bool(rng.random() < 0.5)
    items.append(dict(kind="control_blur", pose=pj, left=src + ("" if sl else "_blurred"), right=src + ("_blurred" if sl else ""), L=im if sl else bl, R=bl if sl else im,
                      expected="A" if sl else "B"))
    perm = rng.permutation(len(items)); dd = C45 / "duel"; dd.mkdir(exist_ok=True); pub, key = [], []
    for k, ix in enumerate(perm):
        it = items[ix]; gap = np.full((it["L"].shape[0], 12, 3), 128, np.uint8)
        pair = np.concatenate([label(it["L"], "A"), gap, label(it["R"], "B")], 1); fn = f"pair_{k + 1:02d}.png"
        cv2.imwrite(str(dd / fn), pair); pub.append(dict(pair=k + 1, file=f"duel/{fn}"))
        key.append(dict(pair=k + 1, file=fn, kind=it["kind"], pose=it["pose"], A=it["left"], B=it["right"], expected=it.get("expected")))
    wjson(dd / "duel_pairs.json", dict(made=now(), question=(
        "Each image shows two renders (A = left, B = right) of the same indoor surface seen from 30-60 cm. For each pair answer which looks more "
        "like a clean real surface: 'A', 'B', or 'same' (no visible difference). Some pairs are checks."), pairs=pub))
    wjson(C45 / "duel_key.json", dict(made=now(), seed=SEED + 45, note="HIDDEN KEY - do not show to the judge", M0=str(M0_GLB), M1=str(M1_GLB),
                                      renders="renders_cu (named by arm - not for the judge)", pairs=key))
    print("duel pairs", len(items))


if __name__ == "__main__":
    a = sys.argv[1:]
    {"synth": lambda: cmd_synth(), "planes": lambda: cmd_planes(a[1], a[2]), "poses": lambda: cmd_poses(),
     "measure": lambda: cmd_measure(), "duel": lambda: cmd_duel()}[a[0]]()
