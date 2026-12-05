"""room1 shared helpers (2026-12-04). Inputs are the same as realism c05pl (r_c05pl_planes.py):
  keyframes / poses : runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba/cams.npz (494 kf, T = cam->world BA2, Kr pinhole, 960x540 undistorted img/)
  FFS depth         : runs/gsmap_20261125_121801_v2/ffsonly_ba3/fused/<kf>.npz  valid = F == 1 & finite Z > 0.05 (z-depth, metres)
  BA2 sparse        : runs/gsmap_20261125_121801_v2/w5/sparse/<kf>.npz  Z > 0
  SAM 3.1 masks     : c05pl/sam_masks (floor, wall, ceiling, door; thr .5), c05pl/sam_furn (11 furniture prompts; thr .4),
                      room1_20261204/sam_extra (window, person; thr .5)
World frame = BA2 world (y roughly down: floor normal ~ (0,-1,0)).
"""
import json
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent; S = HERE.parent
V2 = S / "runs/gsmap_20261125_121801_v2"; R = S / "runs/realism_20261129"; PL = R / "c05pl"
DUMP = V2 / "ba_partners2/run/dump_ba"; FFS = V2 / "ffsonly_ba3/fused"; SPARSE = V2 / "w5/sparse"
SAM_PLANAR = PL / "sam_masks"; SAM_FURN = PL / "sam_furn"
OUT = S / "runs/room1_20261204"; SAM_EXTRA = OUT / "sam_extra"
HOLD = R / "ruler_v3/hold_frames.txt"
# optional overrides (mvsa plane_v1, 2026-12-05): R1_OUT = write/read dir for segs/surfaces (SAM_EXTRA stays in room1_20261204);
# R1_DEPTH = dir of <kf>.npz with Z + F used INSTEAD of FFS by ffs_load (valid = F == 1, e.g. mvsa depth_all_chk = cross-view checked MVSA).
import os as _os
if _os.environ.get("R1_OUT"):
    OUT = Path(_os.environ["R1_OUT"]); OUT.mkdir(parents=True, exist_ok=True)
if _os.environ.get("R1_DEPTH"):
    FFS = Path(_os.environ["R1_DEPTH"])
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site")
CLS = {"floor": 1, "wall": 2, "ceiling": 3, "door": 4}
GROUP = {1: "floor", 2: "wall", 3: "ceiling", 4: "wall"}     # door groups with wall geometrically (door type kept as a share)
FURN_DIL = 7      # px: furniture/person union dilated by a 15x15 square before subtracting from planar masks


def cams():
    c = np.load(DUMP / "cams.npz")
    W, H = [int(v) for v in c["size"]]
    mx, my = cv2.initUndistortRectifyMap(c["K"], c["dist"], None, c["Kr"], (W, H), cv2.CV_32FC1)
    vm = cv2.erode(((mx >= 0) & (mx <= W - 1) & (my >= 0) & (my <= H - 1)).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
    return c["kf"].astype(int), c["T"].astype(np.float64), c["Kr"].astype(np.float64), W, H, vm


def hold_set():
    return {int(x) for x in HOLD.read_text().split()} if HOLD.exists() else set()


def load_masks(d, i, W):
    f = np.load(Path(d) / f"{i:05d}.npz"); n = int(f["shape"][0])
    if n == 0:
        return np.zeros((0, int(f["shape"][1]), W), bool), [], np.zeros(0, np.float32)
    M = np.unpackbits(f["masks"], axis=-1)[..., :W].astype(bool)
    return M, [str(p) for p in f["prompt"][:n]], f["score"][:n].astype(np.float32)


def planar_label(i, H, W):
    """per-px planar class (0 none) and instance (-1 none), highest score wins (as r_c05pl_planes.labels)."""
    M, pr, sc = load_masks(SAM_PLANAR, i, W)
    cls = np.zeros((H, W), np.uint8); inst = np.full((H, W), -1, np.int16); best = np.zeros((H, W), np.float32); icls = []
    for j in range(len(pr)):
        c = CLS[pr[j]]; icls.append(c); u = M[j] & (sc[j] > best)
        cls[u] = c; inst[u] = j; best[u] = sc[j]
    return cls, inst, icls, sc


def object_union(i, H, W, dil=FURN_DIL, with_window=False):
    """union of all furniture masks (sam_furn) + person (sam_extra) [+ window], dilated."""
    u = np.zeros((H, W), bool)
    M, pr, sc = load_masks(SAM_FURN, i, W)
    if len(pr):
        u |= M.any(0)
    if (SAM_EXTRA / f"{i:05d}.npz").exists():
        M, pr, sc = load_masks(SAM_EXTRA, i, W)
        for j, p in enumerate(pr):
            if p == "person" or (with_window and p == "window"):
                u |= M[j]
    if dil:
        u = cv2.dilate(u.astype(np.uint8), np.ones((2 * dil + 1, 2 * dil + 1), np.uint8)).astype(bool)
    return u


def window_mask(i, H, W):
    u = np.zeros((H, W), bool)
    if (SAM_EXTRA / f"{i:05d}.npz").exists():
        M, pr, sc = load_masks(SAM_EXTRA, i, W)
        for j, p in enumerate(pr):
            if p == "window":
                u |= M[j]
    return u


def ffs_load(i):
    f = np.load(FFS / f"{i:05d}.npz"); Z = f["Z"].astype(np.float64)
    return Z, (f["F"] == 1) & np.isfinite(Z) & (Z > 0.05)


def sparse_load(i, H, W):
    p = SPARSE / f"{i:05d}.npz"
    if not p.exists():
        return np.full((H, W), np.nan)
    Z = np.load(p)["Z"].astype(np.float64); Z[~(Z > 0)] = np.nan; return Z


def backproject(ys, xs, z, Tc, K):
    Pc = np.stack([(xs - K[0, 2]) / K[0, 0] * z, (ys - K[1, 2]) / K[1, 1] * z, z], 1)
    return Pc @ Tc[:3, :3].T + Tc[:3, 3]


def rays(ys, xs, Tc, K):
    """world ray directions (unit z in camera = 1, i.e. point = C + z * d) for pixels."""
    d = np.stack([(xs - K[0, 2]) / K[0, 0], (ys - K[1, 2]) / K[1, 1], np.ones(len(xs))], 1)
    return d @ Tc[:3, :3].T


def project_f(Pw, Tc, K):
    """float projection: returns z (cam depth), u, v."""
    Pb = (Pw - Tc[:3, 3]) @ Tc[:3, :3]; z = Pb[:, 2]; zs = np.where(z > 1e-6, z, 1e-6)
    return z, Pb[:, 0] / zs * K[0, 0] + K[0, 2], Pb[:, 1] / zs * K[1, 1] + K[1, 2]


def lsq_plane(P):
    c = P.mean(0); _, _, vt = np.linalg.svd(P - c, full_matrices=False); n = vt[2]; return n, -float(n @ c)


def ransac_plane(P, rng, it=300, tol=0.02):
    best, bn, bo = -1, None, None
    if len(P) < 3:
        return None, None, None
    for _ in range(it):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]; n = np.cross(b - a, c - a); nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n = n / nn; o = -float(n @ a); s = int((np.abs(P @ n + o) < tol).sum())
        if s > best:
            best, bn, bo = s, n, o
    if bn is None:
        return None, None, None
    for _ in range(3):
        inl = np.abs(P @ bn + bo) < tol
        if inl.sum() < 3:
            break
        bn, bo = lsq_plane(P[inl])
    return bn, bo, np.abs(P @ bn + bo) < tol


def vox_idx(P, v):
    k = np.floor(P / v).astype(np.int64); _, idx = np.unique(k, axis=0, return_index=True); return idx


def jdump(obj, path):
    Path(path).write_text(json.dumps(obj, indent=1, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x)))
